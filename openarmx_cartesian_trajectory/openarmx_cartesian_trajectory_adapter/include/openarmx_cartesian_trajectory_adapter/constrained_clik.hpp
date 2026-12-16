#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace openarmx_cartesian_trajectory_adapter
{

struct ClikOptions
{
  double damping{0.01};
  double singularity_damping{0.03};
  double singularity_threshold{0.03};
  double position_tolerance{1e-4};
  double orientation_tolerance{1e-3};
  double max_position_error{2e-3};
  double max_orientation_error{2e-2};
  double max_iter_step{0.25};
  double nullspace_gain{0.5};
  double centering_gain{0.05};
  double max_nullspace_step{0.08};
  int max_iterations{100};
};

struct ClikResult
{
  bool converged{false};
  Eigen::VectorXd q;
  double position_error{0.0};
  double orientation_error{0.0};
  int iterations{0};
  int locked_joint_count{0};
  std::vector<int> locked_joint_indices;
  std::string failure_reason;
};

using ClikEvalFn = std::function<bool(
  const Eigen::VectorXd & q,
  Eigen::Matrix<double, 6, 1> & delta_x,
  Eigen::Matrix<double, 6, Eigen::Dynamic> & jacobian)>;

inline ClikResult solve_constrained_clik_step(
  const Eigen::VectorXd & q_init,
  const std::vector<double> & lower,
  const std::vector<double> & upper,
  const ClikEvalFn & eval_fn,
  const ClikOptions & options = ClikOptions{})
{
  ClikResult result;
  const Eigen::Index dof = q_init.size();
  if (dof <= 0 || static_cast<std::size_t>(dof) != lower.size() ||
    static_cast<std::size_t>(dof) != upper.size())
  {
    result.failure_reason = "Invalid joint dimension or limit bounds";
    return result;
  }

  Eigen::VectorXd q = q_init;
  Eigen::VectorXd q_mid(dof);
  Eigen::VectorXd span(dof);
  for (Eigen::Index i = 0; i < dof; ++i) {
    const std::size_t idx = static_cast<std::size_t>(i);
    q[i] = std::clamp(q[i], lower[idx], upper[idx]);
    q_mid[i] = 0.5 * (lower[idx] + upper[idx]);
    span[i] = std::max(1e-6, upper[idx] - lower[idx]);
  }

  Eigen::Matrix<double, 6, 1> dx;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J(6, dof);
  int last_locked = 0;
  std::vector<int> last_locked_indices;

  for (int iter = 0; iter < options.max_iterations; ++iter) {
    if (!eval_fn(q, dx, J) || !dx.allFinite() || !J.allFinite() || J.cols() != dof) {
      result.q = q;
      result.iterations = iter;
      result.failure_reason = "Kinematics evaluation failed during CLIK iteration";
      return result;
    }

    const double pos_err = dx.head<3>().norm();
    const double rot_err = dx.tail<3>().norm();
    if (pos_err <= options.position_tolerance && rot_err <= options.orientation_tolerance) {
      result.converged = true;
      result.q = q;
      result.position_error = pos_err;
      result.orientation_error = rot_err;
      result.iterations = iter;
      result.locked_joint_count = last_locked;
      result.locked_joint_indices = last_locked_indices;
      return result;
    }

    // Fade nullspace barrier in the second half of iterations so valid poses sitting
    // exactly ON a joint limit (q == lower or q == upper) converge with zero damped bias.
    const int half_iter = std::max(1, options.max_iterations / 2);
    const int fade_span = std::max(1, options.max_iterations / 4);
    const double null_weight = (iter < half_iter)
      ? 1.0
      : std::clamp(1.0 - static_cast<double>(iter - half_iter) / static_cast<double>(fade_span),
          0.0, 1.0);

    Eigen::VectorXd q_null = Eigen::VectorXd::Zero(dof);
    if (null_weight > 0.0) {
      for (Eigen::Index i = 0; i < dof; ++i) {
        const std::size_t idx = static_cast<std::size_t>(i);
        const double margin = std::min(0.35, 0.25 * span[i]);
        const double d_lo = std::max(0.0, q[i] - lower[idx]);
        const double d_hi = std::max(0.0, upper[idx] - q[i]);
        if (d_lo < margin) {
          const double ratio = (margin - d_lo) / margin;
          q_null[i] += null_weight * options.nullspace_gain * ratio * ratio;
        }
        if (d_hi < margin) {
          const double ratio = (margin - d_hi) / margin;
          q_null[i] -= null_weight * options.nullspace_gain * ratio * ratio;
        }
        q_null[i] += null_weight * options.centering_gain * (q_mid[i] - q[i]) / span[i];
      }
    }

    std::vector<bool> free_mask(static_cast<std::size_t>(dof), true);
    Eigen::VectorXd dq = Eigen::VectorXd::Zero(dof);
    last_locked = 0;
    last_locked_indices.clear();

    for (Eigen::Index active_pass = 0; active_pass < dof; ++active_pass) {
      Eigen::Matrix<double, 6, Eigen::Dynamic> Jm = J;
      for (Eigen::Index i = 0; i < dof; ++i) {
        if (!free_mask[static_cast<std::size_t>(i)]) {
          Jm.col(i).setZero();
        }
      }

      Eigen::JacobiSVD<Eigen::Matrix<double, 6, Eigen::Dynamic>> svd(Jm);
      const auto & sv = svd.singularValues();
      const double s_min = (sv.size() >= 6) ? sv[5] : 0.0;
      const double singular_ratio = (options.singularity_threshold > 1e-9)
        ? std::max(0.0, 1.0 - s_min / options.singularity_threshold)
        : 0.0;
      const double lam = std::max(options.damping, options.singularity_damping * singular_ratio);

      const Eigen::Matrix<double, 6, 6> A =
        Jm * Jm.transpose() + (lam * lam) * Eigen::Matrix<double, 6, 6>::Identity();
      const Eigen::Matrix<double, Eigen::Dynamic, 6> J_pinv =
        Jm.transpose() * A.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());
      const Eigen::VectorXd dq_task = J_pinv * dx;

      // Only project nullspace when strictly redundant (free_dof > 6). Once a joint locks
      // at its limit (free_dof <= 6), damped N = I - J_pinv * Jm leaks into task space and
      // fights dq_task, causing false non-convergence on reachable boundary poses.
      const Eigen::Index free_dof = dof - static_cast<Eigen::Index>(last_locked);
      Eigen::VectorXd dq_null = Eigen::VectorXd::Zero(dof);
      if (free_dof > 6 && null_weight > 0.0) {
        Eigen::VectorXd q_null_masked = q_null;
        for (Eigen::Index i = 0; i < dof; ++i) {
          if (!free_mask[static_cast<std::size_t>(i)]) {
            q_null_masked[i] = 0.0;
          }
        }
        const Eigen::MatrixXd N = Eigen::MatrixXd::Identity(dof, dof) - J_pinv * Jm;
        dq_null = N * q_null_masked;
        const double null_norm = dq_null.norm();
        if (null_norm > options.max_nullspace_step && null_norm > 1e-12) {
          dq_null *= (options.max_nullspace_step / null_norm);
        }
      }

      dq = dq_task + dq_null;
      for (Eigen::Index i = 0; i < dof; ++i) {
        if (!free_mask[static_cast<std::size_t>(i)]) {
          dq[i] = 0.0;
        }
      }

      bool locked_new = false;
      for (Eigen::Index i = 0; i < dof; ++i) {
        const std::size_t idx = static_cast<std::size_t>(i);
        if (!free_mask[idx]) {
          continue;
        }
        const bool pushing_low = (q[i] <= lower[idx] + 1e-5) && (dq[i] < -1e-9);
        const bool pushing_high = (q[i] >= upper[idx] - 1e-5) && (dq[i] > 1e-9);
        if (pushing_low || pushing_high) {
          free_mask[idx] = false;
          ++last_locked;
          last_locked_indices.push_back(static_cast<int>(i));
          locked_new = true;
        }
      }
      if (!locked_new) {
        break;
      }
    }

    if (!dq.allFinite()) {
      result.q = q;
      result.iterations = iter + 1;
      result.failure_reason = "Non-finite joint delta in CLIK iteration";
      return result;
    }

    double step_scale = 1.0;
    const double max_abs = dq.cwiseAbs().maxCoeff();
    if (max_abs > options.max_iter_step && max_abs > 1e-12) {
      step_scale = std::min(step_scale, options.max_iter_step / max_abs);
    }
    for (Eigen::Index i = 0; i < dof; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      if (dq[i] > 1e-12 && q[i] + step_scale * dq[i] > upper[idx]) {
        step_scale = std::min(step_scale, std::max(0.0, (upper[idx] - q[i]) / dq[i]));
      } else if (dq[i] < -1e-12 && q[i] + step_scale * dq[i] < lower[idx]) {
        step_scale = std::min(step_scale, std::max(0.0, (lower[idx] - q[i]) / dq[i]));
      }
    }

    q += step_scale * dq;
    for (Eigen::Index i = 0; i < dof; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      q[i] = std::clamp(q[i], lower[idx], upper[idx]);
    }
  }

  if (!eval_fn(q, dx, J) || !dx.allFinite()) {
    result.q = q;
    result.iterations = options.max_iterations;
    result.failure_reason = "Final kinematics verification failed";
    return result;
  }

  result.q = q;
  result.position_error = dx.head<3>().norm();
  result.orientation_error = dx.tail<3>().norm();
  result.iterations = options.max_iterations;
  result.locked_joint_count = last_locked;
  result.locked_joint_indices = last_locked_indices;
  result.converged = (result.position_error <= options.max_position_error) &&
    (result.orientation_error <= options.max_orientation_error);
  if (!result.converged) {
    std::ostringstream oss;
    oss << "CLIK did not converge (pos_err=" << (result.position_error * 1000.0)
        << " mm, rot_err=" << (result.orientation_error * 180.0 / M_PI)
        << " deg, locked_joints=" << last_locked;
    if (!last_locked_indices.empty()) {
      oss << " [";
      for (std::size_t k = 0; k < last_locked_indices.size(); ++k) {
        const int j = last_locked_indices[k];
        if (k > 0) oss << ", ";
        oss << "J" << (j + 1) << "=" << q[j]
            << " limit=[" << lower[static_cast<std::size_t>(j)] << ","
            << upper[static_cast<std::size_t>(j)] << "]";
      }
      oss << "]";
    }
    oss << ")";
    result.failure_reason = oss.str();
  }
  return result;
}

inline double enforce_joint_velocity_timing(
  std::vector<double> & times,
  const std::vector<Eigen::VectorXd> & positions,
  const std::vector<double> & max_joint_speeds)
{
  if (times.size() < 2 || times.size() != positions.size()) {
    return 0.0;
  }
  const double original_end = times.back();
  double extra_time = 0.0;
  double prev_orig_t = times.front();
  for (std::size_t k = 1; k < times.size(); ++k) {
    const double orig_dt = std::max(1e-6, times[k] - prev_orig_t);
    prev_orig_t = times[k];
    double required_dt = orig_dt;
    const auto & q0 = positions[k - 1];
    const auto & q1 = positions[k];
    const std::size_t dof = std::min<std::size_t>(
      static_cast<std::size_t>(std::min(q0.size(), q1.size())), max_joint_speeds.size());
    for (std::size_t i = 0; i < dof; ++i) {
      if (max_joint_speeds[i] > 1e-6) {
        const double dq = std::abs(q1[static_cast<Eigen::Index>(i)] - q0[static_cast<Eigen::Index>(i)]);
        required_dt = std::max(required_dt, dq / max_joint_speeds[i]);
      }
    }
    if (required_dt > orig_dt) {
      extra_time += (required_dt - orig_dt);
    }
    times[k] += extra_time;
  }
  return times.back() - original_end;
}

}  // namespace openarmx_cartesian_trajectory_adapter
