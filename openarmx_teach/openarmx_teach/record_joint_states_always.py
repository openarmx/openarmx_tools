import argparse
import os
import sys
import threading
import time
import tty
import termios
import select
import yaml
from datetime import datetime
from typing import List, Optional, Tuple

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from openarmx_teach.urdf_limits import ClampStats, URDFLimitMonitor, clamp_positions


def getch(timeout_sec: float = 0.1) -> Optional[str]:
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        rlist, _, _ = select.select([sys.stdin], [], [], timeout_sec)
        if rlist:
            ch = os.read(fd, 3).decode(errors='ignore')
            return ch
        return None
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def prompt_confirm(prompt: str) -> bool:
    sys.stdout.write(f"{prompt} [y/N]: ")
    sys.stdout.flush()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        ch = sys.stdin.read(1)
        sys.stdout.write("\n")
        return ch.lower() == 'y'
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


class JointStatesBuffer:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.joint_names: List[str] = []
        self.points: List[Tuple[float, List[float]]] = []
        self.last_msg: Optional[JointState] = None

    def update(self, msg: JointState) -> None:
        with self.lock:
            self.last_msg = msg
            if not self.joint_names:
                self.joint_names = list(msg.name)

    def snapshot(self) -> Optional[List[float]]:
        with self.lock:
            if self.last_msg is None:
                return None
            if not self.joint_names:
                self.joint_names = list(self.last_msg.name)
            name_to_pos = dict(zip(self.last_msg.name, self.last_msg.position))
            return [float(name_to_pos.get(n, 0.0)) for n in self.joint_names]


class JointStatesRecorder(Node):
    def __init__(
        self,
        joint_states_topic: str,
        rate_hz: float,
        clamp_limits: bool = True,
        robot_description_topic: str = '/robot_description',
    ) -> None:
        super().__init__('record_joint_states_always')
        self.buffer = JointStatesBuffer()
        self.subscription = self.create_subscription(
            JointState, joint_states_topic, self._on_joint_state, 10
        )
        self.clamp_limits = clamp_limits
        self.clamp_stats = ClampStats()
        self.limit_monitor: Optional[URDFLimitMonitor] = (
            URDFLimitMonitor(self, robot_description_topic) if clamp_limits else None
        )
        self.is_recording = False
        self._accumulated_time = 0.0
        self._segment_start: Optional[float] = None
        self.timer_period = 1.0 / max(rate_hz, 1e-3)
        self.timer = self.create_timer(self.timer_period, self._on_timer)

    def set_recording(self, active: bool) -> None:
        with self.buffer.lock:
            now = time.monotonic()
            if active and not self.is_recording:
                self._segment_start = now
                self.is_recording = True
            elif not active and self.is_recording:
                if self._segment_start is not None:
                    self._accumulated_time += max(0.0, now - self._segment_start)
                self._segment_start = None
                self.is_recording = False

    def clear_points(self) -> None:
        with self.buffer.lock:
            self.buffer.points.clear()
            self.clamp_stats.reset()
            self._accumulated_time = 0.0
            self._segment_start = time.monotonic() if self.is_recording else None

    def _on_joint_state(self, msg: JointState) -> None:
        self.buffer.update(msg)

    def _on_timer(self) -> None:
        limits = self.limit_monitor.get_limits() if self.limit_monitor is not None else {}
        with self.buffer.lock:
            if not self.is_recording or self.buffer.last_msg is None:
                return
            if not self.buffer.joint_names:
                self.buffer.joint_names = list(self.buffer.last_msg.name)
            name_to_pos = dict(zip(self.buffer.last_msg.name, self.buffer.last_msg.position))
            snap = [float(name_to_pos.get(n, 0.0)) for n in self.buffer.joint_names]
            if self.clamp_limits and limits:
                snap = clamp_positions(self.buffer.joint_names, snap, limits, self.clamp_stats)
            now = time.monotonic()
            elapsed = self._accumulated_time
            if self._segment_start is not None:
                elapsed += max(0.0, now - self._segment_start)
            # Ensure strictly increasing timestamps > 0
            if self.buffer.points:
                elapsed = max(elapsed, self.buffer.points[-1][0] + 1e-4)
            else:
                elapsed = max(elapsed, self.timer_period)
            self.buffer.points.append((elapsed, snap))

    def snapshot_for_save(self) -> Tuple[List[str], List[Tuple[float, List[float]]], bool, List[str]]:
        limits = self.limit_monitor.get_limits() if self.limit_monitor is not None else {}
        with self.buffer.lock:
            names_copy = list(self.buffer.joint_names)
            points_copy = [(t, list(p)) for t, p in self.buffer.points]
            if self.clamp_limits and limits:
                # Final pass ensures any points recorded before /robot_description arrived are also clamped.
                points_copy = [
                    (t, clamp_positions(names_copy, p, limits, self.clamp_stats))
                    for t, p in points_copy
                ]
            summary = self.clamp_stats.format_summary()
        return names_copy, points_copy, bool(limits), summary


def save_yaml(file_path: str, joint_names: List[str], points: List[Tuple[float, List[float]]]) -> None:
    data = {
        'joint_names': joint_names,
        'points': [
            {
                'positions': p,
                'time_from_start': float(t),
            }
            for t, p in points
        ],
    }
    with open(file_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)


def default_filename(prefix: str = 'joint_states_stream') -> str:
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    return f"{prefix}_{stamp}.yaml"


def main() -> None:
    parser = argparse.ArgumentParser(description='Continuously record /joint_states to YAML')
    parser.add_argument('--topic', default='', help='Joint states topic name (overrides --arm-prefix)')
    parser.add_argument('--arm-prefix', default='', help='ROS namespace prefix (e.g. robot1); auto-constructs topic as /<namespace>/joint_states')
    parser.add_argument('--outfile', default='', help='Output YAML file path')
    parser.add_argument('--rate', type=float, default=10.0, help='Recording rate in Hz when running')
    parser.add_argument('--robot-description-topic', default='', help='URDF topic for joint limit clamping (default: /robot_description or /<arm-prefix>/robot_description)')
    parser.add_argument('--no-clamp-limits', action='store_true', help='Disable URDF joint-limit clamping and save raw /joint_states values')
    args = parser.parse_args()

    # Resolve topic: explicit --topic wins, otherwise derive from --arm-prefix
    if args.topic:
        topic = args.topic
    elif args.arm_prefix:
        ns = args.arm_prefix.strip('/')
        topic = f'/{ns}/joint_states'
    else:
        topic = '/joint_states'

    if args.robot_description_topic:
        desc_topic = args.robot_description_topic
    elif args.arm_prefix:
        ns = args.arm_prefix.strip('/')
        desc_topic = f'/{ns}/robot_description'
    else:
        desc_topic = '/robot_description'

    clamp_limits = not args.no_clamp_limits

    rclpy.init()
    node = JointStatesRecorder(
        topic,
        args.rate,
        clamp_limits=clamp_limits,
        robot_description_topic=desc_topic,
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin_worker() -> None:
        try:
            executor.spin()
        except Exception:
            pass

    spin_thread = threading.Thread(target=_spin_worker, daemon=True)
    spin_thread.start()
    print(f'Subscribing to: {topic}')
    if clamp_limits and node.limit_monitor is not None:
        limits = node.limit_monitor.wait_for_limits(timeout_sec=1.0)
        if limits:
            print(f'URDF joint limit clamping enabled ({len(limits)} bounded joints from {desc_topic})')
        else:
            print(f'[WARN] No URDF received yet on {desc_topic}; will keep listening and clamp once available.')
    else:
        print('URDF joint limit clamping disabled (--no-clamp-limits).')

    print('Controls:')
    print('- SPACE: start/stop recording toggle')
    print('- p: pause/resume recording (same as SPACE)')
    print('- c: clear all (with confirm)')
    print('- w: save and quit (with confirm)')
    print('- q: quit without saving')

    try:
        while rclpy.ok():
            key = getch(0.05)
            if not key:
                continue
            if key == ' ' or key.lower() == 'p':
                node.set_recording(not node.is_recording)
                print('Recording' if node.is_recording else 'Paused')
            elif key.lower() == 'c':
                with node.buffer.lock:
                    has_points = bool(node.buffer.points)
                if not has_points:
                    print('Buffer already empty.')
                else:
                    if prompt_confirm('Clear ALL records?'):
                        node.clear_points()
                        print('Cleared all records.')
            elif key.lower() == 'w':
                with node.buffer.lock:
                    has_points = bool(node.buffer.points)
                if not has_points:
                    print('Nothing to save.')
                    continue
                if prompt_confirm('Save and quit?'):
                    node.set_recording(False)
                    out = args.outfile or default_filename()
                    names_copy, points_copy, limits_loaded, clamp_summary = node.snapshot_for_save()
                    if clamp_limits and not limits_loaded:
                        print(f'[WARN] Never received URDF from {desc_topic}; saved raw unclamped positions.')
                    elif clamp_summary:
                        print('[WARN] Clamped out-of-limit samples to URDF bounds before saving:')
                        for line in clamp_summary:
                            print(line)
                    save_yaml(out, names_copy, points_copy)
                    print(f'Saved to {out}')
                    break
            elif key.lower() == 'q':
                print('Quit without saving.')
                break
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        try:
            executor.shutdown(timeout_sec=0.5)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == '__main__':
    main() 