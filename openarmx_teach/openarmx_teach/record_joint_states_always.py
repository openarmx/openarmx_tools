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
    def __init__(self, joint_states_topic: str, rate_hz: float) -> None:
        super().__init__('record_joint_states_always')
        self.buffer = JointStatesBuffer()
        self.subscription = self.create_subscription(
            JointState, joint_states_topic, self._on_joint_state, 10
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
            self._accumulated_time = 0.0
            self._segment_start = time.monotonic() if self.is_recording else None

    def _on_joint_state(self, msg: JointState) -> None:
        self.buffer.update(msg)

    def _on_timer(self) -> None:
        with self.buffer.lock:
            if not self.is_recording or self.buffer.last_msg is None:
                return
            if not self.buffer.joint_names:
                self.buffer.joint_names = list(self.buffer.last_msg.name)
            name_to_pos = dict(zip(self.buffer.last_msg.name, self.buffer.last_msg.position))
            snap = [float(name_to_pos.get(n, 0.0)) for n in self.buffer.joint_names]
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
    args = parser.parse_args()

    # Resolve topic: explicit --topic wins, otherwise derive from --arm-prefix
    if args.topic:
        topic = args.topic
    elif args.arm_prefix:
        ns = args.arm_prefix.strip('/')
        topic = f'/{ns}/joint_states'
    else:
        topic = '/joint_states'

    rclpy.init()
    node = JointStatesRecorder(topic, args.rate)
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
                    with node.buffer.lock:
                        names_copy = list(node.buffer.joint_names)
                        points_copy = list(node.buffer.points)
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