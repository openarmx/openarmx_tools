import math
import threading
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Tuple

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def parse_urdf_joint_limits(urdf_xml: str) -> Dict[str, Tuple[float, float]]:
    """Parse finite [lower, upper] joint limits from a URDF XML string."""
    if not urdf_xml or '<robot' not in urdf_xml:
        return {}
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return {}

    limits: Dict[str, Tuple[float, float]] = {}
    for joint in root.findall('joint'):
        jtype = joint.attrib.get('type', '')
        if jtype in ('fixed', 'continuous', 'floating', 'planar'):
            continue
        name = joint.attrib.get('name', '').strip()
        lim = joint.find('limit')
        if not name or lim is None:
            continue
        if 'lower' not in lim.attrib or 'upper' not in lim.attrib:
            continue
        try:
            lower = float(lim.attrib['lower'])
            upper = float(lim.attrib['upper'])
        except ValueError:
            continue
        if math.isfinite(lower) and math.isfinite(upper) and lower <= upper:
            limits[name] = (lower, upper)
    return limits


class ClampStats:
    """Track per-joint out-of-limit clamp counts and raw extrema."""

    def __init__(self) -> None:
        self._by_joint: Dict[str, Dict[str, float]] = {}

    def reset(self) -> None:
        self._by_joint.clear()

    def record(self, joint_name: str, raw: float, clamped: float, lower: float, upper: float) -> None:
        if raw == clamped:
            return
        entry = self._by_joint.get(joint_name)
        if entry is None:
            self._by_joint[joint_name] = {
                'count': 1,
                'min_raw': raw,
                'max_raw': raw,
                'lower': lower,
                'upper': upper,
            }
        else:
            entry['count'] += 1
            if raw < entry['min_raw']:
                entry['min_raw'] = raw
            if raw > entry['max_raw']:
                entry['max_raw'] = raw

    def has_clamps(self) -> bool:
        return bool(self._by_joint)

    def total_clamps(self) -> int:
        return sum(int(v['count']) for v in self._by_joint.values())

    def format_summary(self) -> List[str]:
        lines: List[str] = []
        for name in sorted(self._by_joint):
            e = self._by_joint[name]
            lines.append(
                f"  - {name}: {int(e['count'])} sample(s) clamped to "
                f"[{e['lower']:.4f}, {e['upper']:.4f}] "
                f"(raw out-of-range: [{e['min_raw']:.4f}, {e['max_raw']:.4f}])"
            )
        return lines


def clamp_positions(
    joint_names: List[str],
    positions: List[float],
    limits: Dict[str, Tuple[float, float]],
    stats: Optional[ClampStats] = None,
) -> List[float]:
    """Clamp a single position vector to URDF [lower, upper] bounds."""
    if not limits:
        return list(positions)
    out: List[float] = []
    for name, val in zip(joint_names, positions):
        raw = float(val)
        bound = limits.get(name)
        if bound is None:
            out.append(raw)
            continue
        lower, upper = bound
        if raw < lower:
            clamped = lower
        elif raw > upper:
            clamped = upper
        else:
            clamped = raw
        if stats is not None and clamped != raw:
            stats.record(name, raw, clamped, lower, upper)
        out.append(clamped)
    return out


def clamp_trajectory_points(
    joint_names: List[str],
    points: List[Dict],
    limits: Dict[str, Tuple[float, float]],
) -> Tuple[List[Dict], ClampStats]:
    """Return a new list of trajectory point dicts clamped to URDF limits."""
    stats = ClampStats()
    if not limits:
        return points, stats
    clamped_points: List[Dict] = []
    for pt in points:
        positions = pt.get('positions', [])
        new_pt = dict(pt)
        if len(positions) == len(joint_names):
            new_pt['positions'] = clamp_positions(joint_names, positions, limits, stats)
        clamped_points.append(new_pt)
    return clamped_points, stats


class URDFLimitMonitor:
    """Subscribe to /robot_description (transient local) and cache joint limits."""

    def __init__(self, node: Node, topic: str = '/robot_description') -> None:
        self._lock = threading.Lock()
        self._limits: Dict[str, Tuple[float, float]] = {}
        self._ready = threading.Event()
        self.topic = topic
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._sub = node.create_subscription(String, topic, self._on_description, qos)

    def _on_description(self, msg: String) -> None:
        parsed = parse_urdf_joint_limits(msg.data)
        if not parsed:
            return
        with self._lock:
            self._limits = parsed
        self._ready.set()

    def get_limits(self) -> Dict[str, Tuple[float, float]]:
        with self._lock:
            return dict(self._limits)

    def wait_for_limits(self, timeout_sec: float = 1.5) -> Dict[str, Tuple[float, float]]:
        self._ready.wait(timeout=max(0.0, timeout_sec))
        return self.get_limits()
