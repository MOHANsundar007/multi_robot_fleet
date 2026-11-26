"""Record a live fleet run to JSON lines, and render such a recording into a GIF.

    # while the simulation runs (headless is fine):
    ros2 run fleet_manager record_demo --ros-args -p duration_s:=300.0 -p out:=demo.jsonl
    # afterwards (no ROS needed):
    ros2 run fleet_manager render_demo demo.jsonl -o docs/demo.gif

Each line of the recording is one snapshot (every ``period_s`` of sim time): robot
poses, states, batteries, traffic holds, the current Nav2 global plan of every
robot, open tasks and fleet counters. Rendering draws them on top of the
warehouse map, so the GIF is a faithful replay of the Gazebo run.
"""

from __future__ import annotations

import argparse
import io
import json
import math
import os
from typing import Dict, List, Optional, Sequence

STATE_NAMES = ['IDLE', 'TO_PICKUP', 'TO_DROP', 'CHARGING', 'ERROR', 'LOADING', 'UNLOADING',
               'TO_CHARGER']
COLORS = ['#f27319', '#268cf2', '#33bf4c', '#d933bf', '#e6c619', '#4de6e6']


# ============================================================== recording (ROS)
def record_main(args=None) -> None:
    """ROS entry point: record snapshots until ``duration_s`` of sim time elapsed."""
    import rclpy
    from fleet_interfaces.msg import FleetStatus, TaskList
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    class Recorder(Node):
        def __init__(self) -> None:
            super().__init__('demo_recorder')
            self.declare_parameter('robot_names', ['robot1', 'robot2', 'robot3'])
            self.declare_parameter('duration_s', 300.0)
            self.declare_parameter('period_s', 0.5)
            self.declare_parameter('out', 'demo.jsonl')
            self.duration = float(self.get_parameter('duration_s').value)
            self.out = open(os.path.expanduser(self.get_parameter('out').value), 'w')
            self.status: Optional[FleetStatus] = None
            self.tasks: List = []
            self.plans: Dict[str, List[List[float]]] = {}
            self.start: Optional[float] = None
            self.done = False
            qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(FleetStatus, '/fleet/status', self._on_status, 10)
            self.create_subscription(TaskList, '/fleet/tasks',
                                     lambda m: setattr(self, 'tasks', m.tasks), 10)
            for rid in self.get_parameter('robot_names').value:
                self.create_subscription(Path, f'/{rid}/plan',
                                         lambda m, r=rid: self._on_plan(r, m), qos)
            self.create_timer(float(self.get_parameter('period_s').value), self._snap)

        def _on_status(self, msg) -> None:
            self.status = msg

        def _on_plan(self, rid: str, msg) -> None:
            pts = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)]
                   for p in msg.poses]
            self.plans[rid] = pts[::4] + pts[-1:] if pts else []

        def _snap(self) -> None:
            if self.status is None or self.done:
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.start is None:
                self.start = now
            robots = []
            for r in self.status.robots:
                q = r.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                moving = STATE_NAMES[r.state] in ('TO_PICKUP', 'TO_DROP', 'TO_CHARGER')
                robots.append({'id': r.robot_id, 'x': round(r.pose.pose.position.x, 3),
                               'y': round(r.pose.pose.position.y, 3), 'yaw': round(yaw, 3),
                               'state': STATE_NAMES[r.state], 'battery': round(r.battery, 1),
                               'hold': r.on_hold, 'task': r.current_task,
                               'plan': self.plans.get(r.robot_id, []) if moving else []})
            tasks = [{'id': t.id, 'status': t.status, 'robot': t.assigned_robot,
                      'p': [t.pickup_pose.pose.position.x, t.pickup_pose.pose.position.y],
                      'd': [t.drop_pose.pose.position.x, t.drop_pose.pose.position.y],
                      'route': f'{t.pickup_station}->{t.drop_station}',
                      'prio': t.priority}
                     for t in self.tasks if t.status <= 2]
            s = self.status
            self.out.write(json.dumps({
                't': round(now - self.start, 2), 'strategy': s.strategy, 'robots': robots,
                'tasks': tasks, 'completed': s.tasks_completed, 'pending': s.tasks_pending,
                'conflicts': s.conflicts}) + '\n')
            self.out.flush()
            if now - self.start >= self.duration:
                self.done = True
                self.get_logger().info(f'recorded {self.duration:.0f} s')

    rclpy.init(args=args)
    node = Recorder()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ============================================================ rendering (no ROS)
def _load_map(map_yaml: str):
    import numpy as np
    import yaml
    from fleet_manager.offline_benchmark import _read_pgm
    with open(map_yaml, encoding='utf-8') as handle:
        meta = yaml.safe_load(handle)
    w, h, pixels = _read_pgm(os.path.join(os.path.dirname(map_yaml), meta['image']))
    img = np.frombuffer(pixels, dtype=np.uint8).reshape(h, w)
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[img > 250] = (236, 238, 242)
    rgb[img < 50] = (52, 58, 72)
    rgb[(img >= 50) & (img <= 250)] = (200, 204, 212)
    ox, oy = meta['origin'][:2]
    return rgb, [ox, ox + w * meta['resolution'], oy, oy + h * meta['resolution']]


def render(frames: Sequence[dict], layout_file: str, map_yaml: str, out_gif: str,
           every: int = 2, fps: int = 12, width_px: int = 860) -> int:
    """Render snapshots to an animated GIF; return the number of frames written."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import yaml
    from matplotlib.patches import Circle, Rectangle
    from PIL import Image

    with open(layout_file, encoding='utf-8') as handle:
        wh = yaml.safe_load(handle)['warehouse']
    rgb, extent = _load_map(map_yaml)
    ids: List[str] = sorted({r['id'] for f in frames for r in f['robots']})
    color = {rid: COLORS[i % len(COLORS)] for i, rid in enumerate(ids)}
    dpi = 100
    # map area is 20.8 x 15.8 m and takes 74 % of the width: size the figure to fit it exactly
    height_px = int(width_px * 0.74 * 15.8 / 20.8)
    fig = plt.figure(figsize=(width_px / dpi, height_px / dpi), dpi=dpi)
    ax = fig.add_axes([0.0, 0.0, 0.74, 1.0])
    side = fig.add_axes([0.745, 0.0, 0.255, 1.0])
    images: List[Image.Image] = []

    for frame in frames[::every]:
        ax.clear()
        side.clear()
        ax.imshow(rgb, extent=extent, origin='upper', interpolation='nearest')
        ax.set_xlim(-10.4, 10.4)
        ax.set_ylim(-7.9, 7.9)
        ax.axis('off')
        held = {r['id'] for r in frame['robots'] if r['hold']}
        inside = set()
        for z in wh['zones']:
            for r in frame['robots']:
                if z['xmin'] <= r['x'] <= z['xmax'] and z['ymin'] <= r['y'] <= z['ymax']:
                    inside.add(z['name'])
            busy = z['name'] in inside
            ax.add_patch(Rectangle((z['xmin'], z['ymin']), z['xmax'] - z['xmin'],
                                   z['ymax'] - z['ymin'],
                                   color='#d64545' if busy else '#8a8f99',
                                   alpha=0.30 if busy else 0.15, lw=0))
        for kind, col in (('pickup', '#22b14c'), ('drop', '#2f6fe4'), ('charging', '#e0b000')):
            for st in wh['stations'][kind]:
                ax.add_patch(Rectangle((st['x'] - 0.3, st['y'] - 0.3), 0.6, 0.6, color=col))
                ax.text(st['x'], st['y'], st['name'], ha='center', va='center',
                        fontsize=6.5, color='white', weight='bold')
        by_id = {r['id']: r for r in frame['robots']}
        for t in frame['tasks']:
            r = by_id.get(t['robot'])
            if r is None:
                ax.plot(t['p'][0], t['p'][1], 'o', ms=4, color='#22b14c', alpha=0.8)
                continue
        for r in frame['robots']:
            c = color[r['id']]
            if len(r['plan']) > 1:
                xs, ys = zip(*r['plan'])
                ax.plot(xs, ys, '-', color=c, lw=1.6, alpha=0.85)
            edge = '#d64545' if r['hold'] or r['state'] == 'ERROR' else 'white'
            ax.add_patch(Circle((r['x'], r['y']), 0.28, facecolor=c, edgecolor=edge,
                                lw=2.2 if edge != 'white' else 1.2, zorder=5))
            ax.plot([r['x'], r['x'] + 0.32 * math.cos(r['yaw'])],
                    [r['y'], r['y'] + 0.32 * math.sin(r['yaw'])], color='white', lw=1.4,
                    zorder=6)
            ax.text(r['x'], r['y'] + 0.42, r['id'].replace('robot', 'R'), ha='center',
                    fontsize=7, weight='bold', color='#1d2330', zorder=7)

        side.axis('off')
        side.set_xlim(0, 1)
        side.set_ylim(0, 1)
        mins, secs = divmod(int(frame['t']), 60)
        side.text(0.04, 0.965, 'multi_robot_fleet', fontsize=10.5, weight='bold')
        side.text(0.04, 0.925, f"strategy: {frame['strategy']}   t = {mins:02d}:{secs:02d}",
                  fontsize=7.5, color='#555')
        side.text(0.04, 0.88, f"delivered {frame['completed']}   pending {frame['pending']}"
                  f"   yields {frame['conflicts']}", fontsize=7.5, color='#333')
        y = 0.82
        for rid in ids:
            r = by_id.get(rid)
            if r is None:
                continue
            side.add_patch(Rectangle((0.04, y - 0.012), 0.03, 0.03, color=color[rid]))
            state = 'HOLD' if rid in held else r['state']
            side.text(0.09, y, f"{rid}  {state}", fontsize=7.3, va='center', weight='bold')
            bat = max(0.0, min(100.0, r['battery']))
            bcol = '#d64545' if bat < 20 else ('#d97706' if bat < 50 else '#1f9d55')
            side.add_patch(Rectangle((0.09, y - 0.045), 0.6, 0.016, color='#e3e5ea'))
            side.add_patch(Rectangle((0.09, y - 0.045), 0.6 * bat / 100, 0.016, color=bcol))
            side.text(0.72, y - 0.037, f'{bat:.0f}%', fontsize=6.5, va='center')
            if r['task']:
                side.text(0.09, y - 0.075, r['task'], fontsize=6.3, color='#555', va='center')
            y -= 0.115
        legend = [('#22b14c', 'pickup'), ('#2f6fe4', 'drop'), ('#e0b000', 'charger'),
                  ('#d64545', 'zone reserved / HOLD')]
        for i, (c, label) in enumerate(legend):
            side.add_patch(Rectangle((0.04, 0.03 + i * 0.04), 0.03, 0.025, color=c))
            side.text(0.09, 0.042 + i * 0.04, label, fontsize=6.5, va='center')

        buf = io.BytesIO()
        fig.savefig(buf, format='png', dpi=dpi, facecolor='white')
        buf.seek(0)
        images.append(Image.open(buf).convert('RGB').quantize(colors=96, method=2))
    plt.close(fig)
    images[0].save(out_gif, save_all=True, append_images=images[1:],
                   duration=int(1000 / fps), loop=0, optimize=True)
    return len(images)


def render_main(argv: Optional[Sequence[str]] = None) -> None:
    """CLI entry point for rendering a recording."""
    from fleet_manager.offline_benchmark import _default_paths
    layout_default, map_default = _default_paths()
    parser = argparse.ArgumentParser(description='Render a demo recording to a GIF')
    parser.add_argument('recording')
    parser.add_argument('-o', '--out', default='demo.gif')
    parser.add_argument('--layout', default=layout_default)
    parser.add_argument('--map', default=map_default)
    parser.add_argument('--every', type=int, default=2, help='use every n-th snapshot')
    parser.add_argument('--fps', type=int, default=12)
    parser.add_argument('--width', type=int, default=860)
    args = parser.parse_args(argv)
    with open(args.recording, encoding='utf-8') as handle:
        frames = [json.loads(line) for line in handle if line.strip()]
    n = render(frames, args.layout, args.map, args.out, args.every, args.fps, args.width)
    size = os.path.getsize(args.out) / 1e6
    print(f'{args.out}: {n} frames, {size:.1f} MB')
