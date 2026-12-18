#!/usr/bin/env python3
"""Keep the latest vS-Graphs outputs while a bag plays and write them on SIGINT (the RGB-D nodes offer no save service).

  passages.csv           final passages: id, kind, centre (SLAM world frame = first camera: x right, y down), size, quat
  passages_history.csv   number of passages whenever it changed, with the bag time
  keyframes_tum.txt      keyframe trajectory (camera pose, loop-closed)    camera_tum.txt  live pose per tracked frame
  final_state/           bag with the last message of each map topic and the TFs, to open in RViz or Foxglove
  topview.png            x-z view of planes, keyframes and passages
"""
import csv
import signal
import shutil
import sys
from pathlib import Path

import numpy as np
import rclpy
import rosbag2_py
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

LATEST = {'passages': MarkerArray, 'keyframe_list': PathMsg, 'kf_markers': MarkerArray, 'plane_labels': MarkerArray,
          'building_components': PointCloud2, 'structural_elements': MarkerArray, 'all_points': PointCloud2}


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def kind(c):
    """Marker colours set by publishPassages(): red = closed door, green = doorway, blue = open passage."""
    return ['closed', 'doorway', 'open'][int(np.argmax([c.r, c.g, c.b]))]


class Collector(Node):
    def __init__(self):
        super().__init__('passage_collector')
        self.last, self.tf, self.poses, self.history = {}, {}, [], []
        for name, typ in LATEST.items():
            if name != 'passages':
                self.create_subscription(typ, f'/vs_graphs/{name}',
                                         lambda m, n=name: self.last.__setitem__(n, m), 1, raw=True)
        self.create_subscription(MarkerArray, '/vs_graphs/passages', self.on_passages, 10)
        self.create_subscription(PoseStamped, '/vs_graphs/camera_pose', self.poses.append, 100)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf,
                                 QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_tf(self, msg):
        for t in msg.transforms:
            self.tf[t.child_frame_id] = t

    def on_passages(self, msg):
        self.last['passages'] = serialize_message(msg)
        added = [m for m in msg.markers if m.action == Marker.ADD]
        if added and (not self.history or self.history[-1][1] != len(added)):
            self.history.append((sec(added[0].header.stamp), len(added), ' '.join(f'{m.id}:{kind(m.color)}' for m in added)))


def tum(path, poses):
    with open(path, 'w') as f:
        for p in poses:
            t, q = p.pose.position, p.pose.orientation
            f.write(f'{sec(p.header.stamp):.9f} {t.x:.6f} {t.y:.6f} {t.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n')


def write_bag(node, path):
    shutil.rmtree(path, ignore_errors=True)
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    now = node.get_clock().now().nanoseconds

    def topic(i, name, typ):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format='cdr'))
    topic(0, '/tf_static', 'tf2_msgs/msg/TFMessage')
    w.write('/tf_static', serialize_message(TFMessage(transforms=list(node.tf.values()))), now)
    for i, (n, data) in enumerate(node.last.items(), 1):
        typ = LATEST[n]
        topic(i, f'/vs_graphs/{n}', f"{typ.__module__.split('.')[0]}/msg/{typ.__name__}")
        w.write(f'/vs_graphs/{n}', bytes(data), now + 1000000)
    w.close()


def topview(path, planes, kfs, passages):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from scipy.spatial.transform import Rotation
    fig, ax = plt.subplots(figsize=(12, 10))
    if planes is not None:
        p = point_cloud2.read_points(planes, field_names=('x', 'y', 'z'), skip_nans=True)
        ax.scatter(p['x'], p['z'], s=0.3, c='0.65', label='planes')
    if kfs:
        ax.plot([k.pose.position.x for k in kfs], [k.pose.position.z for k in kfs], lw=0.8, c='k', label='keyframes')
    colours = {'closed': 'tab:red', 'doorway': 'tab:green', 'open': 'tab:blue'}
    for m in passages:
        q, c = m.pose.orientation, np.array([m.pose.position.x, m.pose.position.z])
        d = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply([m.scale.x / 2, 0, 0])[[0, 2]]
        ax.plot(*np.stack([c - d, c + d]).T, lw=5, c=colours[kind(m.color)])
        ax.annotate(f'{m.id} {kind(m.color)}', c, fontsize=8)
    ax.set(aspect='equal', xlabel='x [m]', ylabel='z [m]', title=f'{len(passages)} passages')
    ax.legend(loc='best', markerscale=10)
    fig.savefig(path, dpi=130, bbox_inches='tight')


def save(node, out):
    get = {n: deserialize_message(bytes(d), LATEST[n]) for n, d in node.last.items()
           if n in ('passages', 'keyframe_list', 'building_components')}
    passages = [m for m in get['passages'].markers if m.action == Marker.ADD] if 'passages' in get else []
    kfs = get['keyframe_list'].poses if 'keyframe_list' in get else []
    tum(out / 'keyframes_tum.txt', kfs)
    tum(out / 'camera_tum.txt', node.poses)
    with open(out / 'passages.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow('id kind x y z width height qx qy qz qw'.split())
        for m in passages:
            p, q = m.pose.position, m.pose.orientation
            w.writerow([m.id, kind(m.color)] + [round(v, 4) for v in
                       (p.x, p.y, p.z, m.scale.x, m.scale.y, q.x, q.y, q.z, q.w)])
    with open(out / 'passages_history.csv', 'w', newline='') as f:
        csv.writer(f).writerows([('time', 'count', 'passages')] + node.history)
    print(f'frames tracked: {len(node.poses)}, keyframes: {len(kfs)}, passages: {len(passages)}', flush=True)
    write_bag(node, out / 'final_state')
    topview(out / 'topview.png', get.get('building_components'), kfs, passages)


def main():
    out = Path(sys.argv[1])
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(1))
    node = Collector()
    ready = Path('/tmp/slam_ready')
    while not stop:
        rclpy.spin_once(node, timeout_sec=0.5)
        if not ready.exists() and node.count_publishers('/vs_graphs/passages') > 0:
            ready.touch()
    save(node, out)


if __name__ == '__main__':
    main()
