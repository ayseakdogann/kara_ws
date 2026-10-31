#!/usr/bin/env python3
"""Manuel sürüş kaydından otonomi rotası (waypoint YAML) üretir: "sür ve tekrarla".

  ros2 run km_bringup make_waypoints.py <kayıt_klasörü> <çıktı.yaml> [aralık_m]

Konum kaynağı: kayıtta varsa /odometry/global (EKF, map), yoksa /ground_truth/state (eski
kayıtlarda EKF yoktu; map = Gazebo dünyası olduğu için ikisi aynı çerçevede, fark ~0.13 m).
Araç dururken (başta/sonda, e-stop'ta) üst üste gelen noktalar aralık kuralıyla zaten elenir.
"""

import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_poses(bag):
    reader = rosbag2_py.SequentialCompressionReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    src = '/odometry/global' if '/odometry/global' in types else '/ground_truth/state'
    poses = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == src:
            p = deserialize_message(data, get_message(types[topic])).pose.pose.position
            poses.append((p.x, p.y))
    return src, poses


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    bag, out = sys.argv[1], sys.argv[2]
    spacing = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    src, poses = read_poses(bag)
    pts = [poses[0]]
    for x, y in poses[1:]:
        if math.hypot(x - pts[-1][0], y - pts[-1][1]) >= spacing:
            pts.append((x, y))
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    with open(out, 'w', encoding='utf-8') as f:
        f.write('# Otonomi rotası: map çerçevesi = Gazebo dünya koordinatları (m).\n')
        name = bag.rstrip('/').split('/')[-1]
        f.write(f'# Üretim: make_waypoints.py, kaynak {src}, kayıt {name}\n')
        f.write(f'# {len(pts)} nokta, {spacing} m aralık, toplam {length:.1f} m\n')
        f.write('frame: map\npoints:\n')
        for x, y in pts:
            f.write(f'  - [{x:.3f}, {y:.3f}]\n')
    print(f'{out}: {len(pts)} nokta, {length:.1f} m (kaynak {src})')


if __name__ == '__main__':
    main()
