"""Read-only held-out live scan check against an existing PCD in the same Odin world."""
import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
import numpy as np

from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.registration import MapRegistration, load_pcd

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('map_path')
args = parser.parse_args()
registration = MapRegistration(load_pcd(args.map_path))
rclpy.init()
node = Node('embuddy_live_scan_to_map_check')
samples = []
def receive(msg):
    if msg.header.frame_id == 'device0/odom' and len(samples) < 3:
        samples.append(msg)
subscription = node.create_subscription(PointCloud2, '/manifold/ODIN2/device0/cloud/slam', receive, qos_profile_sensor_data)
try:
    deadline = time.monotonic() + 10
    while len(samples) < 3 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    assert len(samples) == 3, 'Need 3 live scans'
    checks = []
    for msg in samples:
        _, metrics = registration.align(xyz_view(msg), np.eye(4))
        checks.append(metrics)
    report = {'map_path': args.map_path, 'live_checks': checks,
              'accepted': all(row['accepted'] for row in checks),
              'scope': 'Held-out live scans, same odometry epoch. No movement/reset accuracy claim.',
              'motion_commands': False}
    output = Path(__file__).resolve().parents[1] / 'data/localization_validation/live_scan_to_map.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
