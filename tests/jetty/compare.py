"""Matched short moves. Run only on the isolated bench or a clear private VRChat floor."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
import math
import re
import struct
import subprocess
import time
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener


def planar(p, q):
    return [p.x, p.y, 2 * math.atan2(q.z, q.w)]


def relative(p, origin):
    x, y, h = origin
    c, s = math.cos(h), math.sin(h)
    dx, dy = p[0]-x, p[1]-y
    return [c*dx+s*dy, c*dy-s*dx, math.degrees(math.remainder(p[2]-h, math.tau))]


def gazebo_pose():
    text = subprocess.check_output(['gz', 'model', '-m', 'diffbot', '-p'],
                                   stderr=subprocess.DEVNULL, text=True, timeout=6)
    xyz, rpy = re.findall(r'\[([-+0-9.eE ]+)\]', text)[-2:]
    return [*map(float, xyz.split()[:2]), float(rpy.split()[2])]


def run(node, gazebo, drive):
    tf = Buffer()
    listener = TransformListener(tf, node)
    latest, stamps, frames = {}, {}, {}
    count = Counter()
    hits = []
    clock = node.get_clock()

    def now():
        return clock.now().nanoseconds / 1e9

    def observe(key, msg):
        count[key] += 1
        stamp = msg.header.stamp
        stamps[key] = stamp.sec + stamp.nanosec / 1e9
        frames[key] = msg.header.frame_id
        if key in ('odom', 'pose'):
            p = msg.pose.pose if key == 'odom' else msg.pose
            latest[key] = planar(p.position, p.orientation)
            if key == 'odom':
                latest['child'] = msg.child_frame_id
        elif key == 'scan':
            assert len(msg.ranges) == 19
            if math.isfinite(msg.ranges[9]):
                latest['scan'] = msg.ranges[9]
                latest['hit'] = stamps[key]
                hits.append(latest['scan'])
        elif key == 'depth':
            assert msg.encoding == '32FC1' and not msg.is_bigendian
            v = struct.unpack_from('<f', msg.data, msg.step*(msg.height//2)+4*(msg.width//2))[0]
            latest[key] = v if math.isfinite(v) and v > 0 else None
        elif key == 'rgb':
            latest[key] = [msg.width, msg.height, msg.encoding]
        elif key == 'info':
            latest[key] = msg.k[0]
        elif key == 'points':
            latest[key] = msg.width * msg.height
        elif key == 'session':
            for status in msg.status:
                if status.name == 'vrchat_ros2/session':
                    latest[key] = {p.key: p.value for p in status.values}

    for key, cls, topic in [('odom', Odometry, '/odom'), ('scan', LaserScan, '/scan'),
                            ('depth', Image, '/camera/depth/image_raw'),
                            ('rgb', Image, '/camera/color/image_raw'),
                            ('info', CameraInfo, '/camera/color/camera_info'),
                            ('points', PointCloud2, '/camera/points'),
                            ('pose', PoseStamped, '/vrchat/pose'),
                            ('session', DiagnosticArray, '/diagnostics')]:
        node.create_subscription(cls, topic, lambda m, k=key: observe(k, m), qos_profile_sensor_data)

    def spin():
        rclpy.spin_once(node, timeout_sec=.005)

    def wait(seconds):
        start = now()
        deadline = time.monotonic() + 15
        while now() - start < seconds:
            spin()
            if time.monotonic() > deadline:
                raise RuntimeError("Clock stalled")

    def world_pose():
        if not gazebo:
            return latest['pose']
        # Keep /clock and observation callbacks current while the Gazebo CLI
        # discovers the world and returns a stationary model snapshot.
        with ThreadPoolExecutor(max_workers=1) as executor:
            future = executor.submit(gazebo_pose)
            while not future.done():
                spin()
            return future.result()

    def check():
        for key in (['odom'] if gazebo else ['odom', 'pose', 'depth', 'session']):
            if not -.1 < now() - stamps.get(key, -100) < .5:
                raise RuntimeError(f"Stale {key}, age={now() - stamps.get(key, -100):.3f} s")
        if not gazebo and (latest['session'].get('state') != 'PLAYING' or
                           latest['session'].get('ready') != 'True'):
            raise RuntimeError("Expected a ready, playing Hybrid session")

    def sample(stage):
        world = world_pose()
        tr = tf.lookup_transform('odom', latest['child'], rclpy.time.Time()).transform
        mounts = {}
        for frame in ['laser_link', 'vrchat_camera_optical_frame']:
            tf.lookup_transform('odom', frame, rclpy.time.Time())
            p = tf.lookup_transform('base_link', frame, rclpy.time.Time()).transform.translation
            mounts[frame] = [p.x, p.y, p.z]
        data = dict(stage=stage, stamp=now(), world=relative(world, origin),
                    odom=relative(latest['odom'], base),
                    tf=relative(planar(tr.translation, tr.rotation), base),
                    center_m=latest.get('scan'), age_s=now()-latest['hit'] if 'hit' in latest else None,
                    depth_m=latest.get('depth'), rgb=latest.get('rgb'), fx=latest.get('info'),
                    points=latest.get('points'), counts=dict(count), frames=frames,
                    child=latest['child'])
        data.update(mounts=mounts, hits=len(hits), first_m=hits[0] if hits else None)
        hits.clear()
        print(json.dumps(data, allow_nan=False), flush=True)

    pub = node.create_publisher(TwistStamped, '/cmd_vel', 1) if drive else None
    deadline = time.monotonic()+12
    while not now() or 'odom' not in latest or (not gazebo and 'pose' not in latest):
        spin()
        if time.monotonic() > deadline:
            raise RuntimeError(f"Missing clock or pose. Received {dict(count)}")
    wait(2)
    print("Received", dict(count), file=sys.stderr, flush=True)
    origin = world_pose()
    base = latest['odom']
    sample('start')
    if not drive:
        return
    check()
    if not latest.get('depth') or latest['depth'] < 1.2:
        raise RuntimeError('Check front clearance and depth before driving')

    def send(v, w):
        msg = TwistStamped()
        msg.header.stamp = clock.now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = v
        msg.twist.angular.z = w
        pub.publish(msg)

    for name, v, w in [('forward', .2, 0.), ('reverse', -.2, 0.),
                       ('left', 0., math.pi/12), ('right', 0., -math.pi/12)]:
        wait(.2)
        start = now()
        deadline = time.monotonic()+15
        due = start
        try:
            while now()-start < 2.:
                if time.monotonic() > deadline:
                    raise RuntimeError('Timeout')
                if now() >= due:
                    check()
                    if pub.get_subscription_count() != 1 or node.count_publishers('/cmd_vel') != 1:
                        raise RuntimeError('Expected one command source and one controller')
                    send(v, w)
                    due = now() + .04
                spin()
        finally:
            send(0., 0.)
        wait(.8)
        check()
        sample(name)
    listener.unregister()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('backend', choices=['gazebo', 'vrchat'])
    parser.add_argument('--drive', action='store_true')
    args = parser.parse_args()
    gz = args.backend == 'gazebo'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'] if gz else [])
    n = rclpy.create_node('diffbot_comparison')
    try:
        run(n, gz, args.drive)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
