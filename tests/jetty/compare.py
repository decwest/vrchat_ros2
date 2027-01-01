"""Matched short moves. Run only on the isolated bench or a clear private VRChat floor."""
import argparse
from collections import Counter
import json
import math
import struct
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


def run(node, gazebo, drive):
    tf = Buffer()
    listener = TransformListener(tf, node)
    latest, stamps, frames = {}, {}, {}
    count = Counter()
    hits = []
    pending = {}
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
            assert (msg.width, msg.height) == (80, 60)
            v = struct.unpack_from('<f', msg.data, msg.step*(msg.height//2)+4*(msg.width//2))[0]
            latest[key] = v if math.isfinite(v) and v > 0 else None
        elif key == 'rgb':
            latest[key] = [msg.width, msg.height, msg.encoding]
            assert latest[key] == [80, 60, 'rgb8'], latest[key]
        elif key in ('info', 'depth_info'):
            latest[key] = list(msg.k)
            assert (msg.width, msg.height) == (80, 60)
        elif key == 'points':
            latest[key] = msg.width * msg.height
            assert (msg.width, msg.height) == (80, 60) and not msg.is_bigendian
            xyz = struct.unpack_from('<fff', msg.data, 30 * msg.row_step + 40 * msg.point_step)
            latest['xyz'] = xyz if all(map(math.isfinite, xyz)) else None
        elif key == 'session':
            for status in msg.status:
                if status.name == 'vrchat_ros2/session':
                    latest[key] = {p.key: p.value for p in status.values}

        # Separate subscriptions can arrive in either order. Compare only
        # exposures with identical stamps and bound memory on dropped frames.
        if key in ('points', 'depth'):
            tick = (stamp.sec, stamp.nanosec)
            pair = pending.setdefault(tick, {})
            pair[key] = latest['xyz'] if key == 'points' else latest['depth']
            if len(pair) == 2:
                pending.pop(tick)
                if pair['depth'] is not None:
                    assert pair['points'] and math.isclose(pair['points'][2], pair['depth'], abs_tol=1e-5), pair
                    count['matched_depth'] += 1
            if len(pending) > 16:
                pending.pop(next(iter(pending)))

    for key, cls, topic in [('odom', Odometry, '/odom'), ('scan', LaserScan, '/scan'),
                            ('depth', Image, '/camera/depth/image_raw'),
                            ('rgb', Image, '/camera/color/image_raw'),
                            ('info', CameraInfo, '/camera/color/camera_info'),
                            ('points', PointCloud2, '/camera/points'),
                            ('depth_info', CameraInfo, '/camera/depth/camera_info'),
                            ('pose', PoseStamped, '/world/pose'),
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

    def check():
        for key in ['odom', 'pose', 'depth'] + ([] if gazebo else ['session']):
            if not -.1 < now() - stamps.get(key, -100) < .5:
                raise RuntimeError(f"Stale {key}, age={now() - stamps.get(key, -100):.3f} s")
        if not gazebo and (latest['session'].get('state') != 'PLAYING' or
                           latest['session'].get('ready') != 'True'):
            raise RuntimeError("Expected a ready, playing Hybrid session")

    def sample(stage):
        world = latest['pose']
        assert frames['pose'] == 'world' and frames['odom'] == 'odom', frames
        assert latest['child'] == 'base_footprint', latest
        for key in ('rgb', 'depth', 'info', 'depth_info', 'points'):
            assert frames[key] == 'vrchat_camera_optical_frame', frames
        if 'scan' in frames:
            assert frames['scan'] == 'laser_link', frames
        k = latest['info']
        assert k == latest['depth_info'] and (k[2], k[5]) == (39.5, 29.5), k
        if latest['xyz']:
            x, y, z = latest['xyz']
            assert z > 0 and math.dist((k[0]*x/z+k[2], k[4]*y/z+k[5]), (40, 30)) < .01, (k, x, y, z)
        tf.lookup_transform('world', 'odom', rclpy.time.Time())
        tr = tf.lookup_transform('odom', latest['child'], rclpy.time.Time()).transform
        delta = relative(planar(tr.translation, tr.rotation), latest['odom'])
        assert math.hypot(*delta[:2]) < .005 and abs(delta[2]) < .3, delta
        height = tf.lookup_transform('base_footprint', 'base_link', rclpy.time.Time()).transform.translation.z
        assert math.isclose(height, .08, abs_tol=1e-6), height
        mounts = {}
        for frame in ['laser_link', 'vrchat_camera_optical_frame']:
            tf.lookup_transform('odom', frame, rclpy.time.Time())
            mount = tf.lookup_transform('base_link', frame, rclpy.time.Time()).transform
            p, q = mount.translation, mount.rotation
            expected = (0., 0., 0., 1.) if frame == 'laser_link' else (-.5, .5, -.5, .5)
            dot = sum(a*b for a, b in zip((q.x, q.y, q.z, q.w), expected))
            assert math.isclose(abs(dot), 1., abs_tol=1e-7), (frame, q)
            mounts[frame] = [p.x, p.y, p.z]
        assert math.dist(mounts['laser_link'], [.12, 0., .09]) < 1e-5, mounts
        assert math.dist(mounts['vrchat_camera_optical_frame'], [.18, 0., .13]) < 1e-5, mounts
        data = dict(stage=stage, stamp=now(), world=relative(world, origin),
                    odom=relative(latest['odom'], base),
                    tf=relative(planar(tr.translation, tr.rotation), base),
                    center_m=latest.get('scan'), age_s=now()-latest['hit'] if 'hit' in latest else None,
                    depth_m=latest.get('depth'), rgb=latest.get('rgb'), fx=k[0], center_xyz=latest['xyz'],
                    points=latest.get('points'), counts=dict(count), frames=frames,
                    child=latest['child'])
        data.update(mounts=mounts, hits=len(hits), first_m=hits[0] if hits else None)
        hits.clear()
        print(json.dumps(data, allow_nan=False), flush=True)

    pub = node.create_publisher(TwistStamped, '/cmd_vel', 1) if drive else None
    deadline = time.monotonic()+12
    while not now() or 'odom' not in latest or 'pose' not in latest:
        spin()
        if time.monotonic() > deadline:
            raise RuntimeError(f"Missing clock or pose. Received {dict(count)}")
    wait(2)
    print("Received", dict(count), file=sys.stderr, flush=True)
    origin = latest['pose']
    base = latest['odom']
    sample('start')
    if not drive:
        return
    check()
    if not count['matched_depth']:
        raise RuntimeError('No valid depth and cloud pair with matching timestamps')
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
