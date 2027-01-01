"""Matched short moves. Run only on the isolated bench or a clear private VRChat floor."""
import argparse
from collections import Counter
import json
import math
import struct
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from vrchat_ros2_plugins.height_scan import mount_transform
from vrchat_ros2_plugins.profile import read_profile, OPTICAL
from vrchat_ros2_plugins.model import camera_from_urdf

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


def settings(model):
    if not model:
        return 'laser_link', '/scan', '/camera', 80, 60, False, None
    root = ET.parse(model).getroot()
    p = read_profile(root)
    if not p.laser or p.command.lstrip('/') != 'cmd_vel' or p.odom.lstrip('/') != 'odom':
        raise ValueError('Expected a catalog model with laser, cmd_vel and odom')
    camera = camera_from_urdf(ET.tostring(root)) if p.camera else None
    return (p.laser, p.scan, p.camera, camera.width if camera else 0,
            camera.height if camera else 0, p.drive == 'omni', root)


def run(node, gazebo, drive, model, clear_floor):
    laser, scan, camera, width, height_px, omni, root = settings(model)
    measured = gazebo or root is None or read_profile(root).pose
    required = ['odom'] + (['pose'] if measured else []) + (['depth'] if camera else [])
    u, v0 = width // 2, height_px // 2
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
            assert (msg.width, msg.height) == (width, height_px)
            v = struct.unpack_from('<f', msg.data, msg.step*(msg.height//2)+4*(msg.width//2))[0]
            latest[key] = v if math.isfinite(v) and v > 0 else None
        elif key == 'rgb':
            latest[key] = [msg.width, msg.height, msg.encoding]
            assert latest[key] == [width, height_px, 'rgb8'], latest[key]
        elif key in ('info', 'depth_info'):
            latest[key] = list(msg.k)
            assert (msg.width, msg.height) == (width, height_px)
        elif key == 'points':
            latest[key] = msg.width * msg.height
            assert (msg.width, msg.height) == (width, height_px) and not msg.is_bigendian
            xyz = struct.unpack_from('<fff', msg.data, v0 * msg.row_step + u * msg.point_step)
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

    for key, cls, topic in [('odom', Odometry, '/odom'), ('scan', LaserScan, scan),
                            ('depth', Image, camera + '/depth/image_raw'),
                            ('rgb', Image, camera + '/color/image_raw'),
                            ('info', CameraInfo, camera + '/color/camera_info'),
                            ('points', PointCloud2, camera + '/points'),
                            ('depth_info', CameraInfo, camera + '/depth/camera_info'),
                            ('pose', PoseStamped, '/world/pose'),
                            ('session', DiagnosticArray, '/diagnostics')]:
        if key == 'pose' and not measured:
            continue
        if not camera and cls in (CameraInfo, Image, PointCloud2):
            continue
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
        for key in required + ([] if gazebo else ['session']):
            if not -.1 < now() - stamps.get(key, -100) < .5:
                raise RuntimeError(f"Stale {key}, age={now() - stamps.get(key, -100):.3f} s")
        if not gazebo and (latest['session'].get('state') != 'PLAYING' or
                           latest['session'].get('ready') != 'True'):
            raise RuntimeError("Expected a ready, playing Hybrid session")

    def sample(stage):
        assert frames['odom'] == 'odom', frames
        if measured:
            assert frames['pose'] == 'world', frames
            tf.lookup_transform('world', 'odom', rclpy.time.Time())
        assert latest['child'] == 'base_footprint', latest
        for key in (('rgb', 'depth', 'info', 'depth_info', 'points') if camera else ()):
            assert frames[key] == 'vrchat_camera_optical_frame', frames
        if 'scan' in frames:
            assert frames['scan'] == laser, frames
        k = latest.get('info')
        if camera:
            assert k == latest['depth_info'] and (k[2], k[5]) == (u-.5, v0-.5), k
        if latest.get('xyz'):
            x, y, z = latest['xyz']
            assert z > 0 and math.dist((k[0]*x/z+k[2], k[4]*y/z+k[5]), (u, v0)) < .01, (k, x, y, z)
        tr = tf.lookup_transform('odom', latest['child'], rclpy.time.Time()).transform
        delta = relative(planar(tr.translation, tr.rotation), latest['odom'])
        assert math.hypot(*delta[:2]) < .005 and abs(delta[2]) < .3, delta
        height = tf.lookup_transform('base_footprint', 'base_link', rclpy.time.Time()).transform.translation.z
        if root is not None:
            offset, axes = mount_transform(root, 'base_link')
        else:
            offset, axes = np.array([0., 0., .08]), np.eye(3)
        assert math.isclose(height, offset[2], abs_tol=1e-6), height
        mounts = {}
        for frame in [laser] + ([OPTICAL] if camera else []):
            tf.lookup_transform('odom', frame, rclpy.time.Time())
            mount = tf.lookup_transform('base_link', frame, rclpy.time.Time()).transform
            p, q = mount.translation, mount.rotation
            mounts[frame] = [p.x, p.y, p.z]
            if root is not None:
                xyz, rot = mount_transform(root, frame)
                expected, rotation = axes.T @ (xyz-offset), axes.T @ rot
            elif frame == laser:
                expected, rotation = [.12, 0., .09], np.eye(3)
            else:
                expected = [.18, 0., .13]
                rotation = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
            cross = np.array([[0, -q.z, q.y], [q.z, 0, -q.x], [-q.y, q.x, 0]])
            actual = np.eye(3) + 2 * (q.w * cross + cross @ cross)
            assert np.allclose(actual, rotation, atol=1e-6), (frame, q)
            assert math.dist(mounts[frame], expected) < 1e-5, mounts
        data = dict(stage=stage, stamp=now(), world=relative(latest['pose'], origin) if measured else None,
                    odom=relative(latest['odom'], base),
                    tf=relative(planar(tr.translation, tr.rotation), base),
                    center_m=latest.get('scan'), age_s=now()-latest['hit'] if 'hit' in latest else None,
                    depth_m=latest.get('depth'), rgb=latest.get('rgb'), fx=k[0] if k else None, center_xyz=latest.get('xyz'),
                    points=latest.get('points'), counts=dict(count), frames=frames,
                    child=latest['child'])
        data.update(mounts=mounts, hits=len(hits), first_m=hits[0] if hits else None)
        hits.clear()
        print(json.dumps(data, allow_nan=False), flush=True)

    pub = node.create_publisher(TwistStamped, '/cmd_vel', 1) if drive else None
    deadline = time.monotonic()+12
    while not now() or any(key not in latest for key in required):
        spin()
        if time.monotonic() > deadline:
            raise RuntimeError(f"Missing clock or pose. Received {dict(count)}")
    wait(2)
    print("Received", dict(count), file=sys.stderr, flush=True)
    origin = latest.get('pose')
    base = latest['odom']
    sample('start')
    if not drive:
        return
    check()
    if not camera and not gazebo and not clear_floor:
        raise RuntimeError('Laser-only drive requires --clear-floor after a manual clearance check')
    if camera and not count['matched_depth']:
        raise RuntimeError('No valid depth and cloud pair with matching timestamps')
    if camera and (not latest.get('depth') or latest['depth'] < 1.2):
        raise RuntimeError('Check front clearance and depth before driving')

    def send(v, w, lateral=0.):
        msg = TwistStamped()
        msg.header.stamp = clock.now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = v
        msg.twist.linear.y = lateral
        msg.twist.angular.z = w
        pub.publish(msg)

    moves = [('forward', .2, 0., 0.), ('reverse', -.2, 0., 0.)]
    if omni:
        moves.extend([('strafe_left', 0., 0., .15), ('strafe_right', 0., 0., -.15)])
    moves.extend([('left', 0., math.pi/12, 0.), ('right', 0., -math.pi/12, 0.)])
    for name, v, w, lateral in moves:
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
                    send(v, w, lateral)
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
    parser.add_argument('--model', help='Prepared PR2 or Burger URDF (default: Diffbot)')
    parser.add_argument('--clear-floor', action='store_true', help='Confirm space around laser-only Hybrid')
    args = parser.parse_args()
    gz = args.backend == 'gazebo'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'] if gz else [])
    n = rclpy.create_node('robot_comparison')
    try:
        run(n, gz, args.drive, args.model, args.clear_floor)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
