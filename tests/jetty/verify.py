"""Check a complete Jetty JSONL run against the wall in room.sdf."""
import argparse
import json
import math
from pathlib import Path


def verify(robot, rows):
    stages = ['start', 'forward', 'reverse']
    if robot == 'pr2':
        stages += ['strafe_left', 'strafe_right']
    stages += ['left', 'right']
    if [s['stage'] for s in rows] != stages:
        raise ValueError(f'Expected {stages}')
    laser, offset = {'burger': ('base_scan', -.032), 'pr2': ('base_laser_link', .275),
                     'diffbot': ('laser_link', .12)}[robot]
    for s in rows:
        if s['frames'].get('scan') != laser or not s['hits'] or s['age_s'] > .25:
            raise ValueError(f"Missing or stale scan at {s['stage']}")
        if robot != 'burger' and (not s['counts'].get('matched_depth') or s['depth_m'] is None):
            raise ValueError('Missing RGB-D data')
        if any(not math.isfinite(v) for key in ('world', 'tf', 'odom') for v in s[key]):
            raise ValueError('Nonfinite motion data')
        if math.dist(s['tf'][:2], s['odom'][:2]) > .005 or abs(s['tf'][2]-s['odom'][2]) > .3:
            raise ValueError('TF disagrees with odometry')
        x, y, yaw = s['world']
        # The wall is perpendicular to the initial forward axis.
        predicted = (2.5-x)/math.cos(math.radians(yaw))-offset
        if not math.isclose(s['center_m'], predicted, abs_tol=.015):
            raise ValueError(f"Unexpected wall range at {s['stage']}")
        goal = (.4 if s['stage'] == 'forward' else 0., .3 if s['stage'] == 'strafe_left' else 0.)
        angle = 30 if s['stage'] == 'left' else 0
        if math.dist((x, y), goal) > .02 or abs(yaw-angle) > 4:
            raise ValueError(f"Unexpected world displacement at {s['stage']}")
    if robot != 'burger':
        change = rows[0]['depth_m'] - rows[1]['depth_m']
        if not math.isclose(change, rows[1]['world'][0], abs_tol=.015):
            raise ValueError('Depth change disagrees with displacement')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('robot', choices=['pr2', 'burger', 'diffbot'])
    parser.add_argument('log', type=Path)
    args = parser.parse_args()
    verify(args.robot, [json.loads(line) for line in args.log.read_text().splitlines()])
    print('PASS', args.robot)
