"""Local VRChat menu driver for a PC avatar. No world or sensor access."""
import argparse
import math
from pathlib import Path
import socket
import sys
import time
import xml.etree.ElementTree as ET

for package in ('vrchat_ros2_bridge', 'vrchat_ros2_plugins'):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2' / package))

from vrchat_ros2_bridge.osc import EXTENT, PREFIX, messages, packet, pose_packets
from vrchat_ros2_plugins.profile import read_profile
from vrchat_ros2_plugins.velocity import STOP, VelocityControl

# Seconds, forward m/s, left m/s, CCW rad/s. Never depend on receiving a release.
MOVES = {
    'Forward': (2., .25, 0., 0.), 'Back': (2., -.25, 0., 0.),
    'Left': (2., 0., .25, 0.), 'Right': (2., 0., -.25, 0.),
    'TurnLeft': (1., 0., 0., math.pi/4), 'TurnRight': (1., 0., 0., -math.pi/4),
    'Pass': (8., .25, 0., 0.), 'Return': (8., -.25, 0., 0.),
}
MENU = PREFIX + 'Pilot_'


class Pilot:
    def __init__(self, now, extent=EXTENT, split=False):
        self.split = split
        self.drive = VelocityControl(now, extent)
        self.fixed = False
        self.end = now
        self.active = None
        self.last = now
        self.pressed = set()

    def stop(self, now):
        self.active = None
        self.drive.command(now, *STOP)

    def advance(self, now):
        if self.active:
            if now-self.last > .25:
                self.stop(self.last)
            elif now >= self.end:
                self.stop(self.end)
            else:
                self.drive.command(now, *MOVES[self.active][1:])
        self.last = now
        self.drive.advance(now)

    def event(self, key, now):
        self.advance(now)
        if key == 'Follow':
            self.fixed = False
            self.active = None
            self.drive = VelocityControl(now, self.drive.extent)
        elif key == 'Stop':
            self.stop(now)
        elif key == 'Anchor':
            if not self.fixed:
                self.fixed = True
        elif key in MOVES and self.fixed and not self.active:
            duration, vx, vy, w = MOVES[key]
            x, y, yaw = self.drive.pose
            x += duration*(vx*math.cos(yaw) - vy*math.sin(yaw))
            y += duration*(vx*math.sin(yaw) + vy*math.cos(yaw))
            if max(abs(x), abs(y)) > self.drive.extent + 1e-8:
                return 'Limit'
            self.active, self.end = key, now+duration
            self.drive.command(now, vx, vy, w)
        else:
            return 'Ignored'
        return key

    def read(self, datagrams, now):
        pending = []
        for data in datagrams:
            try:
                decoded = list(messages(data))
            except ValueError:
                continue
            for address, value in decoded:
                if address == '/avatar/change':
                    self.pressed.clear()
                    return self.event('Follow', now)
                if not address.startswith(MENU):
                    continue
                key = address[len(MENU):]
                if key not in MOVES and key not in ('Anchor', 'Stop', 'Follow'):
                    continue
                if value == 0:
                    self.pressed.discard(key)
                elif value == 1 and (key not in self.pressed or key in ('Stop', 'Follow')):
                    pending.append(key)
                    self.pressed.add(key)
        if pending:
            for key in ('Follow', 'Stop'):
                if key in pending:
                    return self.event(key, now)
            return self.event(pending[0], now)
        self.advance(now)
        return None

    def output(self):
        if self.fixed:
            return pose_packets(*self.drive.pose, compensate=True, extent=self.drive.extent, split=self.split)
        fine = (packet('XFine', 0.), packet('ZFine', 0.)) if self.split else ()
        return (*fine, packet('X', 0.), packet('Z', 0.), packet('Yaw', 0.), packet('Lock', False))


def run(rx, tx, target, extent=EXTENT, split=False):
    pilot = Pilot(time.monotonic(), extent, split)
    print("Pilot ready | Robot menu > 固定・実演 > 固定 | Ctrl+C: release and exit", flush=True)
    release_until = time.monotonic()+.35
    try:
        while True:
            batch = []
            for _ in range(256):
                try:
                    batch.append(rx.recv(65535))
                except BlockingIOError:
                    break
            now = time.monotonic()
            previous = pilot.active
            event = pilot.read(batch, now)
            if event == 'Follow':
                release_until = now+.35
            if event or previous != pilot.active:
                x, y, yaw = pilot.drive.pose
                print(f"{event or 'Done'} | {'Fixed' if pilot.fixed else 'Follow'} "
                      f"| x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.1f}", flush=True)
            if pilot.fixed or now < release_until:
                for data in pilot.output():
                    tx.sendto(data, target)
            time.sleep(.02)
    finally:
        pilot.event('Follow', time.monotonic())
        for _ in range(3):
            for data in pilot.output():
                tx.sendto(data, target)
            time.sleep(.02)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--listen', type=int, default=9001)
    parser.add_argument('--send', type=int, default=9000)
    parser.add_argument('--model', type=Path, help="Prepared avatar URDF for workspace scaling")
    args = parser.parse_args()
    profile = read_profile(ET.parse(args.model).getroot()) if args.model else None
    extent = profile.workspace_extent if profile else EXTENT
    print(f"Pilot workspace +/-{extent:g} m per axis")
    if args.listen == args.send:
        parser.error("Use separate ports")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, socket.socket(
            socket.AF_INET, socket.SOCK_DGRAM) as tx:
        rx.bind(('127.0.0.1', args.listen))
        rx.setblocking(False)
        try:
            run(rx, tx, ('127.0.0.1', args.send), extent, bool(profile and profile.split_position))
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
