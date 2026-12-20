"""Relay rays and anonymous avatar changes, optionally also Hybrid control feedback."""
import argparse
import math
from pathlib import Path
import re
import socket
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2/vrchat_ros2_bridge'))
from vrchat_ros2_bridge.osc import messages, packet, PREFIX

RAY = re.compile(re.escape(PREFIX) + r'(R(?:0[0-9]|1[0-8])_Ratio)')


def filtered(data, *, feedback=False):
    try:
        for address, value in messages(data):
            if feedback and address in (PREFIX + 'External', PREFIX + 'Lock') and type(value) is bool:
                yield packet(address[len(PREFIX):], value)
            if address == '/avatar/change':
                # Clear the downstream scan without forwarding the avatar ID.
                yield b'/avatar/change\0\0,T\0\0'
            match = RAY.fullmatch(address)
            if match and type(value) is float and 0 <= value <= 1:
                yield packet(match[1], value)
    except ValueError:
        return


def relay(rx, tx, feedback, running, *, verbose=False):
    """Run until the owner stops. Check child health even when OSC is idle."""
    rx.settimeout(.2)
    last = time.monotonic()
    received = forwarded = errors = 0
    while running():
        try:
            data = rx.recv(65535)
            received += 1
            for ray in filtered(data, feedback=feedback):
                tx.sendto(ray, ('127.0.0.1', 19001))
                forwarded += 1
        except socket.timeout:
            pass
        except OSError:
            errors += 1
        if time.monotonic()-last >= 1:
            if verbose or errors:
                print(f'local={received} forwarded={forwarded} errors={errors}', flush=True)
            last = time.monotonic()
            received = forwarded = errors = 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=math.inf)
    parser.add_argument('--feedback', action='store_true', help='Also forward Hybrid External and Lock')
    args = parser.parse_args()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, socket.socket(
            socket.AF_INET, socket.SOCK_DGRAM) as tx:
        rx.bind(('127.0.0.1', 9001))
        end = time.monotonic() + args.seconds
        relay(rx, tx, args.feedback, lambda: time.monotonic() < end, verbose=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
