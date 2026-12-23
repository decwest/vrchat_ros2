"""Capture OSC on the container interface. No avatar, external peer or sensor required."""
import os
import signal
import socket
import subprocess
import sys
import time

from vrchat_ros2_bridge.osc import messages, PREFIX


def run(sock, route):
    trial = subprocess.Popen([sys.executable, "tools/sync_trial.py", route])
    values = {key: [] for key in ("X", "Z", "Yaw", "Lock")}
    deadline = time.monotonic()+45
    try:
        while trial.poll() is None:
            if time.monotonic() > deadline:
                raise TimeoutError(route)
            try:
                for address, value in messages(sock.recv(1024)):
                    values[address[len(PREFIX):]].append(value)
            except socket.timeout:
                continue
        assert trial.returncode == 0
        assert values["Lock"] and all(values["Lock"])
        assert abs(max(values["Z"])*5 - (.5 if route == "motion" else 2.)) < .04
        if route == "motion":
            assert abs(min(values["X"])*5 + .5) < .04
            assert abs(min(values["Yaw"])*180 + 90) < 3
        for axis, scale, tolerance in [("X", 5, .04), ("Z", 5, .04), ("Yaw", 180, 3)]:
            assert abs(values[axis][-1]*scale) < tolerance, (axis, values[axis][-1])
        print("PASS", route, len(values["Lock"]), "locked frames", flush=True)
    finally:
        if trial.poll() is None:
            trial.terminate()
            trial.wait(timeout=5)


if __name__ == "__main__":
    # Keep the two-client trial separate from ros_plugins and its cmd_vel endpoint.
    os.environ["ROS_DOMAIN_ID"] = "87"
    if os.environ.get("ROS_DISTRO") == "humble":
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
    else:
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        host = socket.gethostbyname(socket.gethostname())
        sock.bind((host, 19002))
        sock.settimeout(.5)
        launch = subprocess.Popen(["ros2", "launch", "vrchat_ros2_examples", "sync.launch.py",
                                   "osc_host:=" + host, "osc_port:=19002"])
        try:
            run(sock, "motion")
            run(sock, "pass")
        finally:
            launch.send_signal(signal.SIGINT)
            launch.wait(timeout=20)
        while True:
            if (PREFIX + "Lock", False) in messages(sock.recv(1024)):
                print("PASS unlock")
                break
