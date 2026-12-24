"""Read-only checks for a local PC VRChat setup. Run with the setup interpreter."""
import argparse
from importlib import metadata
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

EDITOR = "2022.3.22f1"
SDK = "3.10.7"
PACKAGE = "dev.decwest.vrchat-ros2"


def probe(*args, timeout=8):
    """Return stdout on success. Keep native diagnostics out of JSON."""
    try:
        p = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           stdin=subprocess.DEVNULL, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if p.returncode:
        return None
    return p.stdout.decode("utf-8", errors="replace").replace("\0", "").strip()


def read_object(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
        return data if isinstance(data, dict) else {}
    except (ValueError, OSError):
        return {}


def project_checks(project, add):
    try:
        version = (project / "ProjectSettings/ProjectVersion.txt").read_text(encoding="utf-8")
    except (OSError, ValueError):
        version = ""
    match = re.search(r"^m_EditorVersion:\s*(\S+)", version, re.M)
    if not match:
        add("project", "fail", "Select a Unity project root with ProjectSettings/ProjectVersion.txt.")
        return
    add("project", "ok" if match[1] == EDITOR else "warn", f"Unity {match[1]} (tested {EDITOR})")
    packages = project / "Packages"
    avatars = read_object(packages / "com.vrchat.avatars/package.json")
    version = avatars.get("version") if avatars.get("name") == "com.vrchat.avatars" else None
    if not version:
        add("avatars", "fail", "Restore the Avatars SDK in Creator Companion.")
    else:
        add("avatars", "ok" if version == SDK else "warn", f"Avatars SDK {version} (tested {SDK})")
    deps = read_object(packages / "manifest.json").get("dependencies")
    ref = deps.get(PACKAGE, "") if isinstance(deps, dict) else ""
    folder = packages / PACKAGE
    if isinstance(ref, str) and ref.startswith("file:"):
        folder = packages / ref[5:]
    present = read_object(folder / "package.json").get("name") == PACKAGE
    add("unity_package", "ok" if present else "fail",
        "Local UPM package found. Verify compilation in Unity." if present else
        "Add unity/VRChatROS2/package.json from disk in Unity.")


def session_checks(add):
    output = probe("docker", "exec", "vrchat-ros2", "bash", "-c",
                   "source /ws/install/setup.bash && ros2 run vrchat_ros2_bridge sim status",
                   timeout=18)
    if not output:
        add("session", "fail", "Check the running vrchat-ros2 container and default /vrchat services.")
        return
    fields = dict(line.split(" ", 1) for line in output.splitlines() if " " in line)
    state = fields.get("state")
    if state not in {"PAUSED", "PLAYING", "STOPPED"} or "ready" not in fields:
        add("session", "fail", "Session diagnostics missing. Retry after bringup.")
        return
    add("session", "ok" if fields["ready"] == "True" else "warn",
        f"{state}, ready={fields['ready']}. See sim status for details.")
    for key in ("external", "lock_age_s", "pose_age_s", "scan_age_s", "depth_age_s", "center_depth"):
        if key in fields:
            value = fields[key]
            add(key, "warn" if value in ("False", "unavailable") else "info", value)


def diagnose(args):
    checks = []

    def add(name, status, detail):
        checks.append(dict(name=name, status=status, detail=detail))

    windows = sys.platform == "win32"
    add("host", "ok" if windows else "warn",
        "Windows" if windows else "Use Windows Python for PC VRChat and Spout.")
    add("python", "ok" if sys.version_info[:2] == (3, 12) else "warn",
        f"{sys.version.split()[0]} (tested 3.12)")
    for package, pin in [("numpy", None), ("pymeshlab", "2025.7.post1"), ("xacro", "2.2.0")]:
        try:
            version = metadata.version(package)
        except metadata.PackageNotFoundError:
            add(package, "fail", "Install the first-drive dependencies in this interpreter.")
        else:
            add(package, "ok" if not pin or pin == version else "warn",
                version if not pin else f"{version} (tested {pin})")

    if windows:
        editor = args.editor or Path(os.environ.get("ProgramFiles", "C:/Program Files")) / (
            f"Unity/Hub/Editor/{EDITOR}/Editor/Unity.exe")
        add("editor", "ok" if editor.is_file() else "warn",
            "Editor executable found." if editor.is_file() else "Check Unity Hub or specify --editor.")
        tasks = probe("tasklist.exe", "/FI", "IMAGENAME eq VRChat.exe", "/FO", "CSV", "/NH")
        running = tasks and '"vrchat.exe"' in tasks.lower()
        add("vrchat", "ok" if running else "warn",
            "VRChat process found." if running else "VRChat process not confirmed. Start it for live tests.")
    if args.project:
        project_checks(args.project, add)
    else:
        add("project", "info", "Pass --project PATH to check Unity, the SDK and local UPM package.")

    if args.ros or args.session:
        if windows:
            wsl = probe("wsl.exe", "--list", "--verbose")
            wsl2 = bool(wsl and re.search(r"\s2\s*$", wsl, re.M))
            add("wsl2", "ok" if wsl2 else "warn",
                "WSL 2 distribution listed." if wsl2 else "Check wsl --list --verbose.")
            ports = probe("netstat.exe", "-an", "-p", "udp")
            for port in (9000, 9001):
                bound = bool(ports and re.search(rf"(?im)^\s*UDP\s+\S+:{port}\s", ports))
                expected = port == 9000 or args.session
                detail = "unknown" if ports is None else ("bound" if bound else "not seen")
                add(f"udp_{port}", "info" if ports is not None and bound == expected else "warn",
                    f"{detail}. A binding alone cannot verify OSC feedback or ownership.")
        engine = probe("docker", "info", "--format", "{{.OSType}}") if shutil.which("docker") else None
        if engine != "linux":
            add("docker", "fail", "Start Docker Desktop with Linux containers and check the Docker context.")
        else:
            add("docker", "ok", "Linux engine reachable.")
            if args.session:
                session_checks(add)
            else:
                found = probe("docker", "image", "inspect", "--format", "{{.Id}}", args.image)
                add("image", "ok" if found else "fail",
                    args.image if found else "Build the image in the session guide or select --image.")
    if args.spout:
        result = probe(sys.executable, "-c",
                       "import SpoutGL, sys\nwith SpoutGL.SpoutReceiver() as rx:\n"
                       " print(int(sys.argv[1] in rx.getSenderList()))", args.spout)
        if result is None:
            add("spout", "fail", "Check Windows Python and SpoutGL in the robot guide.")
        elif result.splitlines()[-1:] == ["1"]:
            add("spout", "ok", "Sender listed. Frame decoding still needs live verification.")
        else:
            add("spout", "warn", "Check Spout Stream and the sender name.")
    return checks


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Print a single JSON report")
    parser.add_argument("--project", type=Path, help="Unity Avatars project root")
    parser.add_argument("--editor", type=Path, help="Custom Unity.exe location")
    parser.add_argument("--ros", action="store_true", help="Check Docker, WSL and OSC ports")
    parser.add_argument("--image", default="vrchat-ros2:desktop", help="Image to inspect with --ros")
    parser.add_argument("--session", action="store_true", help="Query sim status in the running default container")
    parser.add_argument("--spout", nargs="?", const="VRCSender1", help="Look for a Spout sender")
    args = parser.parse_args(argv)
    checks = diagnose(args)
    failed = any(c["status"] == "fail" for c in checks)
    if args.json:
        print(json.dumps(dict(schema_version=1, failed=failed, checks=checks)))
    else:
        for item in checks:
            print("[{status}] {name}  {detail}".format(**item))
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
