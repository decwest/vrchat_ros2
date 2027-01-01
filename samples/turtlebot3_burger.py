"""Build the Burger sample from pinned ROBOTIS sources, without vendoring meshes."""
import argparse
import hashlib
import shutil
from pathlib import Path
import sys
import tempfile
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from prepare_robot import prepare

REVISION = "0def6a8d61f169a5727846a6aa7d79ebf4406b0a"
BASE = f"https://raw.githubusercontent.com/ROBOTIS-GIT/turtlebot3/{REVISION}/"
URDF = "urdf/turtlebot3_burger.urdf"
FILES = {
    URDF: "bc453d08d6a3f2da1530201a15807edafffa5158c291dc40f5edb19ae35ca603",
    "meshes/bases/burger_base.stl": "7d7f3329a437b43bbcbbec59f9a2d1df1d88b59c3882c543d979baf73670f025",
    "meshes/wheels/left_tire.stl": "578c9452ee51c2f71e5e6723b503d784e58a6ac317fa53ee308e645f204c8d6a",
    "meshes/wheels/right_tire.stl": "407aaf271ba7051c6186b220e1dc36b2a6eca688fced66a3347f49747b684596",
    "meshes/sensors/lds.stl": "98f0bd7046159f83caab9509293112ef13534368535669124b91b5114c3132f6",
    "LICENSE": "f9946796a8a5bd5981565142fa42e3b0cc36aef6f80e86beaf5905b3c0fef1b5",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workspace-extent", type=float, metavar="METRES",
                        help="Planar travel per axis from the start (default +/-5 m)")
    parser.add_argument("--pose", action="store_true", help="Include world pose without RGB-D")
    parser.add_argument("--lidar", action="store_true", help="Install 19 local VRCRaycast beams")
    parser.add_argument("--lidar-targets", nargs="+", choices=("world", "self", "others"),
                        help="Avatar build targets for --lidar (default: world)")
    args = parser.parse_args()
    if args.lidar_targets and not args.lidar:
        parser.error("--lidar-targets requires --lidar")
    mappings = ["vrchat_lidar:=true"] if args.lidar else []
    if args.lidar_targets:
        mappings.extend(f"observe_{k}:={str(k in args.lidar_targets).lower()}"
                        for k in ("world", "self", "others"))
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp) / "turtlebot3_description"
        for path, expected in FILES.items():
            url = BASE + ("LICENSE" if path == "LICENSE" else source.name + "/" + path)
            with urlopen(url, timeout=45) as response:
                data = response.read(6000000)
            if hashlib.sha256(data).hexdigest() != expected:
                raise ValueError(f"Unexpected file contents: {url}")
            dest = source / path
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(data)
        shared = Path(__file__).with_name("burger.urdf.xacro")
        model = prepare(shutil.copyfile(shared, source / "urdf" / shared.name),
                        args.output, "turtlebot3_burger", "Burger",
                        expand=True, pose=args.pose, xacro_arg=mappings, workspace_extent=args.workspace_extent)
        package = model.parent.parent
        (package / "LICENSE").write_bytes((source / "LICENSE").read_bytes())
        (package / "SOURCE.txt").write_text(
            f"ROBOTIS-GIT/turtlebot3 {REVISION}\n{BASE}turtlebot3_description/\n"
            "Modified for VRChat: expanded, visual-only URDF and simplified STL meshes.\n",
            encoding="utf-8")


if __name__ == "__main__":
    main()
