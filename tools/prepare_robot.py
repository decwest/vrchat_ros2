"""Prepare a mesh URDF and Gazebo system profile for the VRChat Hybrid importer."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import re
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from xml.parsers.expat import ExpatError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.compatibility import Report
from vrchat_ros2_plugins.profile import configure, read_profile


def asset_path(package, uri):
    prefix = f"package://{package.name}/"
    if not uri.startswith(prefix):
        raise ValueError(f"Expected {prefix} in {uri}")
    parts = uri[len(prefix):].split("/")
    if any(p in ("", ".", "..") or ":" in p or "\\" in p for p in parts):
        raise ValueError(f"Unsafe package path: {uri}")
    path = package.joinpath(*parts)
    if not path.resolve().is_relative_to(package.resolve()) or not path.is_file():
        raise ValueError(f"Missing or external asset: {uri}")
    return path


def read_robot(file, expand, mappings=None, base_height=None):
    if expand:
        import xacro
        # Resolve direct self-includes even on Windows without an ament index.
        xacro.init_stacks(str(file))
        doc = xacro.parse(file.read_text(encoding="utf-8-sig"))
        package = file.parent.parent
        prefix = f"$(find {package.name})/"
        for include in doc.getElementsByTagName("xacro:include"):
            path = include.getAttribute("filename")
            if path.startswith(prefix):
                include.setAttribute("filename", "../" + path[len(prefix):])
        try:
            xacro.process_doc(doc, mappings=dict(mappings or {}))
        except xacro.XacroException as exc:
            raise ValueError(f"Xacro expansion failed: {exc}") from exc
        robot = ET.fromstring(doc.toxml())
    else:
        robot = ET.parse(file).getroot()
    if robot.tag != "robot" or any("xacro" in e.tag for e in robot.iter()):
        raise ValueError("Expected an expanded URDF. Use --xacro for trusted Xacro input.")
    links = [link.get("name") for link in robot.findall("link")]
    if not links or not all(links) or len(set(links)) != len(links):
        raise ValueError("Missing or duplicate link names")
    parents = {}
    for joint in robot.findall("joint"):
        endpoints = [joint.find(tag) for tag in ("child", "parent")]
        child, parent = (e.get("link") if e is not None else None for e in endpoints)
        if child not in links or parent not in links or child in parents:
            raise ValueError(f"Invalid joint {joint.get('name')}")
        parents[child] = parent
    # Keep the output frame contract shared by the ROS bridge and Unity importer.
    roots = set(links) - parents.keys()
    if roots == {"base_link"}:
        if "base_footprint" in links:
            raise ValueError("base_footprint already exists below base_link")
        height = 0.0 if base_height is None else base_height
        if not math.isfinite(height):
            raise ValueError("--base-height must be finite")
        names = {j.get("name") for j in robot.findall("joint")}
        name = "vrchat_base_mount"
        while name in names:
            name += "_"
        ET.SubElement(robot, "link", name="base_footprint")
        mount = ET.SubElement(robot, "joint", name=name, type="fixed")
        ET.SubElement(mount, "parent", link="base_footprint")
        ET.SubElement(mount, "child", link="base_link")
        ET.SubElement(mount, "origin", xyz=f"0 0 {height}")
        parents["base_link"] = "base_footprint"
    elif roots != {"base_footprint"}:
        raise ValueError("Expected one tree rooted at base_footprint or base_link")
    elif base_height is not None:
        raise ValueError("--base-height requires a base_link root")
    for link in links:
        seen = set()
        while link in parents and link not in seen:
            seen.add(link)
            link = parents[link]
        if link in seen or link != "base_footprint":
            raise ValueError("Expected one tree rooted at base_footprint")
    for node in list(robot):
        if node.tag == "link":
            for elem in list(node):
                if elem.tag != "visual":
                    node.remove(elem)
    if not robot.findall("link/visual"):
        raise ValueError("No visual geometry")
    return robot


def allocate(counts, uses, budget):
    # Count repeated mesh instances, even though each asset is converted only once.
    if sum(n * uses[p] for p, n in counts.items()) <= budget:
        return counts
    floor = {p: min(n, 32) for p, n in counts.items()}
    remaining = budget - sum(n * uses[p] for p, n in floor.items())
    if remaining < 0:
        raise ValueError("Too many visuals for this budget")
    weights = {p: math.sqrt(n - floor[p]) for p, n in counts.items()}
    total = sum(w * uses[p] for p, w in weights.items())
    return {p: min(n, floor[p] + int(remaining * weights[p] / total)) for p, n in counts.items()}


def prepare(file, output, name, menu, drive=None, expand=False, budget=30000,
            lidar=None, rgbd=None, pose=False, xacro_arg=(), joint=(), base_height=None,
            dae_axis="asset", dae_axis_override=(), workspace_extent=None, position_sync=None):
    file = file.resolve()
    package = file.parent.parent
    if file.parent.name != "urdf" or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
        raise ValueError("Expected PACKAGE/urdf/FILE and a lowercase ROS model name")
    if not menu.strip() or drive not in (None, "omni", "differential") or not 1 <= budget <= 30000:
        raise ValueError("Check menu label, drive and triangle budget")
    dest = output.resolve() / package.name
    if dest.exists() or dest.is_relative_to(package):
        raise ValueError("Choose a new destination outside the input package")
    mappings = {}
    for assignment in xacro_arg:
        key, sep, value = assignment.partition(":=")
        if not expand or not sep or not key or key in mappings:
            raise ValueError("Use --xacro with unique --xacro-arg name:=value assignments")
        mappings[key] = value
    report = Report()
    robot = read_robot(file, expand, mappings, base_height)
    movable = [j for j in robot.findall("joint") if j.get("type") != "fixed"]
    if movable:
        report.add("ADAPTED", "joints", f"{len(movable)} movable joints rendered in a static pose")
    if joint:
        from fixed_pose import bake_pose
        bake_pose(robot, joint)
    robot.set("name", name)
    configure(robot, menu, drive, lidar, rgbd, pose, extent=workspace_extent, position_sync=position_sync,
              report=report)
    from dae_materials import expand_colors
    from primitive_mesh import expand_primitives
    with tempfile.TemporaryDirectory() as scratch:
        generated = expand_colors(robot, package, Path(scratch), asset_path,
                                  dae_axis, dae_axis_override)
        expand_primitives(robot, package, Path(scratch), generated, report)
        return write_assets(robot, package, dest, output, name, budget, generated, report)


def write_assets(robot, package, dest, output, name, budget, generated, report):
    relative = {path: uri.split("/", 3)[3] for uri, path in generated.items()}
    uses, counts, scales = Counter(), {}, {}
    copies = set()
    for texture in robot.findall(".//material/texture"):
        path = asset_path(package, texture.get("filename", ""))
        if path.suffix.lower() != ".png":
            raise ValueError("Only PNG textures are supported")
        copies.add(path)
    panels = 0
    for visual in robot.findall("link/visual"):
        mesh = visual.find("geometry/mesh")
        if mesh is None or visual.find("material") is None:
            raise ValueError("Expected a mesh visual with material")
        uri = mesh.get("filename", "")
        path = generated.get(uri) or asset_path(package, uri)
        scale = list(map(float, mesh.get("scale", "1 1 1").split()))
        if len(scale) != 3 or not all(math.isfinite(x) and x > 0 for x in scale):
            raise ValueError(f"Invalid scale: {path}")
        if path.suffix.lower() == ".dae":
            copies.add(path)
            panels += sum(int(t.get("count")) for t in ET.parse(path).iterfind(".//{*}triangles"))
        elif path.suffix.lower() == ".stl":
            with path.open("rb") as stream:
                stream.seek(80)
                n = int.from_bytes(stream.read(4), "little")
            if not n or path.stat().st_size != 84 + 50*n:
                raise ValueError(f"Expected binary STL: {path}")
            counts[path] = n
            uses[path] += 1
            scales[path] = max(max(scale), scales.get(path, 0))
        else:
            raise ValueError(f"Unsupported mesh: {path}")
    if panels > budget:
        raise ValueError("Panel budget exceeded")
    targets = allocate(counts, uses, budget - panels)
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        stage = Path(tmp) / package.name
        (stage / "urdf").mkdir(parents=True)
        before = after = panels
        peak = 0.
        for src in sorted(copies | counts.keys()):
            dst = stage / (relative.get(src) or src.relative_to(package))
            dst.parent.mkdir(parents=True, exist_ok=True)
            if src in copies:
                shutil.copyfile(src, dst)
                continue
            from mesh_reduction import simplify
            old, new, error = simplify(src, dst, targets[src], scales[src], pin_bounds=True)
            before += uses[src] * old
            after += uses[src] * new
            peak = max(peak, error)
        if after > budget:
            raise ValueError(f"Visual budget exceeded: {after} > {budget}")
        ET.indent(robot)
        rel = Path("urdf") / (name + ".urdf")
        ET.ElementTree(robot).write(stage / rel, encoding="utf-8", xml_declaration=True)
        details = dict(schema=1, profile=vars(read_profile(robot)), entries=report.entries)
        (stage / "compatibility.json").write_text(json.dumps(details, indent=2) + "\n", encoding="utf-8")
        stage.rename(dest)
    print(f"{name}: {before} -> {after} triangles, max bounds change {peak:.3f} mm")
    print(dest / rel)
    return dest / rel


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--check", action="store_true", help="Trial conversion in a temporary directory")
    parser.add_argument("--name", required=True)
    parser.add_argument("--menu", required=True)
    parser.add_argument("--drive", choices=("differential", "omni"), help="Fallback if no motion system")
    parser.add_argument("--lidar", help="Name of a planar lidar, gpu_lidar or Classic ray")
    parser.add_argument("--rgbd", help="Adapt rgbd_camera or add Unity depth to a named camera")
    parser.add_argument("--pose", action="store_true", help="Include world pose without RGB-D")
    parser.add_argument("--xacro", dest="expand", action="store_true", help="Expand a trusted Xacro input")
    parser.add_argument("--xacro-arg", action="append", default=[], metavar="NAME:=VALUE")
    parser.add_argument("--position-sync", choices=("single", "split"),
                        help="OSC position encoding for remote observers")
    parser.add_argument("--workspace-extent", type=float, metavar="METRES",
                        help="Planar travel from the start on each axis, +/-0.01..200 m (default 5)")
    parser.add_argument("--base-height", type=float, metavar="METRES",
                        help="Signed Z of a base_link root above the generated base_footprint (default 0)")
    parser.add_argument("--dae-axis", choices=("asset", "urdf"), default="asset",
                        help="Embedded DAE colors: apply up_axis (asset, default) or keep link-local "
                             "coordinates when URDF already handles orientation (urdf)")
    parser.add_argument("--dae-axis-override", action="append", default=[], metavar="URI=MODE",
                        help="Override --dae-axis for a package:// mesh (repeatable)")
    parser.add_argument("--budget", type=int, default=30000)
    parser.add_argument("--joint", action="append", default=[], metavar="NAME:=VALUE",
                        help="Freeze all joints, specifying radians or metres (repeatable, rest zero)")
    options = vars(parser.parse_args())
    check = options.pop("check")
    if check == (options["output"] is not None):
        parser.error("Supply an output directory or use --check without an output directory")
    try:
        if check:
            with tempfile.TemporaryDirectory() as trial:
                options["output"] = Path(trial)
                prepare(**options)
            print("Hybrid conversion check passed. No output retained.")
        else:
            prepare(**options)
    except (ValueError, OSError, ET.ParseError, ExpatError, OverflowError) as exc:
        parser.exit(1, f"[REJECTED] {exc}\n")
