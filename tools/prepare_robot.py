"""Prepare an expanded, sensor-free mesh URDF for the VRChat Hybrid importer."""
import argparse
from collections import Counter
import math
from pathlib import Path
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET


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


def read_robot(file, expand):
    if expand:
        import xacro
        robot = ET.fromstring(xacro.process_file(str(file)).toxml())
    else:
        robot = ET.parse(file).getroot()
    if robot.tag != "robot" or any("xacro" in e.tag for e in robot.iter()):
        raise ValueError("Expected an expanded URDF. Use --xacro for trusted Xacro input.")
    links = [link.get("name") for link in robot.findall("link")]
    if not all(links) or len(set(links)) != len(links):
        raise ValueError("Missing or duplicate link names")
    parents = {}
    for joint in robot.findall("joint"):
        child = joint.find("child").get("link")
        parent = joint.find("parent").get("link")
        if child not in links or parent not in links or child in parents:
            raise ValueError(f"Invalid joint {joint.get('name')}")
        parents[child] = parent
    for link in links:
        seen = set()
        while link in parents and link not in seen:
            seen.add(link)
            link = parents[link]
        if link in seen or link != "base_footprint":
            raise ValueError("Expected one tree rooted at base_footprint")
    for node in list(robot):
        if node.tag not in ("material", "link", "joint"):
            robot.remove(node)
        elif node.tag == "link":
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


def prepare(file, output, name, menu, drive, expand=False, budget=30000):
    file = file.resolve()
    package = file.parent.parent
    if file.parent.name != "urdf" or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
        raise ValueError("Expected PACKAGE/urdf/FILE and a lowercase ROS model name")
    if not menu.strip() or drive not in ("omni", "differential") or not 1 <= budget <= 30000:
        raise ValueError("Check menu label, drive and triangle budget")
    dest = output.resolve() / package.name
    if dest.exists() or dest.is_relative_to(package):
        raise ValueError("Choose a new destination outside the input package")
    robot = read_robot(file, expand)
    robot.set("name", name)
    ET.SubElement(robot, "vrchat", menu=menu, drive=drive)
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
        path = asset_path(package, mesh.get("filename", ""))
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
            dst = stage / src.relative_to(package)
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
        stage.rename(dest)
    print(f"{name}: {before} -> {after} triangles, max bounds change {peak:.3f} mm")
    print(dest / rel)
    return dest / rel


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--name", required=True)
    parser.add_argument("--menu", required=True)
    parser.add_argument("--drive", choices=("differential", "omni"), default="differential")
    parser.add_argument("--xacro", dest="expand", action="store_true", help="Expand a trusted Xacro input")
    parser.add_argument("--budget", type=int, default=30000)
    prepare(**vars(parser.parse_args()))
