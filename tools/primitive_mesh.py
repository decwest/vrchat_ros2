"""Convert URDF boxes and Z-axis cylinders to binary STL for Hybrid imports."""
import itertools
import math
import struct
import xml.etree.ElementTree as ET


def dimensions(values, count):
    sizes = tuple(map(float, values))
    if len(sizes) != count or not all(0 < v < math.inf for v in sizes):
        raise ValueError("Expected finite positive primitive dimensions")
    return sizes


def box(shape):
    size = dimensions(shape.get("size", "").split(), 3)
    for axis, sign in itertools.product(range(3), (-1, 1)):
        corners = []
        for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            point = [0.] * 3
            for i, direction in enumerate((sign, u, v * sign)):
                j = (axis + i) % 3
                point[j] = direction * size[j] / 2
            corners.append(point)
        a, b, c, d = corners
        yield a, b, c
        yield a, c, d


def cylinder(shape):
    radius, length = dimensions((shape.get("radius", ""), shape.get("length", "")), 2)
    z = length / 2
    ring = [(radius * math.cos(i * math.tau / 32), radius * math.sin(i * math.tau / 32))
            for i in range(32)]
    for a, b in zip(ring, ring[1:] + ring[:1]):
        low, high = (*a, -z), (*a, z)
        next_low, next_high = (*b, -z), (*b, z)
        yield low, next_low, next_high
        yield low, next_high, high
        yield (0., 0., z), high, next_high
        yield (0., 0., -z), next_low, low


def expand_primitives(robot, package, scratch, generated, report):
    directory = "vrchat_primitives"
    while (package / directory).exists():
        directory += "_"
    material = "vrchat_default"
    names = {m.get("name") for m in robot.iter("material")}
    while material in names:
        material += "_"
    for i, visual in enumerate(robot.findall("link/visual")):
        geometry = visual.find("geometry")
        if geometry is None or len(geometry) != 1:
            raise ValueError("Expected one visual geometry")
        shape = geometry[0]
        if shape.tag == "mesh":
            continue
        if shape.tag not in ("box", "cylinder"):
            raise ValueError(f"Unsupported Hybrid primitive: {shape.tag}")
        faces = list(box(shape) if shape.tag == "box" else cylinder(shape))
        path = scratch / f"primitive_{i}.stl"
        with path.open("xb") as output:
            output.write(struct.pack("<80sI", b"", len(faces)))
            for a, b, c in faces:
                # The STL reduction pass computes normals after conversion.
                output.write(struct.pack("<12fH", 0., 0., 0., *a, *b, *c, 0))
        uri = f"package://{package.name}/{directory}/{path.name}"
        generated[uri] = path
        geometry.remove(shape)
        ET.SubElement(geometry, "mesh", filename=uri)
        if visual.find("material") is None:
            if material not in names:
                default = ET.SubElement(robot, "material", name=material)
                ET.SubElement(default, "color", rgba="0.7 0.7 0.7 1")
                names.add(material)
            ET.SubElement(visual, "material", name=material)
        report.add("ADAPTED", f"visual[{i}].{shape.tag}", f"binary STL, {len(faces)} triangles")
