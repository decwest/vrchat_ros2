"""Bake static COLLADA diffuse groups into opaque URDF visuals."""
from copy import deepcopy
import struct
import xml.etree.ElementTree as ET


def groups(path):
    try:
        import collada
        import numpy as np
    except ImportError as exc:
        raise ValueError("Install pycollada==0.9.3 for embedded DAE materials") from exc

    def reject_external(uri):
        raise ValueError(f"External COLLADA resources are unsupported: {uri}")

    with path.open("rb") as stream:
        scene = collada.Collada(stream, aux_file_loader=reject_external)
    if scene.scene is None or scene.controllers or scene.animations:
        raise ValueError(f"Expected a static COLLADA scene: {path}")
    unit = scene.assetInfo.unitmeter
    if unit is None:
        unit = 1.0
    if not np.isfinite(unit) or unit <= 0:
        raise ValueError(f"Invalid COLLADA unit: {path}")
    parts = {}
    for geometry in scene.scene.objects("geometry"):
        mirrored = np.linalg.det(geometry.matrix[:3, :3]) < 0
        for faces in geometry.primitives():
            if isinstance(faces, collada.polylist.BoundPolylist):
                faces = faces.triangleset()
            if not isinstance(faces, collada.triangleset.BoundTriangleSet):
                raise ValueError(f"Expected COLLADA triangles or convex polylists: {path}")
            if faces.material is None:
                raise ValueError(f"Missing COLLADA material binding: {path}")
            effect = faces.material.effect
            # Only diffuse RGBA is imported. Separate lighting and opacity channels are ignored.
            color = effect.diffuse
            if (not isinstance(color, tuple) or len(color) != 4 or color[3] != 1
                    or not all(0 <= v <= 1 for v in color)):
                raise ValueError(f"Expected an opaque COLLADA diffuse color: {path}")
            ids = faces.vertex_index
            if ids.size == 0 or ids.min() < 0 or ids.max() >= len(faces.vertex):
                raise ValueError(f"Invalid COLLADA triangle indices: {path}")
            vertices = faces.vertex[ids] * unit
            if scene.assetInfo.upaxis == "Y_UP":
                vertices = vertices[..., [0, 2, 1]] * [1, -1, 1]
            elif scene.assetInfo.upaxis == "X_UP":
                vertices = vertices[..., [2, 1, 0]] * [-1, 1, 1]
            elif scene.assetInfo.upaxis != "Z_UP":
                raise ValueError(f"Invalid COLLADA axis: {path}")
            if mirrored:
                vertices = vertices[:, ::-1]
            parts.setdefault(color, []).append(vertices)
    if not parts:
        raise ValueError(f"No COLLADA geometry: {path}")
    for color, chunks in parts.items():
        yield color, np.concatenate(chunks)


def expand_colors(robot, package, scratch, resolve):
    """Return a map of generated package URIs to temporary binary STL files."""
    generated, cache, colors = {}, {}, {}
    names = {m.get("name") for m in robot.iter("material")}
    directory = "vrchat_diffuse"
    while (package / directory).exists():
        directory += "_"
    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None or visual.find("material") is not None:
                continue
            uri = mesh.get("filename", "")
            if not uri.lower().endswith(".dae"):
                continue
            if uri not in cache:
                cache[uri] = []
                for color, vertices in groups(resolve(package, uri)):
                    import numpy as np
                    from mesh_reduction import STL
                    if color not in colors:
                        name = f"vrchat_diffuse_{len(colors)}"
                        while name in names:
                            name += "_"
                        names.add(name)
                        colors[color] = name
                        definition = ET.Element("material", name=name)
                        ET.SubElement(definition, "color", rgba=" ".join(map(str, color)))
                        robot.insert(0, definition)
                    path = scratch / f"{len(generated)}.stl"
                    records = np.zeros(len(vertices), dtype=STL)
                    records["v"] = vertices
                    with path.open("xb") as stream:
                        stream.write(struct.pack("<80sI", b"", len(records)))
                        records.tofile(stream)
                    target = f"package://{package.name}/{directory}/{path.name}"
                    generated[target] = path
                    cache[uri].append((target, colors[color]))
            index = list(link).index(visual)
            link.remove(visual)
            for i, (target, name) in enumerate(cache[uri]):
                part = deepcopy(visual)
                if i and part.get("name"):
                    part.set("name", f"{part.get('name')}_part{i}")
                part.find("geometry/mesh").set("filename", target)
                ET.SubElement(part, "material", name=name)
                link.insert(index + i, part)
    return generated
