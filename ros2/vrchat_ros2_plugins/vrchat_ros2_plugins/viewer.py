"""RViz display selection for a prepared Hybrid robot. No GUI dependencies."""
from pathlib import Path


def resolve_visuals(robot, model):
    """Resolve the uninstalled package emitted by prepare_robot.py for RViz."""
    root = Path(model).resolve().parent.parent
    prefix = f"package://{root.name}/"
    for asset in robot.findall("link/visual/geometry/mesh") + robot.findall(".//material/texture"):
        uri = asset.get("filename", "")
        if not uri.startswith(prefix):
            continue  # RViz may also know installed ROS packages.
        path = (root / uri[len(prefix):]).resolve()
        if not path.is_relative_to(root) or not path.is_file():
            raise ValueError(f"Missing or external visual: {uri}")
        asset.set("filename", path.as_uri())


def configuration(profile, panel=False, namespace="/vrchat"):
    # Use the full dock height so the state selector and reset button are visible.
    dock = ({"Class": "SimulationInterfacesPanel", "Name": "Simulator",
             "Service Namespace": namespace} if panel else
            {"Class": "rviz_common/Displays", "Name": "Displays"})
    displays = []

    def add(kind, name, **settings):
        displays.append({"Class": "rviz_default_plugins/" + kind, "Name": name,
                         "Enabled": True, "Value": True, **settings})

    def sensor(topic):
        return {"Value": topic, "Reliability Policy": "Best Effort",
                "Durability Policy": "Volatile", "History Policy": "Keep Last", "Depth": 2}

    add("Grid", "Floor", **{"Reference Frame": "odom", "Cell Size": 0.5, "Plane Cell Count": 24})
    add("RobotModel", "Robot", **{"Description Source": "Topic", "Description Topic": {
        "Value": "robot_description", "Durability Policy": "Transient Local",
        "Reliability Policy": "Reliable", "Depth": 1}})
    if profile.laser:
        add("LaserScan", "Scan", Topic=sensor(profile.scan), Style="Points",
            **{"Size (Pixels)": 5, "Color Transformer": "FlatColor", "Color": "255; 176; 60"})
    if profile.camera:
        add("LaserScan", "Depth scan", Topic=sensor(profile.camera + "/depth/scan"),
            Style="Points", **{"Size (Pixels)": 5, "Color Transformer": "FlatColor",
                               "Color": "0; 220; 255"})
        add("PointCloud2", "RGB-D", Topic=sensor(profile.camera + "/points"),
            Style="Points", **{"Size (Pixels)": 3, "Color Transformer": "RGB8"})
    return {"Panels": [dock], "Visualization Manager": {
        "Class": "", "Global Options": {"Fixed Frame": "world" if profile.pose else "odom", "Frame Rate": 30},
        "Displays": displays,
        "Views": {"Current": {"Class": "rviz_default_plugins/Orbit",
                              "Target Frame": "base_footprint", "Distance": 3.2,
                              "Focal Point": {"X": 0, "Y": 0, "Z": 0.25},
                              "Pitch": 0.48, "Yaw": 0.8}}},
        "Window Geometry": {"Width": 1280, "Height": 840}}
