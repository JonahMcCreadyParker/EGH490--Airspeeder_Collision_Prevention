"""Build a static Gazebo route preview; does not start PX4 or command flight."""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET


def child(parent, tag, text=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if text is not None:
        element.text = str(text)
    return element


def visual(link, name, pose, colour):
    item = child(link, "visual", name=name)
    child(item, "pose", " ".join(str(v) for v in pose))
    material = child(item, "material")
    for tag in ("ambient", "diffuse", "emissive"):
        child(material, tag, colour)
    child(item, "cast_shadows", "false")
    return child(item, "geometry")


def line(link, name, a, b, height, colour, radius=1.3):
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length < 1e-6:
        raise ValueError(f"Zero-length horizontal segment: {name}")
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    geometry = visual(link, name, [(a[0]+b[0])/2, (a[1]+b[1])/2,
                                   height, 0, math.pi/2, yaw], colour)
    cylinder = child(geometry, "cylinder")
    child(cylinder, "radius", radius)
    child(cylinder, "length", length)


def build(workspace, height):
    if not math.isfinite(height):
        raise ValueError("Preview height must be finite.")
    source = workspace / "simulation/routes/bend_lap_path_raw.csv"
    with source.open(newline="", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    points = [tuple(float(row[key]) for key in ("x_m", "y_m", "z_m"))
              for row in rows]
    if len(points) < 4 or not all(math.isfinite(v) for p in points for v in p):
        raise ValueError("Expected at least four finite CSV points.")
    if math.dist(points[0], points[-1]) > 1e-3:
        raise ValueError("The CSV must repeat its starting point at the end.")
    lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
    area = sum(a[0]*b[1] - b[0]*a[1]
               for a, b in zip(points, points[1:])) / 2
    if abs(area) < 1e-6:
        raise ValueError("The route has no usable enclosed area.")
    bounds = [[min(p[i] for p in points), max(p[i] for p in points)]
              for i in range(3)]

    world_file = workspace / "simulation/worlds/bend_px4.sdf"
    tree = ET.parse(world_file)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError("Cannot find the world in bend_px4.sdf.")
    model = child(world, "model", name="bend_route_preview")
    child(model, "static", "true")
    link = child(model, "link", name="route")
    for i, (a, b) in enumerate(zip(points, points[1:])):
        line(link, f"segment_{i}", a, b, height, "0.05 0.9 1 1")
    for i, p in enumerate(points[:-1]):
        geometry = visual(link, f"point_{i}", [p[0], p[1], height+0.2, 0, 0, 0],
                          "0.1 1 0.1 1" if i == 0 else "1 0.65 0.05 1")
        sphere = child(geometry, "sphere")
        child(sphere, "radius", 5 if i == 0 else 2.5)

    a, b = points[:2]
    distance = math.hypot(b[0]-a[0], b[1]-a[1])
    ux, uy = (b[0]-a[0])/distance, (b[1]-a[1])/distance
    tip = (a[0]+0.7*(b[0]-a[0]), a[1]+0.7*(b[1]-a[1]))
    arrow_size = min(10.0, distance*0.2)
    for side in (-1, 1):
        tail = (tip[0]-arrow_size*ux-side*arrow_size*0.5*uy,
                tip[1]-arrow_size*uy+side*arrow_size*0.5*ux)
        line(link, f"direction_{side}", tail, tip, height+0.5, "1 0.1 0.6 1", 2)

    output_world = workspace / "simulation/worlds/bend_px4_route_preview.sdf"
    ET.indent(tree, space="  ")
    tree.write(output_world, encoding="utf-8", xml_declaration=True)

    gui_source = workspace / "simulation/gui/bend_px4.config"
    text = re.sub(r"<\?xml[^?]*\?>", "", gui_source.read_text(encoding="utf-8-sig"), count=1)
    root = ET.fromstring("<root>" + text + "</root>")
    scene = next((p for p in root.iter("plugin")
                  if "MinimalScene" in p.get("filename", "")), None)
    if scene is None:
        raise ValueError("The GUI configuration has no MinimalScene plugin.")
    for plugin in root.iter("plugin"):
        if "CameraTracking" in plugin.get("filename", ""):
            for element in list(plugin):
                if element.tag in ("follow_target", "track_target"):
                    plugin.remove(element)
    x, y = [(lo+hi)/2 for lo, hi in bounds[:2]]
    altitude = height + max(200.0, 1.8*max(hi-lo for lo, hi in bounds[:2]))
    for tag, value in (("engine", "ogre"),
                       ("camera_pose", f"{x} {y} {altitude} 0 {math.pi/2} 0")):
        element = scene.find(tag)
        if element is None:
            element = child(scene, tag)
        element.text = value
    ET.indent(root, space="  ")
    output_gui = workspace / "simulation/gui/bend_px4_route_preview.config"
    output_gui.write_text('<?xml version="1.0"?>\n' + "\n".join(
        ET.tostring(element, encoding="unicode") for element in root), encoding="utf-8")

    report = {
        "vertices": len(points)-1,
        "lap_length_m": round(sum(lengths), 3),
        "direction": "clockwise" if area < 0 else "counterclockwise",
        "longest_segment_m": round(max(lengths), 3),
        "raw_xyz_bounds_m": bounds,
        "preview_display_height_m": height,
        "note": "Display height only. Road alignment and flight clearance remain unverified.",
    }
    (workspace / "simulation/routes/bend_lap_preview_checks.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print("Preview world:", output_world)
    print("Preview GUI:", output_gui)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--height", type=float, default=40.0,
                        help="Gazebo Z for display markers only, in metres")
    args = parser.parse_args()
    build(args.workspace.resolve(), args.height)
