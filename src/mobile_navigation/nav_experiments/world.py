"""Create small self-contained SDF worlds from the same rectangles used by A*."""
from __future__ import annotations

from xml.etree import ElementTree as ET


def _box(world: ET.Element, name: str, rect: list[float], height: float,
         color: str, bottom: float = 0) -> None:
    x0, y0, x1, y1 = rect
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{(x0+x1)/2} {(y0+y1)/2} {bottom+height/2} 0 0 0"
    link = ET.SubElement(model, "link", name="body")
    for kind in ("collision", "visual"):
        body = ET.SubElement(link, kind, name=kind)
        box = ET.SubElement(ET.SubElement(body, "geometry"), "box")
        ET.SubElement(box, "size").text = f"{x1-x0} {y1-y0} {height}"
        if kind == "visual":
            material = ET.SubElement(body, "material")
            ET.SubElement(material, "ambient").text = color
            ET.SubElement(material, "diffuse").text = color


def sdf(bounds: list[float], obstacles: list[list[float]],
        hazard: list[float] | None = None) -> str:
    root = ET.Element("sdf", version="1.9")
    world = ET.SubElement(root, "world", name="navigation")
    physics = ET.SubElement(world, "physics", name="fixed_step", type="ignored")
    ET.SubElement(physics, "max_step_size").text = "0.002"
    ET.SubElement(physics, "real_time_factor").text = "1"
    for filename, name in (
        ("physics", "Physics"), ("user-commands", "UserCommands"),
        ("scene-broadcaster", "SceneBroadcaster"), ("imu", "Imu"), ("sensors", "Sensors"),
    ):
        plugin = ET.SubElement(world, "plugin", filename=f"gz-sim-{filename}-system",
                               name=f"gz::sim::systems::{name}")
        if name == "Sensors":
            ET.SubElement(plugin, "render_engine").text = "ogre2"
    light = ET.SubElement(world, "light", name="sun", type="directional")
    ET.SubElement(light, "pose").text = "0 0 8 0 0 0"
    ET.SubElement(light, "direction").text = "-0.3 -0.4 -1"
    ET.SubElement(light, "diffuse").text = "0.8 0.8 0.8 1"
    x0, y0, x1, y1 = bounds
    _box(world, "floor", [x0-.4, y0-.4, x1+.4, y1+.4], .1, ".65 .68 .69 1", -.1)
    edges = [[x0-.1, y0-.1, x0, y1+.1], [x1, y0-.1, x1+.1, y1+.1],
             [x0, y0-.1, x1, y0], [x0, y1, x1, y1+.1]]
    for index, rect in enumerate(edges + obstacles):
        _box(world, f"wall_{index}", rect, .55, ".29 .38 .45 1")
    if hazard is not None:
        _box(world, "unmapped_obstacle", hazard, .5, ".65 .26 .12 1")
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")
