#!/usr/bin/env python3
"""Generate both maze worlds from section dimensions in centimetres."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
TEMPLATE = ROOT / "scene.template.world"

# Deck dimensions: X and Y in the world frame, in centimetres.
BASE = (50, 60)
DOWN1 = (105, 32)
TURN1 = (37, 35)
DOWN2 = (24, 120)
TURN2 = (26, 30)
DOWN3 = (102, 26)
TARGET = (120, 120)
ANGLE = math.radians(10)
DECK_THICKNESS = 0.02
RAIL_THICKNESS = 0.02
RAIL_HEIGHT = 0.05
RAIL_Z = (DECK_THICKNESS + RAIL_HEIGHT) / 2
TARGET_Y_OFFSET = 0.20
MARKER_SIZE_CM = 3.5
MARKER_X_CM = 24
MARKER_Y_CM = 80
MARKER_THICKNESS = 0.001
RED_SQUARE_SIZE_CM = 20
RED_SQUARE_X_CM = 80
RED_SQUARE_Y_CM = 40
RED_SQUARE_LINE_CM = 1


def metres(cm):
    return cm / 100


def number(value):
    return f"{value:.6f}".rstrip("0").rstrip(".") if value else "0"


def vector(*values):
    return " ".join(number(value) for value in values)


def box(parent, size):
    ET.SubElement(ET.SubElement(ET.SubElement(parent, "geometry"), "box"),
                  "size").text = vector(*size)


def material(visual, colour):
    element = ET.SubElement(visual, "material")
    ET.SubElement(element, "ambient").text = colour
    ET.SubElement(element, "diffuse").text = colour
    ET.SubElement(element, "specular").text = "0.04 0.04 0.04 1"
    metal = ET.SubElement(ET.SubElement(element, "pbr"), "metal")
    ET.SubElement(metal, "metalness").text = "0"
    ET.SubElement(metal, "roughness").text = "0.9"


def add_box(link, name, size, colour, pose=None):
    collision = ET.SubElement(link, "collision", name=f"{name}_collision")
    visual = ET.SubElement(link, "visual", name=f"{name}_visual")
    for element in (collision, visual):
        if pose is not None:
            ET.SubElement(element, "pose").text = vector(*pose)
        box(element, size)
    material(visual, colour)


def add_visual_box(link, name, size, colour, pose):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = vector(*pose)
    box(visual, size)
    material(visual, colour)


def add_outline_square(link, name, centre_x, centre_y, side, line):
    """Draw a visual-only square outline with the requested outer dimensions."""
    assert 0 < line < side / 2
    z = DECK_THICKNESS / 2 + MARKER_THICKNESS / 2
    for edge, dx, dy, width, height in (
        ("bottom", 0, -side / 2 + line / 2, side, line),
        ("top", 0, side / 2 - line / 2, side, line),
        ("left", -side / 2 + line / 2, 0, line, side - 2 * line),
        ("right", side / 2 - line / 2, 0, line, side - 2 * line),
    ):
        add_visual_box(link, f"{name}_{edge}",
                       (width, height, MARKER_THICKNESS), "1 0 0 1",
                       (centre_x + dx, centre_y + dy, z, 0, 0, 0))


def link(model, name, size_cm, pose=None, relative_to=None, rotated=False):
    element = ET.SubElement(model, "link", name=name)
    if pose is not None:
        ET.SubElement(element, "pose", relative_to=relative_to).text = vector(*pose)
    x, y = map(metres, size_cm)
    # The second slope runs along world Y, so its local X and Y are exchanged.
    if rotated:
        x, y = y, x
    add_box(element, "deck", (x, y, DECK_THICKNESS), "0.55 0.24 0.13 1")
    return element, x, y


def rail_x(section, name, y, length):
    add_box(section, name, (length, RAIL_THICKNESS, RAIL_HEIGHT),
            "0.37 0.13 0.08 1", (0, y, RAIL_Z, 0, 0, 0))


def rail_y(section, name, x, length, y=0):
    add_box(section, name, (RAIL_THICKNESS, length, RAIL_HEIGHT),
            "0.37 0.13 0.08 1", (x, y, RAIL_Z, 0, 0, 0))


def horizontal_rails(section, x, y, north=True, south=True):
    offset = y / 2 + RAIL_THICKNESS / 2
    if north:
        rail_x(section, "north", offset, x)
    if south:
        rail_x(section, "south", -offset, x)


def east_opening(section, x, y, opening_width, opening_centre):
    """Place both east rails around a gap aligned with the arriving slope."""
    lower = opening_centre - opening_width / 2
    upper = opening_centre + opening_width / 2
    assert -y / 2 < lower < upper < y / 2
    east = x / 2 + RAIL_THICKNESS / 2
    south_length = lower + y / 2
    north_length = y / 2 - upper
    rail_y(section, "east_south", east, south_length, (-y / 2 + lower) / 2)
    rail_y(section, "east_north", east, north_length, (upper + y / 2) / 2)


def render_maze(model):
    """Keep generated SDF compact enough for useful diffs."""
    lines = [f'    <model name="{model.get("name")}">',
             f'      <static>{model.findtext("static")}</static>',
             f'      <pose>{model.findtext("pose")}</pose>']
    for section in model.findall("link"):
        lines.append(f'      <link name="{section.get("name")}">')
        section_pose = section.find("pose")
        if section_pose is not None:
            lines.append(f'        <pose relative_to="{section_pose.get("relative_to")}">'
                         f'{section_pose.text}</pose>')
        for collision in section.findall("collision"):
            name = collision.get("name").removesuffix("_collision")
            size = collision.findtext("geometry/box/size")
            pose = collision.findtext("pose")
            pose_xml = f'<pose>{pose}</pose>' if pose else ''
            lines.append(f'        <collision name="{name}_collision">{pose_xml}'
                         f'<geometry><box><size>{size}</size></box></geometry></collision>')
            lines.extend(render_visual(section.find(f'visual[@name="{name}_visual"]')))
        for visual in section.findall("visual"):
            if not visual.get("name").endswith("_visual"):
                lines.extend(render_visual(visual))
        lines.append('      </link>')
    lines.append('    </model>')
    return "\n".join(lines)


def render_visual(visual):
    name = visual.get("name")
    pose = visual.findtext("pose")
    pose_xml = f'<pose>{pose}</pose>' if pose else ''
    size = visual.findtext("geometry/box/size")
    lines = [f'        <visual name="{name}">{pose_xml}',
             f'          <geometry><box><size>{size}</size></box></geometry>']
    mat = visual.find("material")
    metal = mat.find("pbr/metal")
    lines.append('          <material>'
                 f'<ambient>{mat.findtext("ambient")}</ambient>'
                 f'<diffuse>{mat.findtext("diffuse")}</diffuse>'
                 f'<specular>{mat.findtext("specular")}</specular>'
                 '<pbr><metal>'
                 f'<metalness>{metal.findtext("metalness")}</metalness>'
                 f'<roughness>{metal.findtext("roughness")}</roughness>'
                 '</metal></pbr></material>')
    lines.append('        </visual>')
    return lines


def maze():
    model = ET.Element("model", name="maze")
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = "0 0 0.7912 0 0 0"
    c, s = math.cos(ANGLE), math.sin(ANGLE)

    base, bx, by = link(model, "base", BASE)
    horizontal_rails(base, bx, by)
    rail_y(base, "west", -bx / 2 - RAIL_THICKNESS / 2, by)
    east_opening(base, bx, by, metres(DOWN1[1]), 0)

    d1_length, d1_width = map(metres, DOWN1)
    down1, x, y = link(model, "down_base2turn1", DOWN1,
                        (bx / 2 + d1_length * c / 2, 0, -d1_length * s / 2,
                         0, ANGLE, 0), "base")
    horizontal_rails(down1, x, y)

    t1x, t1y = map(metres, TURN1)
    turn1, x, y = link(model, "turn1", TURN1,
                        (bx / 2 + d1_length * c + t1x / 2, 0, -d1_length * s,
                         0, 0, 0), "base")
    horizontal_rails(turn1, x, y, south=False)
    rail_y(turn1, "east", x / 2 + RAIL_THICKNESS / 2, y)

    d2_width, d2_length = map(metres, DOWN2)
    down2, x, y = link(model, "down_turn12turn2", DOWN2,
                        (0, -t1y / 2 - d2_length * c / 2, -d2_length * s / 2,
                         0, -ANGLE, math.pi / 2), "turn1", rotated=True)
    horizontal_rails(down2, x, y)

    t2x, t2y = map(metres, TURN2)
    turn2, x, y = link(model, "turn2", TURN2,
                        (0, -t1y / 2 - d2_length * c - t2y / 2,
                         -d2_length * s, 0, 0, 0), "turn1")
    horizontal_rails(turn2, x, y, north=False)
    rail_y(turn2, "east", x / 2 + RAIL_THICKNESS / 2, y)

    d3_length, d3_width = map(metres, DOWN3)
    down3, x, y = link(model, "down_turn22targ", DOWN3,
                        (-t2x / 2 - d3_length * c / 2, 0, -d3_length * s / 2,
                         0, -ANGLE, 0), "turn2")
    horizontal_rails(down3, x, y)

    tx, ty = map(metres, TARGET)
    target, x, y = link(model, "targ", TARGET,
                        (-t2x / 2 - d3_length * c - tx / 2,
                         TARGET_Y_OFFSET, -d3_length * s, 0, 0, 0), "turn2")
    horizontal_rails(target, x, y)
    rail_y(target, "west", -x / 2 - RAIL_THICKNESS / 2, y)
    east_opening(target, x, y, d3_width, -TARGET_Y_OFFSET)

    # In the target's top view, +Y points from the target toward the dog.
    # The origin for these measurements is the target's lower-left corner.
    marker_x = -x / 2 + metres(MARKER_X_CM)
    marker_y = -y / 2 + metres(MARKER_Y_CM)
    marker_size = metres(MARKER_SIZE_CM)
    assert abs(marker_x) + marker_size / 2 < x / 2
    assert abs(marker_y) + marker_size / 2 < y / 2
    add_visual_box(target, "white_square",
                   (marker_size, marker_size, MARKER_THICKNESS), "1 1 1 1",
                   (marker_x, marker_y, DECK_THICKNESS / 2 + MARKER_THICKNESS / 2,
                    0, 0, 0))

    red_size = metres(RED_SQUARE_SIZE_CM)
    red_x = -x / 2 + metres(RED_SQUARE_X_CM)
    red_y = -y / 2 + metres(RED_SQUARE_Y_CM)
    assert abs(red_x) + red_size / 2 <= x / 2
    assert abs(red_y) + red_size / 2 <= y / 2
    add_outline_square(target, "red_square", red_x, red_y, red_size,
                       metres(RED_SQUARE_LINE_CM))

    return render_maze(model)


def generate():
    template = TEMPLATE.read_text()
    geometry = maze()
    for filename, model, z in (
        ("scene.world", "xgo-lite3", 0.879),
        ("scene-static.world", "xgo-lite3-static", 0.9),
    ):
        robot = ("    <include>\n"
                 f"      <uri>model://{model}</uri>\n"
                 f"      <pose>0 0 {number(z)} 0 0 0</pose>\n"
                 "    </include>")
        (ROOT / filename).write_text(template.replace("{{MAZE}}", geometry)
                                     .replace("{{ROBOT}}", robot))


if __name__ == "__main__":
    generate()
