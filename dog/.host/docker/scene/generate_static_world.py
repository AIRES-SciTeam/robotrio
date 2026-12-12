"""Generate static.world and dynamic.world from the shared platform layout."""

from pathlib import Path
import re
import xml.etree.ElementTree as ET


SCENE_DIR = Path(__file__).parent
FLOOR_THICKNESS = 0.02
RAIL_THICKNESS = 0.02
RAIL_HEIGHT = 0.05  # Height above the top face, in metres.
RAIL_Z = FLOOR_THICKNESS / 2 + RAIL_HEIGHT / 2
MARS = "0.55 0.24 0.13 1"
RAIL_COLOR = "0.37 0.13 0.08 1"
GROUND_COLOR = "0.30 0.20 0.17 1"


def child(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if value is not None:
        element.text = str(value)
    return element


def number(value):
    return f"{value:.6g}"


def vector(*values):
    return " ".join(number(value) for value in values)


def material(visual, color):
    node = child(visual, "material")
    child(node, "ambient", color)
    child(node, "diffuse", color)
    child(node, "specular", "0.04 0.04 0.04 1")
    metal = child(child(node, "pbr"), "metal")
    child(metal, "metalness", "0")
    child(metal, "roughness", "0.9")


def box(link, name, size, pose=None, color=MARS):
    """Use identical box dimensions for the visual and collision geometry."""
    for kind in ("collision", "visual"):
        node = child(link, kind, name=name + "_" + kind)
        if pose is not None:
            child(node, "pose", pose)
        child(child(child(node, "geometry"), "box"), "size", vector(*size))
        if kind == "visual":
            material(node, color)


def x_rail(link, name, x_center, y_center, length):
    box(link, name, (length, RAIL_THICKNESS, RAIL_HEIGHT),
        vector(x_center, y_center, RAIL_Z, 0, 0, 0), RAIL_COLOR)


def y_rail(link, name, x_center, y_center, length):
    box(link, name, (RAIL_THICKNESS, length, RAIL_HEIGHT),
        vector(x_center, y_center, RAIL_Z, 0, 0, 0), RAIL_COLOR)


def platform(model, name, size, pose=None, relative_to=None):
    link = child(model, "link", name=name)
    if pose is not None:
        child(link, "pose", pose, relative_to=relative_to)
    box(link, "deck", (size[0], size[1], FLOOR_THICKNESS))
    return link


def add_ground(world):
    model = child(world, "model", name="ground")
    child(model, "static", "true")
    link = child(model, "link", name="surface")
    for kind in ("collision", "visual"):
        node = child(link, kind, name="ground_" + kind)
        plane = child(child(node, "geometry"), "plane")
        child(plane, "normal", "0 0 1")
        child(plane, "size", "10 10")
        if kind == "visual":
            material(node, GROUND_COLOR)


def add_maze(world):
    model = child(world, "model", name="maze")
    child(model, "static", "true")
    # Original maze pose was z=1. The target's lower face was at z=0.2088.
    child(model, "pose", "0 0 0.7912 0 0 0")

    base = platform(model, "base", (0.5, 0.5), None)
    x_rail(base, "north", 0, 0.26, 0.5)
    x_rail(base, "south", 0, -0.26, 0.5)
    y_rail(base, "west", -0.26, 0, 0.5)
    # Leave the centre of the east edge open for the first ramp.
    y_rail(base, "east_north", 0.26, 0.20, 0.10)
    y_rail(base, "east_south", 0.26, -0.20, 0.10)

    ramp1 = platform(model, "down_base2turn1", (1.5, 0.3),
                     "0.986864 0 -0.130048 0 0.1745 0", "base")
    x_rail(ramp1, "north", 0, 0.16, 1.5)
    x_rail(ramp1, "south", 0, -0.16, 1.5)

    turn1 = platform(model, "turn1", (0.3, 0.3),
                     "1.8772 0 -0.2604 0 0 0", "base")
    x_rail(turn1, "north", 0, 0.16, 0.3)
    y_rail(turn1, "east", 0.16, 0, 0.3)

    ramp2 = platform(model, "down_turn12turn2", (1.5, 0.3),
                     "0 -0.886864 -0.130048 0 -0.1745 1.5708", "turn1")
    x_rail(ramp2, "left", 0, 0.16, 1.5)
    x_rail(ramp2, "right", 0, -0.16, 1.5)

    turn2 = platform(model, "turn2", (0.3, 0.3),
                     "0 -1.7772 -0.2604 0 0 0", "turn1")
    x_rail(turn2, "south", 0, -0.16, 0.3)
    y_rail(turn2, "east", 0.16, 0, 0.3)

    ramp3 = platform(model, "down_turn22targ", (1.5, 0.3),
                     "-0.886864 0 -0.130048 0 -0.1745 0", "turn2")
    x_rail(ramp3, "north", 0, 0.16, 1.5)
    x_rail(ramp3, "south", 0, -0.16, 1.5)

    targ = platform(model, "targ", (0.7, 0.7),
                    "-1.9772 0.2 -0.2604 0 0 0", "turn2")
    x_rail(targ, "north", 0, 0.36, 0.7)
    x_rail(targ, "south", 0, -0.36, 0.7)
    y_rail(targ, "west", -0.36, 0, 0.7)
    # The lower 0.3 m of the east edge connects to the last ramp.
    y_rail(targ, "east_north", 0.36, 0.15, 0.4)


def generate(dynamic=False):
    root = ET.Element("sdf", version="1.12")
    world = child(root, "world", name="scene")
    child(world, "gravity", "0 0 -9.81")
    child(child(world, "scene"), "grid", "false")
    for filename, name in (
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
    ):
        child(world, "plugin", filename=filename, name=name)

    sun = child(world, "light", name="sun", type="directional")
    child(sun, "pose", "0 0 10 0 0 0")
    child(sun, "diffuse", "0.8 0.8 0.8 1")
    child(sun, "specular", "0.2 0.2 0.2 1")
    child(sun, "direction", "-0.5 0.1 -0.9")

    add_ground(world)
    add_maze(world)

    robot = child(world, "include")
    child(robot, "uri", "model://xgo-lite3" if dynamic else "model://xgo-lite3-static")
    # Base top is z=0.8012; the lowest foot mesh is z=-0.07678 in robot frame.
    # The extra 1 mm keeps the feet just clear of the platform at spawn.
    child(robot, "pose", "0 0 0.879 0 0 0")
    if not dynamic:
        child(robot, "static", "true")

    ET.indent(root, space="  ")
    xml = ET.tostring(root, encoding="unicode")
    # Keep repeated geometry blocks compact while leaving the world layout readable.
    for tag in ("collision", "visual"):
        pattern = rf"(?ms)^([ ]*)<{tag}\b.*?</{tag}>"
        xml = re.sub(pattern,
                     lambda match: match.group(1) + re.sub(
                         r"\s*\n\s*", "", match.group(0).lstrip()), xml)
    xml = re.sub(
        r'(?m)^([ ]*)(<visual\b[^>]*>)(.*?)(<geometry>.*?</geometry>)(<material>.*?</material>)(</visual>)$',
        lambda match: (
            match.group(1) + match.group(2) + match.group(3) + "\n"
            + match.group(1) + "  " + match.group(4) + "\n"
            + match.group(1) + "  " + match.group(5) + "\n"
            + match.group(1) + match.group(6)
        ), xml)
    output = SCENE_DIR / ("dynamic.world" if dynamic else "static.world")
    output.write_text(
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<!-- Generated by generate_static_world.py; edit that file. -->\n'
        + xml + "\n", encoding="utf-8")


if __name__ == "__main__":
    generate(dynamic=False)
    generate(dynamic=True)
