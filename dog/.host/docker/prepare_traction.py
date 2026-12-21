#!/usr/bin/env python3
"""Build temporary SDF files with a configurable foot-to-deck friction."""

import argparse
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parent
MODEL_NAMES = {"normal": "xgo-lite3", "static": "xgo-lite3-static"}
SHANKS = {f"{leg}_shank_collision" for leg in ("FL", "FR", "RL", "RR")}


def load_coefficient(config_path):
    with open(config_path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or set(data) != {"coefficient"}:
        raise ValueError("traction config must contain only 'coefficient'")
    value = data["coefficient"]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
        raise ValueError("traction coefficient must be a finite nonnegative number")
    return float(value)


def set_friction(collision, coefficient):
    surface = collision.find("surface")
    if surface is None:
        surface = ET.SubElement(collision, "surface")
    friction = surface.find("friction")
    if friction is None:
        friction = ET.SubElement(surface, "friction")
    ode = friction.find("ode")
    if ode is None:
        ode = ET.SubElement(friction, "ode")
    for tag in ("mu", "mu2"):
        item = ode.find(tag)
        if item is None:
            item = ET.SubElement(ode, tag)
        item.text = str(coefficient)


def prepare(mode, output_dir, coefficient, source_root=ROOT):
    model_name = MODEL_NAMES[mode]
    source_model = source_root / "models" / model_name
    model = ET.parse(source_model / "model.sdf")
    shank_collisions = [
        collision for collision in model.findall(".//collision")
        if collision.get("name") in SHANKS
    ]
    if {collision.get("name") for collision in shank_collisions} != SHANKS or len(shank_collisions) != 4:
        raise ValueError("model must contain exactly four shank collisions")
    for collision in shank_collisions:
        set_friction(collision, coefficient)

    world_name = "scene.world" if mode == "normal" else "scene-static.world"
    world = ET.parse(source_root / "scene" / world_name)
    deck_collisions = [
        collision for collision in world.findall(".//model[@name='maze']//collision")
        if collision.get("name") == "deck_collision"
    ]
    if not deck_collisions:
        raise ValueError("world has no maze deck collisions")
    for collision in deck_collisions:
        set_friction(collision, coefficient)

    output_model = output_dir / "models" / model_name
    output_model.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source_model / "model.config", output_model / "model.config")
    model.write(output_model / "model.sdf", encoding="utf-8", xml_declaration=True)
    if mode == "normal":
        (output_model / "meshes").symlink_to(source_model / "meshes", target_is_directory=True)

    output_scene = output_dir / "scene"
    output_scene.mkdir(parents=True, exist_ok=True)
    world.write(output_scene / world_name, encoding="utf-8", xml_declaration=True)
    return output_scene / world_name, output_model / "model.sdf"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=MODEL_NAMES)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--config", type=Path, default=ROOT / "traction.yaml")
    args = parser.parse_args()
    prepare(args.mode, args.output_dir, load_coefficient(args.config))


if __name__ == "__main__":
    main()
