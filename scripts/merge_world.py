#!/usr/bin/env python3
"""Merge models from a generated SDF world into a Clover ArUco world."""

import argparse
import xml.etree.ElementTree as ET


def world_node(tree):
    for node in tree.getroot().iter():
        if node.tag.rsplit("}", 1)[-1] == "world":
            return node
    raise ValueError("SDF has no world element")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base")
    parser.add_argument("models")
    parser.add_argument("output")
    args = parser.parse_args()
    base = ET.parse(args.base)
    models = ET.parse(args.models)
    target_world = world_node(base)
    source_world = world_node(models)
    existing = {n.attrib.get("name") for n in target_world if n.tag.endswith("model")}
    for child in list(source_world):
        name = child.attrib.get("name") if child.tag.endswith("model") else None
        if name and name in existing:
            raise ValueError(f"duplicate model name while merging: {name}")
        if child.tag.endswith("model") or child.tag.endswith("include"):
            target_world.append(child)
    base.write(args.output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
