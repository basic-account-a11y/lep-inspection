#!/usr/bin/env python3
"""Place the supplied STL models from a generated ground-truth layout."""
import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

COLORS = {"black": "lep_insulator_black", "brown": "lep_insulator_brown", "red": "lep_insulator_red"}
SLOT = {1: (-0.60, 1.20), 2: (0.60, 1.20), 3: (0.60, 0.90), 4: (-0.60, 0.90)}
TOP_OFFSET = 0.081623

def pose(x, y, z, yaw):
    return f"{x:.6f} {y:.6f} {z:.6f} 0 0 {yaw:.6f}"

def include(world, name, uri, x, y, z, yaw):
    item = ET.SubElement(world, "include")
    ET.SubElement(item, "name").text = name
    ET.SubElement(item, "uri").text = f"model://{uri}"
    ET.SubElement(item, "pose").text = pose(x, y, z, yaw)

def add_wire(world, name, p1, p2):
    dx, dy, dz = (p2[i] - p1[i] for i in range(3))
    length = math.sqrt(dx*dx + dy*dy + dz*dz)
    m = ET.SubElement(world, "model", name=name)
    ET.SubElement(m, "static").text = "true"
    ET.SubElement(m, "pose").text = pose((p1[0]+p2[0])/2, (p1[1]+p2[1])/2, (p1[2]+p2[2])/2, math.atan2(dy, dx))
    link = ET.SubElement(m, "link", name="wire")
    visual = ET.SubElement(link, "visual", name="wire")
    ET.SubElement(visual, "pose").text = f"0 0 0 0 {math.acos(dz/length):.6f} 0"
    geometry = ET.SubElement(visual, "geometry")
    cyl = ET.SubElement(geometry, "cylinder")
    ET.SubElement(cyl, "radius").text = "0.012"
    ET.SubElement(cyl, "length").text = f"{length:.6f}"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.11 0.12 0.13 1"
    ET.SubElement(material, "diffuse").text = "0.11 0.12 0.13 1"

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("layout", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    data = json.loads(args.layout.read_text(encoding="utf-8"))
    heading = data["line_heading_rad"]
    yaw = heading - math.pi/2
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="lep_from_stl")
    positions = {}
    for tower in data["towers"]:
        x, y = tower["x"], tower["y"]
        positions[tower["id"]] = (x, y)
        include(world, tower["id"], "lep_tower", x, y, 0, yaw)
        # Local +Y is the marked face; tab back is 10 mm thick.
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x - s*0.306, y + c*0.306
        include(world, "plate_"+tower["id"], "lep_nameplate", px, py, 0.60, yaw)
        for item in tower["insulators"]:
            slot = int(item["slot"])
            local_x, attach_z = SLOT[slot]
            ix, iy = x + c*local_x, y + s*local_x
            include(world, f"{tower['id']}_insulator_{slot}", COLORS[item["color"]],
                    ix, iy, attach_z + TOP_OFFSET, yaw)
    for a, b in zip(data["towers"], data["towers"][1:]):
        for slot in range(1, 5):
            local_x, top = SLOT[slot]
            p1 = (a["x"] + math.cos(yaw)*local_x, a["y"] + math.sin(yaw)*local_x, top-0.15)
            p2 = (b["x"] + math.cos(yaw)*local_x, b["y"] + math.sin(yaw)*local_x, top-0.15)
            add_wire(world, f"wire_{a['id']}_{b['id']}_{slot}", p1, p2)
    ET.ElementTree(sdf).write(args.output, encoding="utf-8", xml_declaration=True)
    print(f"Создано: {args.output}")

if __name__ == "__main__":
    main()
