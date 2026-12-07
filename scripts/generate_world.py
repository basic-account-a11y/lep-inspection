#!/usr/bin/env python3
"""Generate a randomized three-pylon Gazebo Classic scene and matching ArUco map."""

import argparse
import json
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path


COLORS = {
    "black": (0.015, 0.015, 0.018, 1.0),
    "brown": (0.34, 0.13, 0.035, 1.0),
    "red": (0.92, 0.012, 0.018, 1.0),
}
STATES = {"black": "исправен", "brown": "износ", "red": "дефект"}
GRAY = (0.48, 0.50, 0.52, 1.0)
BLUE = (0.015, 0.055, 0.98, 1.0)
WIRE = (0.11, 0.12, 0.13, 1.0)


def pose_text(x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    return " ".join(f"{v:.6f}" for v in (x, y, z, roll, pitch, yaw))


def color_text(rgba):
    return " ".join(f"{v:.4f}" for v in rgba)


def add_box(model, name, center, size, rgba, rotation=(0.0, 0.0, 0.0)):
    link = ET.SubElement(model, "link", name=name)
    ET.SubElement(link, "pose").text = pose_text(*center, *rotation)
    visual = ET.SubElement(link, "visual", name="visual")
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(geometry, "box").append(ET.Element("size"))
    geometry.find("box/size").text = " ".join(f"{v:.5f}" for v in size)
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = color_text(rgba)
    ET.SubElement(material, "diffuse").text = color_text(rgba)
    ET.SubElement(material, "specular").text = "0.05 0.05 0.05 1"
    ET.SubElement(visual, "cast_shadows").text = "true"


def add_cylinder(model, name, center, length, radius, rgba, rotation=(0.0, 0.0, 0.0)):
    link = ET.SubElement(model, "link", name=name)
    ET.SubElement(link, "pose").text = pose_text(*center, *rotation)
    visual = ET.SubElement(link, "visual", name="visual")
    geometry = ET.SubElement(visual, "geometry")
    cylinder = ET.SubElement(geometry, "cylinder")
    ET.SubElement(cylinder, "radius").text = f"{radius:.5f}"
    ET.SubElement(cylinder, "length").text = f"{length:.5f}"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = color_text(rgba)
    ET.SubElement(material, "diffuse").text = color_text(rgba)


def add_beam(model, name, p1, p2, width, rgba=GRAY, depth=None):
    dx, dy, dz = (p2[i] - p1[i] for i in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    center = tuple((p1[i] + p2[i]) * 0.5 for i in range(3))
    add_box(model, name, center, (length, width, depth if depth else width), rgba,
            rotation=(0.0, pitch, yaw))


def tower_half_width(z):
    return 0.30 - (0.10 / 1.50) * z


def add_tower(sdf_world, tower):
    model = ET.SubElement(sdf_world, "model", name=tower["id"])
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = pose_text(
        tower["x"], tower["y"], 0.0, 0.0, 0.0, tower["yaw"])

    # Four splayed legs and base plates.
    corners = [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    levels = (0.0, 0.50, 1.00, 1.50)
    for ci, (sx, sy) in enumerate(corners):
        x0, y0 = sx * tower_half_width(0.0), sy * tower_half_width(0.0)
        x1, y1 = sx * tower_half_width(1.50), sy * tower_half_width(1.50)
        add_beam(model, f"leg_{ci}", (x0, y0, 0.015), (x1, y1, 1.50), 0.055, depth=0.055)
        add_box(model, f"foot_{ci}", (x0, y0, 0.022), (0.18, 0.18, 0.044), GRAY)

    # Every face has horizontal ties and alternating diagonals in four bays.
    face_edges = ((0, 1), (2, 3), (0, 2), (1, 3))
    for face, (ia, ib) in enumerate(face_edges):
        sa, ta = corners[ia]
        sb, tb = corners[ib]
        for band in range(1, 6):
            z = band * 0.25
            half = tower_half_width(z)
            add_beam(model, f"tie_{face}_{band}",
                     (sa * half, ta * half, z), (sb * half, tb * half, z),
                     0.026, depth=0.026)
        for bay in range(3):
            za, zb = bay * 0.50, (bay + 1) * 0.50
            wa, wb = tower_half_width(za), tower_half_width(zb)
            pa = (sa * wa, ta * wa, za + 0.02)
            pb = (sb * wb, tb * wb, zb - 0.02)
            pc = (sb * wa, tb * wa, za + 0.02)
            pd = (sa * wb, ta * wb, zb - 0.02)
            add_beam(model, f"brace_{face}_{bay}_a", pa, pb, 0.022, depth=0.022)
            add_beam(model, f"brace_{face}_{bay}_b", pc, pd, 0.022, depth=0.022)

    # Two crossarm tiers. Local X follows the line; local Y is image-right
    # when looking at the marked +X face.
    for tier, z in (("upper", 1.20), ("lower", 0.90)):
        half = tower_half_width(z)
        for side, sign in (("left", -1.0), ("right", 1.0)):
            root = (0.0, sign * half, z)
            end = (0.0, sign * 0.60, z)
            add_beam(model, f"{tier}_arm_{side}", root, end, 0.055, depth=0.055)
            add_beam(model, f"{tier}_brace_{side}",
                     (0.0, sign * (half + 0.02), z - 0.18),
                     (0.0, sign * 0.60, z), 0.038, depth=0.038)
            add_box(model, f"{tier}_joint_plate_{side}",
                    (0.0, sign * (half + 0.035), z - 0.015),
                    (0.11, 0.08, 0.12), GRAY)

    # Front marker: gray backing, blue outward face, and a small gray top-center
    # orientation cue so a square face is not rotationally ambiguous to vision.
    face_x = tower_half_width(0.60)
    add_box(model, "plate_backing", (face_x + 0.012, 0.0, 0.60),
            (0.024, 0.20, 0.20), GRAY)
    add_box(model, "plate_blue_face", (face_x + 0.0245, 0.0, 0.60),
            (0.001, 0.195, 0.195), BLUE)
    add_box(model, "plate_orientation_dot", (face_x + 0.026, 0.0, 0.674),
            (0.002, 0.018, 0.018), (0.85, 0.85, 0.85, 1.0))

    slot_geometry = {
        1: (0.60, 1.125),   # upper right from the marked face
        2: (-0.60, 1.125),  # upper left
        3: (-0.60, 0.825),  # lower left
        4: (0.60, 0.825),   # lower right
    }
    for item in tower["insulators"]:
        y, z = slot_geometry[item["slot"]]
        add_cylinder(model, f"insulator_{item['slot']}", (0.0, y, z),
                     0.15, 0.05, COLORS[item["color"]])
    return slot_geometry


def add_wire(sdf_world, name, start, end):
    dx, dy, dz = (end[i] - start[i] for i in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    yaw = math.atan2(dy, dx)
    pitch = math.acos(max(-1.0, min(1.0, dz / length)))
    model = ET.SubElement(sdf_world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = pose_text(
        *(0.5 * (start[i] + end[i]) for i in range(3)))
    add_cylinder(model, "wire", (0.0, 0.0, 0.0), length, 0.012, WIRE,
                 rotation=(0.0, pitch, yaw))


def make_scene(layout):
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="lep_generated")
    models = ET.SubElement(world, "include")
    ET.SubElement(models, "uri").text = "model://sun"
    slot_geometry = {}
    for tower in layout["towers"]:
        slot_geometry[tower["id"]] = add_tower(world, tower)
    for a, b in zip(layout["towers"], layout["towers"][1:]):
        for slot in range(1, 5):
            def world_point(t, local):
                x, y, z = local
                c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
                return (t["x"] + c * x - s * y,
                        t["y"] + s * x + c * y, z)
            y, top_z = slot_geometry[a["id"]][slot]
            start = world_point(a, (0.0, y, top_z - 0.075))
            y2, top_z2 = slot_geometry[b["id"]][slot]
            end = world_point(b, (0.0, y2, top_z2 - 0.075))
            add_wire(world, f"span_{a['id']}_{b['id']}_slot_{slot}", start, end)
    return ET.ElementTree(sdf)


def create_layout(rng):
    span = rng.uniform(5.0, 10.0)
    first_gap = rng.uniform(1.0, span - 1.0)
    gaps = (first_gap, span - first_gap)
    heading = rng.uniform(-math.pi, math.pi)
    face_sign = rng.choice((0.0, math.pi))
    yaw = (heading + face_sign + math.pi) % (2.0 * math.pi) - math.pi
    cx, cy = rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25)
    dx, dy = math.cos(heading), math.sin(heading)
    positions = [
        (cx - 0.5 * span * dx, cy - 0.5 * span * dy),
        (cx + (-0.5 * span + gaps[0]) * dx, cy + (-0.5 * span + gaps[0]) * dy),
        (cx + 0.5 * span * dx, cy + 0.5 * span * dy),
    ]
    colors = ["black", "brown", "red"] + [rng.choice(tuple(COLORS)) for _ in range(9)]
    rng.shuffle(colors)
    towers = []
    for i, (x, y) in enumerate(positions, 1):
        insulators = []
        for slot in range(1, 5):
            color = colors[(i - 1) * 4 + slot - 1]
            insulators.append({
                "slot": slot,
                "color": color,
                "state": STATES[color],
            })
        towers.append({
            "id": f"P{i}",
            "x": x,
            "y": y,
            "yaw": yaw,
            "face_yaw": yaw,
            "insulators": insulators,
        })
    return {
        "frame": "aruco_map",
        "seed_note": "Сохраните seed для точного повторения сцены.",
        "line_heading_rad": heading,
        "end_to_end_span_m": span,
        "adjacent_gaps_m": list(gaps),
        "map_bounds_m": [-6.0, 6.0, -6.0, 6.0],
        "towers": towers,
        "wire_connections": [["P1", "P2"], ["P2", "P3"]],
    }


def create_aruco_map(path):
    lines = []
    marker_id = 0
    for iy in range(13):
        y = -6.0 + iy
        for ix in range(13):
            x = -6.0 + ix
            # Clover map format: id, side length, xyz, yaw, pitch, roll.
            lines.append(f"{marker_id} 0.20 {x:.2f} {y:.2f} 0 0 0 0")
            marker_id += 1
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def create_aruco_yaml(path):
    rows = ["name: lep_generated", "frame_id: map", "version: 0",
            "default_size: 0.20", "markers:"]
    marker_id = 0
    for iy in range(13):
        y = -6.0 + iy
        for ix in range(13):
            x = -6.0 + ix
            rows.extend([
                f"  - id: {marker_id}",
                "    size: 0.20",
                "    pose:",
                f"      x: {x:.2f}",
                f"      y: {y:.2f}",
                "      z: 0.0",
            ])
            marker_id += 1
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("generated"))
    parser.add_argument("--seed", type=int, default=None)
    args = parser.parse_args()
    rng = random.Random(args.seed)
    args.out.mkdir(parents=True, exist_ok=True)
    layout = create_layout(rng)
    if args.seed is not None:
        layout["seed"] = args.seed
    (args.out / "ground_truth.json").write_text(
        json.dumps(layout, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    create_aruco_map(args.out / "aruco_map.txt")
    create_aruco_yaml(args.out / "aruco_map.yaml")
    make_scene(layout).write(args.out / "line_models.world", encoding="utf-8",
                             xml_declaration=True)
    print(f"Создано: {args.out.resolve()}")
    print("Карта: 169 маркеров, зона 12 x 12 м; опоры: 3; изоляторы: 12; пролёты: 8 проводов.")


if __name__ == "__main__":
    main()
