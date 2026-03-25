#!/usr/bin/env python3
"""
Generate a complex 50m x 100m factory occupancy grid for SLAM/Nav2.

Layout: main spine corridor, cross corridors, machine stations, storage,
loading dock, office, QC area. Highly detailed for realistic mapping.

Convention: 255=free, 0=occupied, 127=unknown
Resolution: 0.05 m/px -> 1000 x 2000 px
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw


def add_rect(g: np.ndarray, x0: int, y0: int, x1: int, y1: int, val: int) -> None:
    h, w = g.shape
    x0, x1 = max(0, x0), min(w, x1)
    y0, y1 = max(0, y0), min(h, y1)
    if x0 < x1 and y0 < y1:
        g[y0:y1, x0:x1] = val


def add_polygon(g: np.ndarray, xy: list[tuple[int, int]], val: int) -> None:
    h, w = g.shape
    mask = Image.new("L", (w, h), 0)
    ImageDraw.Draw(mask).polygon(xy, fill=255)
    g[np.array(mask) > 0] = val


def _rot_rect(cx: int, cy: int, w: int, h: int, deg: float) -> list[tuple[int, int]]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    verts = []
    for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
        x = cx + (sx * w / 2) * c - (sy * h / 2) * s
        y = cy + (sx * w / 2) * s + (sy * h / 2) * c
        verts.append((int(round(x)), int(round(y))))
    return verts


def build_factory_50x100(width_px: int = 1000, height_px: int = 2000) -> np.ndarray:
    """
    Complex 50x100m factory: spine corridor, cross corridors, machine stations,
    storage aisles, loading dock, offices, QC, break room.
    """
    UNK, FREE, OCC = 127, 255, 0
    g = np.full((height_px, width_px), UNK, dtype=np.uint8)
    rng = np.random.default_rng(42)

    # Scale: 0.05 m/px -> 1m = 20 px
    def m(x: float) -> int:
        return int(x * 20)

    wt = 6  # wall ~0.3m
    corr_w = 24  # corridor ~1.2m
    pad = m(2)

    # Bounds (interior after walls): ~46m x 96m
    xmin, xmax = pad + wt, width_px - pad - wt
    ymin, ymax = pad + wt, height_px - pad - wt

    # ---- Outer walls ----
    add_rect(g, 0, 0, width_px, wt, OCC)
    add_rect(g, 0, height_px - wt, width_px, height_px, OCC)
    add_rect(g, 0, 0, wt, height_px, OCC)
    add_rect(g, width_px - wt, 0, width_px, height_px, OCC)

    # ---- Main spine corridor (full length, center y) ----
    cy = height_px // 2
    add_rect(g, xmin, cy - corr_w // 2, xmax, cy + corr_w // 2, FREE)

    # ---- Cross corridors (every ~20m = 400px) ----
    cross_y0 = m(5)
    cross_y1 = height_px - m(5)
    for cx in range(m(25), width_px - m(25), m(20)):
        add_rect(g, cx - corr_w // 2, cross_y0, cx + corr_w // 2, cross_y1, FREE)

    # ---- Vertical room dividers (with doors) ----
    # Zone A: storage (x 20-120m from left) -> px 400-2400
    # Zone B: production stations
    # Zone C: assembly
    # Zone D: loading dock

    def wall_v(x: int, y0: int, y1: int, door_cy: int | None = None, door_h: int = 40):
        add_rect(g, x, y0, x + wt, y1, OCC)
        if door_cy is not None:
            add_rect(g, x, door_cy - door_h // 2, x + wt, door_cy + door_h // 2, FREE)

    def wall_h(y: int, x0: int, x1: int, door_cx: int | None = None, door_w: int = 50):
        add_rect(g, x0, y, x1, y + wt, OCC)
        if door_cx is not None:
            add_rect(g, door_cx - door_w // 2, y, door_cx + door_w // 2, y + wt, FREE)

    # Storage zone walls + interior FREE
    sx0, sx1 = m(6), m(22)
    add_rect(g, sx0 + wt, m(8), sx1, height_px - m(8), FREE)
    wall_v(sx0, m(8), height_px - m(8), door_cy=cy, door_h=50)
    wall_v(sx1, m(8), height_px - m(8), door_cy=cy, door_h=50)
    # Rack rows in storage (back-to-back shelves)
    for rx in range(sx0 + m(2), sx1 - m(1), m(1.5)):
        for row in range(12):
            yb = m(12) + row * m(7)
            add_rect(g, rx, yb, rx + 8, yb + m(2), OCC)
            add_rect(g, rx + m(0.5), yb, rx + m(0.5) + 8, yb + m(2), OCC)

    # Production zone: machine stations (L-shaped, U-shaped work cells)
    for zone_x in [m(52), m(62), m(72), m(82)]:
        for zone_y in [m(8), m(18)]:
            # Station outline with door
            sw, sh = m(4), m(5)
            add_rect(g, zone_x, zone_y, zone_x + sw, zone_y + sh, FREE)
            add_rect(g, zone_x, zone_y, zone_x + wt, zone_y + sh, OCC)
            add_rect(g, zone_x, zone_y, zone_x + sw, zone_y + wt, OCC)
            add_rect(g, zone_x + sw - wt, zone_y, zone_x + sw, zone_y + sh, OCC)
            add_rect(g, zone_x, zone_y + sh - wt, zone_x + sw, zone_y + sh, OCC)
            add_rect(g, zone_x + sw // 2 - 15, zone_y, zone_x + sw // 2 + 15, zone_y + wt, FREE)
            # Machine inside
            add_rect(g, zone_x + m(1), zone_y + m(1.5), zone_x + m(2.5), zone_y + m(3.5), OCC)

    # Assembly line (conveyor outline)
    ax0, ax1 = m(55), m(85)
    ay = m(14)
    for i in range(6):
        bx = ax0 + i * m(5)
        add_rect(g, bx, ay - 5, bx + m(3), ay + 5, OCC)
        if i < 5:
            add_rect(g, bx + m(3), ay - 2, bx + m(5), ay + 2, OCC)

    # Office block (small rooms)
    ox0, oy0 = m(88), m(6)
    for i in range(3):
        rx = ox0 + i * m(3.5)
        add_rect(g, rx, oy0, rx + m(3), oy0 + m(4), FREE)
        add_rect(g, rx, oy0, rx + m(3), oy0 + wt, OCC)
        add_rect(g, rx, oy0, rx + wt, oy0 + m(4), OCC)
        add_rect(g, rx + m(3) - wt, oy0, rx + m(3), oy0 + m(4), OCC)
        add_rect(g, rx, oy0 + m(4) - wt, rx + m(3), oy0 + m(4), OCC)
        add_rect(g, rx + m(1.2), oy0, rx + m(1.8), oy0 + wt, FREE)

    # QC area
    qx0, qy0 = m(90), m(14)
    add_rect(g, qx0, qy0, qx0 + m(6), qy0 + m(5), FREE)
    add_rect(g, qx0, qy0, qx0 + m(6), qy0 + wt, OCC)
    add_rect(g, qx0, qy0, qx0 + wt, qy0 + m(5), OCC)
    add_rect(g, qx0 + m(6) - wt, qy0, qx0 + m(6), qy0 + m(5), OCC)
    add_rect(g, qx0, qy0 + m(5) - wt, qx0 + m(6), qy0 + m(5), OCC)
    add_rect(g, qx0 + m(2.5), qy0, qx0 + m(3.5), qy0 + wt, FREE)
    add_rect(g, qx0 + m(1.5), qy0 + m(1.5), qx0 + m(2.5), qy0 + m(2.5), OCC)
    add_rect(g, qx0 + m(3.5), qy0 + m(2), qx0 + m(4.5), qy0 + m(3), OCC)

    # Loading dock (bottom)
    ldy0 = height_px - m(8)
    add_rect(g, m(10), ldy0, width_px - m(10), height_px - wt, FREE)
    for k in range(8):
        dx = m(12) + k * m(10)
        add_rect(g, dx, ldy0 + m(1), dx + m(2), height_px - wt - 5, OCC)
    add_rect(g, m(10), ldy0, width_px - m(10), ldy0 + wt, OCC)

    # Break room
    brx, bry = m(25), m(22)
    add_rect(g, brx, bry, brx + m(6), bry + m(4), FREE)
    add_rect(g, brx, bry, brx + m(6), bry + wt, OCC)
    add_rect(g, brx, bry, brx + wt, bry + m(4), OCC)
    add_rect(g, brx + m(6) - wt, bry, brx + m(6), bry + m(4), OCC)
    add_rect(g, brx, bry + m(4) - wt, brx + m(6), bry + m(4), OCC)
    add_rect(g, brx + m(2.5), bry, brx + m(3.5), bry + wt, FREE)
    add_rect(g, brx + m(1), bry + m(1), brx + m(2), bry + m(2), OCC)
    add_rect(g, brx + m(4), bry + m(1.5), brx + m(5), bry + m(2.5), OCC)

    # Pillars (structural)
    pillar_pos = [
        (m(20), m(12)), (m(20), m(20)), (m(35), m(10)), (m(35), m(22)),
        (m(50), m(8)), (m(50), m(24)), (m(70), m(12)), (m(70), m(20)),
        (m(85), m(10)), (m(85), m(22)),
    ]
    pr = 8
    for px, py in pillar_pos:
        add_rect(g, px - pr, py - pr, px + pr, py + pr, OCC)

    # Scattered machines (various sizes, some rotated)
    machines = [
        (m(30), m(14), m(1.5), m(2)),
        (m(42), m(18), m(2), m(1.2)),
        (m(58), m(20), m(2.2), m(1.6)),
        (m(65), m(8), m(1.8), m(1.4)),
        (m(75), m(16), m(2.5), m(1.5)),
    ]
    for mx, my, mw, mh in machines:
        add_rect(g, mx - mw // 2, my - mh // 2, mx + mw // 2, my + mh // 2, OCC)

    for mx, my, mw, mh in [(m(38), m(16), m(1.2), m(1.8)), (m(78), m(10), m(1.5), m(1.2))]:
        add_polygon(g, _rot_rect(mx, my, mw, mh, 45), OCC)

    # Pallets / crates
    for px, py in [(m(15), m(16)), (m(45), m(6)), (m(60), m(22)), (m(92), m(18)), (m(80), m(12))]:
        add_rect(g, px - 10, py - 10, px + 10, py + 10, OCC)

    # Wall edge noise (LIDAR-like)
    occ = g == 0
    has_occ = np.roll(occ, 1, axis=0) | np.roll(occ, -1, axis=0) | np.roll(occ, 1, axis=1) | np.roll(occ, -1, axis=1)
    boundary = (g != 0) & has_occ
    r = rng.random(g.shape)
    g[(boundary) & (r < 0.06)] = OCC

    # Fuzzy corners
    for (fx, fy, fw, fh) in [(pad, pad, m(3), m(3)), (width_px - m(3), pad, m(3), m(3))]:
        roi = g[fy : fy + fh, fx : fx + fw].astype(np.float32)
        blend = 0.3 + 0.5 * (1 - np.mgrid[0:fh, 0:fw].sum(0) / max(fh, fw)) + 0.1 * rng.random((fh, fw))
        blend = np.clip(blend, 0, 1)
        mask = roi == FREE
        roi[mask] = (blend[mask] * UNK + (1 - blend[mask]) * FREE).astype(np.uint8)
        g[fy : fy + fh, fx : fx + fw] = np.clip(roi, 0, 255).astype(np.uint8)

    return g


def main() -> None:
    p = argparse.ArgumentParser(description="Generate 50x100m complex factory occupancy grid")
    p.add_argument("--width", type=int, default=1000, help="Width px (50m @ 0.05)")
    p.add_argument("--height", type=int, default=2000, help="Height px (100m @ 0.05)")
    p.add_argument("--out", type=Path, default=None)
    p.add_argument("--resolution", type=float, default=0.05)
    args = p.parse_args()

    out = args.out or Path(__file__).resolve().parent.parent / "maps" / "factory_50x100.png"
    out.parent.mkdir(parents=True, exist_ok=True)

    g = build_factory_50x100(args.width, args.height)
    Image.fromarray(g, mode="L").save(out, format="PNG", optimize=True)

    yaml_path = out.with_suffix(".yaml")
    yaml_path.write_text(
        f"image: {out.name}\n"
        "mode: trinary\n"
        f"resolution: {args.resolution}\n"
        f"origin: [{-args.width * args.resolution / 2:.4f}, {-args.height * args.resolution / 2:.4f}, 0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.25\n",
        encoding="utf-8",
    )

    print(f"Wrote {out} ({args.width}x{args.height}, ~{args.width*args.resolution:.1f}m x {args.height*args.resolution:.1f}m)")
    print(f"Wrote {yaml_path}")


if __name__ == "__main__":
    main()
