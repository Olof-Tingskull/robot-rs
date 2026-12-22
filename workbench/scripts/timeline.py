#!/usr/bin/env python3
"""
Timeline & anomaly inspector for saved `sim-rs` 3D replay JSON files.

Reads any `runs/<run_id>/<slug>.json` (or resolves the newest run for an object slug)
and prints a concise chronological event timeline highlighting irregular events:
  - thumb / finger hitting or scraping the floor (`z <= 1 mm`)
  - object knocked / tilted / tipped before closing finishes
  - extreme linear speed or angular spin spikes
  - deep contact penetration or large force spikes
  - downward pressing onto the top of an object (like `book` / `tape roll`)
  - high in-hand slip, imbalance, or sudden grasp loss
  - object still moving when the simulation ends

Usage:
  python3 scripts/timeline.py matchbox_on_its_edge
  python3 scripts/timeline.py book --run 2026-12-22_01-32-25_all50_it36
  python3 scripts/timeline.py runs/2026-12-22_01-32-25_all50_it36/lipstick_box.json --json
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
from typing import Any


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def q_mul(a: list[float], b: list[float]) -> list[float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


def q_rot(q: list[float], v: list[float]) -> list[float]:
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return [
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    ]


def v_sub(a: list[float], b: list[float]) -> list[float]:
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def v_len(a: list[float]) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def v_dot(a: list[float], b: list[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def box_lowest_z(pos: list[float], q: list[float], half: list[float]) -> float:
    # Lowest corner Z of an oriented box: center.z - sum(|rot_col_z| * half)
    ax = q_rot(q, [1.0, 0.0, 0.0])[2]
    ay = q_rot(q, [0.0, 1.0, 0.0])[2]
    az = q_rot(q, [0.0, 0.0, 1.0])[2]
    return pos[2] - (abs(ax) * half[0] + abs(ay) * half[1] + abs(az) * half[2])


def angle_deg(a: list[float], b: list[float]) -> float:
    d = max(-1.0, min(1.0, v_dot(a, b)))
    return math.degrees(math.acos(d))


def spin_deg_s(q0: list[float], q1: list[float], dt: float) -> float:
    if dt <= 1e-6:
        return 0.0
    # q1 * conj(q0)
    dq = q_mul(q1, [q0[0], -q0[1], -q0[2], -q0[3]])
    w = max(-1.0, min(1.0, abs(dq[0])))
    return math.degrees(2.0 * math.acos(w)) / dt


def slugify(name: str) -> str:
    return "_".join(name.strip().lower().replace("-", " ").split())


def resolve_replay(target: str, run_id: str | None) -> str:
    if os.path.isfile(target):
        return target
    slug = slugify(target)
    if run_id:
        cand = os.path.join(ROOT, "runs", run_id, f"{slug}.json")
        if os.path.isfile(cand):
            return cand
        raise FileNotFoundError(f"not found: {cand}")
    matches = sorted(glob.glob(os.path.join(ROOT, "runs", "*", f"{slug}.json")))
    if not matches:
        raise FileNotFoundError(f"no saved replay found for '{target}' in runs/")
    return matches[-1]


def classify_hand_body(idx: int, body: dict[str, Any], total: int) -> str:
    if idx == 2:
        return "palm"
    if idx == total - 1:
        return "thumb_3"
    color = (body.get("color") or "").lower()
    if color in ("#eab308", "#facc15", "#ca8a04", "#f59e0b"):
        return "thumb"
    if color in ("#f43f5e", "#ef4444"):
        return "tip"
    return f"hand[{idx}]"


def analyze(data: dict[str, Any], path: str) -> dict[str, Any]:
    bodies = data["bodies"]
    frames = data["frames"]
    if len(frames) < 2:
        return {"file": path, "events": [], "summary": {}}

    obj_b = bodies[1]
    obj_half = obj_b.get("size", [0.02, 0.02, 0.02])
    obj_z0 = frames[0]["bodies"][1]["p"][2]
    obj_xy0 = frames[0]["bodies"][1]["p"][:2]
    obj_q0 = frames[0]["bodies"][1]["q"]
    up0 = q_rot(obj_q0, [0.0, 0.0, 1.0])

    # Identify real solid hand links (skip body 0=table, body 1=object, and point hubs).
    hand_links: list[tuple[int, str, list[float]]] = []
    for i, b in enumerate(bodies):
        if i < 2 or b.get("kind") != "box":
            continue
        lbl = classify_hand_body(i, b, len(bodies))
        hand_links.append((i, lbl, b["size"]))

    events: list[dict[str, Any]] = []

    def add(t: float, sev: str, kind: str, msg: str) -> None:
        events.append({"t": round(t, 3), "sev": sev, "kind": kind, "msg": msg})

    # One-shot / debounced flags
    first_touch = False
    hit_tilt_15 = False
    hit_tilt_45 = False
    hit_tilt_80 = False
    hit_neg_lift = False
    hit_shove_10 = False
    floor_cooldown: dict[int, float] = {}
    pen_cooldown = -1.0
    force_cooldown = -1.0
    top_press_cooldown = -1.0
    speed_cooldown = -1.0
    spin_cooldown = -1.0
    drop_reported = False
    lost_grip_cooldown = -1.0
    prev_feel_total = 0.0

    max_speed = 0.0
    max_speed_t = 0.0
    max_spin = 0.0
    max_spin_t = 0.0
    max_pen_mm = 0.0
    max_pen_t = 0.0
    max_fn = 0.0
    max_fn_t = 0.0
    peak_lift_mm = 0.0
    peak_lift_t = 0.0
    max_tilt = 0.0
    max_tilt_t = 0.0
    worst_t = frames[0]["t"]
    worst_score = -1.0

    for k, fr in enumerate(frames):
        t = fr["t"]
        op = fr["bodies"][1]["p"]
        oq = fr["bodies"][1]["q"]
        lift_mm = (op[2] - obj_z0) * 1000.0
        shove_mm = math.hypot(op[0] - obj_xy0[0], op[1] - obj_xy0[1]) * 1000.0
        tilt = angle_deg(up0, q_rot(oq, [0.0, 0.0, 1.0]))

        if lift_mm > peak_lift_mm:
            peak_lift_mm = lift_mm
            peak_lift_t = t
        if tilt > max_tilt:
            max_tilt = tilt
            max_tilt_t = t

        # Kinematics from consecutive frames
        speed = 0.0
        spin = 0.0
        if k > 0:
            prev = frames[k - 1]
            dt = max(1e-6, t - prev["t"])
            if dt >= 0.012:
                speed = v_len(v_sub(op, prev["bodies"][1]["p"])) / dt
                spin = spin_deg_s(prev["bodies"][1]["q"], oq, dt)
            else:
                speed = 0.0
                spin = 0.0
            if speed > max_speed:
                max_speed = speed
                max_speed_t = t
            if spin > max_spin:
                max_spin = spin
                max_spin_t = t

            if speed > 0.35 and t - speed_cooldown >= 0.25:
                add(t, "WARN" if speed < 0.8 else "CRIT", "speed_spike",
                    f"object speed {speed*1000:.0f} mm/s (lift {lift_mm:.1f} mm, tilt {tilt:.1f}°)")
                speed_cooldown = t
                if speed > worst_score:
                    worst_score = speed
                    worst_t = t
            if spin > 220.0 and t - spin_cooldown >= 0.25:
                add(t, "WARN" if spin < 500 else "CRIT", "spin_spike",
                    f"object spin {spin:.0f} deg/s (tilt {tilt:.1f}°)")
                spin_cooldown = t
                if spin * 0.002 > worst_score:
                    worst_score = spin * 0.002
                    worst_t = t

        # Feel telemetry
        feel = fr.get("feel") or {}
        th_n = feel.get("th", 0.0)
        fg_n = feel.get("fg", 0.0)
        total_n = th_n + fg_n
        if not first_touch and (th_n > 0.25 or fg_n > 0.25):
            first_touch = True
            add(t, "INFO", "first_touch", f"th={th_n:.2f}N fg={fg_n:.2f}N (tilt {tilt:.1f}°, shove {shove_mm:.1f}mm)")

        if prev_feel_total > 1.0 and total_n < 0.15 and lift_mm > 15.0 and t - lost_grip_cooldown >= 0.25:
            add(t, "CRIT", "grip_lost", f"force dropped {prev_feel_total:.2f}N -> {total_n:.2f}N at lift {lift_mm:.1f}mm")
            lost_grip_cooldown = t
        prev_feel_total = total_n

        # Early shove / tilt / tipped flat
        if not hit_shove_10 and shove_mm >= 10.0 and peak_lift_mm < 15.0:
            hit_shove_10 = True
            phase_hint = "before touch!" if not first_touch else "during close"
            add(t, "WARN", "shoved", f"shoved {shove_mm:.1f} mm {phase_hint}")
        if not hit_neg_lift and lift_mm <= -3.0:
            hit_neg_lift = True
            add(t, "CRIT", "tipped_lower", f"object center dropped {lift_mm:.1f} mm (fell flatter!)")
        if not hit_tilt_15 and tilt >= 15.0:
            hit_tilt_15 = True
            add(t, "WARN", "tilt_15", f"tilt crossed 15° ({tilt:.1f}°)" + (" BEFORE first_touch!" if not first_touch else ""))
        if not hit_tilt_45 and tilt >= 45.0:
            hit_tilt_45 = True
            add(t, "CRIT", "tilt_45", f"tilt crossed 45° ({tilt:.1f}°)" + (" BEFORE first_touch!" if not first_touch else ""))
        if not hit_tilt_80 and tilt >= 80.0:
            hit_tilt_80 = True
            add(t, "CRIT", "tipped_over", f"tilt crossed 80° ({tilt:.1f}°, lift {lift_mm:.1f}mm)")

        # Drop during carry
        if not drop_reported and peak_lift_mm >= 40.0 and lift_mm < 12.0 and total_n < 0.2 and t < frames[-1]["t"] - 1.5:
            drop_reported = True
            add(t, "CRIT", "dropped", f"fell from {peak_lift_mm:.1f} mm down to {lift_mm:.1f} mm")

        # Hand links colliding with / scraping the floor (`z <= 1 mm`)
        for bi, lbl, half in hand_links:
            if bi >= len(fr["bodies"]):
                continue
            bp = fr["bodies"][bi]["p"]
            bq = fr["bodies"][bi]["q"]
            low_z = box_lowest_z(bp, bq, half)
            if low_z <= 0.0 and t - floor_cooldown.get(bi, -9.0) >= 0.4:
                add(t, "WARN" if low_z > -0.0005 else "CRIT", "floor_hit",
                    f"{lbl} (body {bi}) reached z={low_z*1000:+.1f} mm (floor contact/slam)")
                floor_cooldown[bi] = t

        # Contacts: penetration, huge forces, top-down pressing
        top_down_n = 0.0
        for c in fr.get("contacts") or []:
            pen_mm = c.get("pen", 0.0) * 1000.0
            fn = c.get("fn", 0.0)
            cp = c.get("p", [0.0, 0.0, 0.0])
            cn = c.get("n", [0.0, 0.0, 0.0])
            if pen_mm > max_pen_mm:
                max_pen_mm = pen_mm
                max_pen_t = t
            if fn > max_fn:
                max_fn = fn
                max_fn_t = t
            if pen_mm >= 1.5 and t - pen_cooldown >= 0.3:
                add(t, "WARN" if pen_mm < 3.0 else "CRIT", "deep_pen",
                    f"contact penetration {pen_mm:.2f} mm at ({cp[0]:.3f}, {cp[1]:.3f}, {cp[2]:.3f})")
                pen_cooldown = t
            if fn >= 15.0 and t - force_cooldown >= 0.3:
                add(t, "WARN", "force_spike", f"contact force spike {fn:.1f} N at z={cp[2]*1000:.1f} mm")
                force_cooldown = t
            # Downward push onto the top of the object (not table contact z>0.003)
            if cp[2] > 0.004 and abs(cn[2]) > 0.85 and fn > 0.3 and cp[2] >= op[2] - 0.002:
                top_down_n += fn
        if top_down_n >= 0.8 and lift_mm < 5.0 and t - top_press_cooldown >= 0.5:
            add(t, "CRIT", "top_press",
                f"pressing DOWN on top of object ({top_down_n:.2f} N vertical, lift {lift_mm:.1f} mm)")
            top_press_cooldown = t

    # Final state check (use a >= 25 ms window to avoid exaggerating a short tail frame)
    last = frames[-1]
    prev = frames[-2]
    if last["t"] - prev["t"] < 0.015 and len(frames) >= 3:
        prev = frames[-3]
    dt_end = max(1e-6, last["t"] - prev["t"])
    end_speed = v_len(v_sub(last["bodies"][1]["p"], prev["bodies"][1]["p"])) / dt_end
    end_spin = spin_deg_s(prev["bodies"][1]["q"], last["bodies"][1]["q"], dt_end)
    if end_speed > 0.006 or end_spin > 4.0:
        add(last["t"], "WARN", "still_moving",
            f"STILL MOVING at end: {end_speed*1000:.1f} mm/s, {end_spin:.1f} deg/s")

    end_p = last["bodies"][1]["p"]
    end_tilt = angle_deg(up0, q_rot(last["bodies"][1]["q"], [0.0, 0.0, 1.0]))
    end_lift_mm = (end_p[2] - obj_z0) * 1000.0
    events.sort(key=lambda e: e["t"])

    return {
        "file": path,
        "title": data.get("title", ""),
        "metric": data.get("metric", ""),
        "duration_s": round(last["t"], 3),
        "frames": len(frames),
        "summary": {
            "peak_lift_mm": round(peak_lift_mm, 1),
            "peak_lift_t": round(peak_lift_t, 2),
            "end_lift_mm": round(end_lift_mm, 1),
            "end_tilt_deg": round(end_tilt, 1),
            "max_tilt_deg": round(max_tilt, 1),
            "max_tilt_t": round(max_tilt_t, 2),
            "max_speed_mm_s": round(max_speed * 1000.0, 0),
            "max_speed_t": round(max_speed_t, 2),
            "max_spin_deg_s": round(max_spin, 0),
            "max_spin_t": round(max_spin_t, 2),
            "max_pen_mm": round(max_pen_mm, 2),
            "max_pen_t": round(max_pen_t, 2),
            "max_fn_n": round(max_fn, 1),
            "max_fn_t": round(max_fn_t, 2),
            "end_speed_mm_s": round(end_speed * 1000.0, 1),
            "end_spin_deg_s": round(end_spin, 1),
            "inspect_t": round(worst_t, 2),
        },
        "events": events,
    }


def print_report(rep: dict[str, Any]) -> None:
    s = rep["summary"]
    print(f"=== Timeline: {rep['title']} ===")
    print(f"File:   {rep['file']}")
    if rep.get("metric"):
        print(f"Metric: {rep['metric']}")
    print(
        f"Span:   0.00 → {rep['duration_s']:.2f} s ({rep['frames']} frames) | "
        f"Peak lift {s['peak_lift_mm']:.1f} mm @{s['peak_lift_t']:.2f}s | "
        f"End lift {s['end_lift_mm']:+.1f} mm, end tilt {s['end_tilt_deg']:.1f}°"
    )
    print(
        f"Peaks:  speed {s['max_speed_mm_s']:.0f} mm/s @{s['max_speed_t']:.2f}s | "
        f"spin {s['max_spin_deg_s']:.0f} deg/s @{s['max_spin_t']:.2f}s | "
        f"pen {s['max_pen_mm']:.2f} mm @{s['max_pen_t']:.2f}s | "
        f"Fmax {s['max_fn_n']:.1f} N @{s['max_fn_t']:.2f}s"
    )
    print("-" * 78)
    if not rep["events"]:
        print("  (no irregular events detected)")
    for e in rep["events"]:
        print(f"  {e['t']:6.2f} s  [{e['sev']:<4}]  {e['kind']:<13}  {e['msg']}")
    print("-" * 78)
    print(f"Snapshot tip: ./target/release/sim_tool snapshot \"{rep['title']}\" --t {s['inspect_t']:.2f}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Inspect irregular events in a sim-rs replay JSON")
    ap.add_argument("target", help="Object name/slug or path to a replay .json file")
    ap.add_argument("--run", help="Specific run id inside runs/")
    ap.add_argument("--json", action="store_true", help="Emit JSON output")
    args = ap.parse_args()

    path = resolve_replay(args.target, args.run)
    with open(path) as f:
        data = json.load(f)
    rep = analyze(data, path)
    if args.json:
        print(json.dumps(rep, indent=2))
    else:
        print_report(rep)
    return 0


if __name__ == "__main__":
    sys.exit(main())
