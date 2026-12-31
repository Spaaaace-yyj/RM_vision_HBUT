#!/usr/bin/env python3
"""Render scenario `sim.yaml` files from the stock simulator config.

Reads the unmodified template from ~/RM_auto_aim_sim (never edits it), rewrites
only the keys listed in the scenario, keeps every comment and every other key
so the simulator's strict config loader accepts it, and points `scene_path` at
the absolute lab.xml.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scenarios import BASE_OVERRIDES, BY_NAME, SCENARIOS  # noqa: E402

SIM_REPO = os.environ.get("RM_AUTO_AIM_SIM", os.path.expanduser("~/RM_auto_aim_sim"))
TEMPLATE = os.path.join(SIM_REPO, "src/rm_auto_aim_sim/config/sim.yaml")
SCENE = os.path.join(SIM_REPO, "src/rm_auto_aim_sim/scenes/lab.xml")
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_DIR = os.path.join(HERE, "configs")

_LINE = re.compile(r"^(\s*)([A-Za-z_][A-Za-z0-9_]*):(\s*)([^#\n]*?)(\s*#.*)?$")


def fmt(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return repr(value)
    if isinstance(value, str):
        return f'"{value}"'
    raise TypeError(type(value))


def target_to_overrides(t: dict) -> dict:
    return {
        "new_armor_enabled": True,
        "new_armor_number": int(t["number"]),
        "new_armor_color": str(t["color"]),
        "new_armor_x": float(t["x"]),
        "new_armor_y": float(t["y"]),
        "new_armor_z": float(t["z"]),
        "new_armor_r1": float(t["r1"]),
        "new_armor_r2": float(t["r2"]),
        "new_armor_h1": float(t["h1"]),
        "new_armor_h2": float(t["h2"]),
        "new_armor_tilt_deg": float(t["tilt"]),
        "new_armor_angular_speed": float(t["speed"]),
        "new_armor_initial_angle": float(t["angle"]),
        "new_armor_light_whiteness": float(t["whiteness"]),
    }


def render(template_text: str, overrides: dict) -> str:
    wanted = dict(overrides)
    wanted["scene_path"] = SCENE
    seen = set()
    out = []
    for line in template_text.splitlines():
        m = _LINE.match(line)
        if m and m.group(2) in wanted:
            indent, key, gap, _old, comment = m.groups()
            out.append(f"{indent}{key}:{gap}{fmt(wanted[key])}{comment or ''}")
            seen.add(key)
        else:
            out.append(line)
    missing = set(wanted) - seen
    if missing:
        raise KeyError(f"keys not found in template: {sorted(missing)}")
    return "\n".join(out) + "\n"


def build(name: str, out_dir: str = CONFIG_DIR) -> dict:
    s = BY_NAME[name]
    os.makedirs(out_dir, exist_ok=True)
    with open(TEMPLATE) as f:
        template = f.read()
    ov = dict(BASE_OVERRIDES)
    ov.update(target_to_overrides(s["target"]))
    ov.update(s.get("camera", {}))
    text = render(template, ov)
    path = os.path.join(out_dir, f"{name}.yaml")
    with open(path, "w") as f:
        f.write(text)
    meta = dict(name=name, config=path, target=s["target"], capture=s["capture"],
                tags=s["tags"], notes=s["notes"], dist_m=s["dist_m"],
                camera=s.get("camera", {}), overrides={k: ov[k] for k in ov})
    with open(os.path.join(out_dir, f"{name}.json"), "w") as f:
        json.dump(meta, f, indent=1)
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--name", action="append", default=[])
    ap.add_argument("--out-dir", default=CONFIG_DIR)
    args = ap.parse_args()
    names = [s["name"] for s in SCENARIOS] if args.all else args.name
    if not names:
        ap.error("give --all or --name")
    for n in names:
        meta = build(n, args.out_dir)
        print(f"[sim_config] {n} -> {meta['config']}")


if __name__ == "__main__":
    main()
