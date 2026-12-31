#!/usr/bin/env python3
"""Scenario table for the RM 2027 new-armor simulation evaluation.

Every scenario is one simulator run: copy of the stock `sim.yaml` with the
`new_armor_*` block configured, old ARMOR / OUTPOST / POWER RUNE disabled and
`camera_shader: true` kept (same HDR / bloom look as the real sim camera).

Coordinate reminder (sim world): x forward (camera at x=-4.82 faces +x),
y left, z up.  `x` here is `new_armor_x`, the rotor centre; the camera is at
x=-4.82, so centre distance ~= x + 4.82 m.
"""
from __future__ import annotations

import copy

# capture defaults (can be overridden per scenario)
CAPTURE_DEFAULTS = dict(frames=40, seconds=0.0, format="raw", camera_fps=15.0)

# base overrides applied to every scenario
BASE_OVERRIDES = {
    "armor_enabled": False,
    "outpost_enabled": False,
    "rune_enabled": False,
    "new_armor_enabled": True,
    "camera_shader": True,          # keep HDR/bloom look identical to production camera
    "camera_fps": 15.0,
    "viewer_max_fps": 5.0,          # viewer is off-screen in Xvfb; only wastes CPU
    "initial_mode": "auto",
    "initial_view": "orbit",
    "camera_projectile_opacity": 1.0,
}

DEFAULT_TARGET = dict(
    number=3, color="blue", x=-2.0, y=0.0, z=0.0,
    r1=0.2, r2=0.2, h1=0.8, h2=0.8,
    tilt=15.0, speed=1.65, angle=0.0, whiteness=0.06,
)


def target(**kw):
    t = copy.deepcopy(DEFAULT_TARGET)
    t.update(kw)
    return t


def scen(name, target_kw=None, capture=None, tags=None, notes="", camera=None):
    t = target(**(target_kw or {}))
    c = dict(CAPTURE_DEFAULTS)
    c.update(capture or {})
    dist = round(t["x"] + 4.82, 2)
    tg = dict(tags or {})
    tg.setdefault("look", "default")
    return dict(name=name, target=t, capture=c, notes=notes, dist_m=dist,
                tags=tg, camera=camera or {})


# "Native" look: the HDR shader's lamp boost + bloom (tuned for the old two light
# bars) saturates the whole 2027 dot-matrix screen.  With camera_lamp_intensity=0
# the LEDs keep their native emission: dark screen + saturated coloured LED dots,
# which is what the official appendix images and the real 2027 armor look like.
# Same simulator binary, only camera look parameters differ.
NATIVE_LOOK = dict(camera_exposure=1.0, camera_bloom=0.05, camera_lamp_intensity=0.0)


# fmt: off
SCENARIOS = [
    # --- all 8 number x colour combos at ~2.8 m, default spin 1.65 rad/s -----
    scen("n3_blue_2.8m", dict(number=3, color="blue"), tags=dict(group="number_color", number="3", color="blue")),
    scen("n1_red_2.8m", dict(number=1, color="red"), tags=dict(group="number_color", number="1", color="red")),
    scen("n4_red_2.8m", dict(number=4, color="red"), tags=dict(group="number_color", number="4", color="red")),
    scen("n7_blue_2.8m", dict(number=7, color="blue"), tags=dict(group="number_color", number="7", color="blue")),
    scen("n1_blue_2.8m", dict(number=1, color="blue"), tags=dict(group="number_color", number="1", color="blue")),
    scen("n3_red_2.8m", dict(number=3, color="red"), tags=dict(group="number_color", number="3", color="red")),
    scen("n4_blue_2.8m", dict(number=4, color="blue"), tags=dict(group="number_color", number="4", color="blue")),
    scen("n7_red_2.8m", dict(number=7, color="red"), tags=dict(group="number_color", number="7", color="red")),
    # --- distance sweep at 2.8m spin (number 3 blue) --------------------------
    scen("n3_blue_1.3m", dict(x=-3.5), capture=dict(frames=36), tags=dict(group="distance", dist=1.3)),
    scen("n3_blue_1.8m", dict(x=-3.0), capture=dict(frames=36), tags=dict(group="distance", dist=1.8)),
    scen("n3_blue_3.8m", dict(x=-1.0), capture=dict(frames=36), tags=dict(group="distance", dist=3.8)),
    scen("n3_blue_4.8m", dict(x=0.0), capture=dict(frames=36), tags=dict(group="distance", dist=4.8)),
    scen("n3_blue_5.8m", dict(x=1.0), capture=dict(frames=36), tags=dict(group="distance", dist=5.8)),
    scen("n3_blue_7.3m", dict(x=2.5), capture=dict(frames=36), tags=dict(group="distance", dist=7.3)),
    scen("n4_red_1.3m", dict(number=4, color="red", x=-3.5), capture=dict(frames=30), tags=dict(group="distance", dist=1.3)),
    scen("n7_red_3.8m", dict(number=7, color="red", x=-1.0), capture=dict(frames=30), tags=dict(group="distance", dist=3.8)),
    # --- viewpoint: off-axis (y), elevation (z), tilt -------------------------
    scen("n7_red_offaxis_left", dict(number=7, color="red", x=-2.0, y=0.6), tags=dict(group="view", yaw_deg=12)),
    scen("n1_blue_offaxis_right", dict(number=1, color="blue", x=-2.0, y=-0.6), tags=dict(group="view", yaw_deg=-12)),
    scen("n3_blue_offaxis_left_strong", dict(x=-2.0, y=1.0), capture=dict(frames=30), tags=dict(group="view", yaw_deg=20)),
    scen("n3_blue_elev_up", dict(x=-2.0, z=0.25), tags=dict(group="view", elevation="up")),
    scen("n7_red_elev_down", dict(number=7, color="red", x=-2.0, z=-0.15), tags=dict(group="view", elevation="down")),
    scen("n1_red_tilt0", dict(number=1, color="red", tilt=0.0, speed=0.0, angle=0.0), capture=dict(frames=16, seconds=2.5), tags=dict(group="tilt", tilt=0)),
    scen("n4_red_tilt25", dict(number=4, color="red", tilt=25.0, speed=0.0, angle=0.3), capture=dict(frames=16, seconds=2.5), tags=dict(group="tilt", tilt=25)),
    # --- static orientations (yaw sweep) --------------------------------------
    scen("n4_blue_static_0deg", dict(number=4, color="blue", speed=0.0, angle=0.0), capture=dict(frames=16, seconds=2.5), tags=dict(group="static", yaw_deg=0)),
    scen("n4_blue_static_29deg", dict(number=4, color="blue", speed=0.0, angle=0.5), capture=dict(frames=16, seconds=2.5), tags=dict(group="static", yaw_deg=29)),
    scen("n4_blue_static_57deg", dict(number=4, color="blue", speed=0.0, angle=1.0), capture=dict(frames=16, seconds=2.5), tags=dict(group="static", yaw_deg=57)),
    scen("n1_red_static_74deg", dict(number=1, color="red", speed=0.0, angle=1.3), capture=dict(frames=16, seconds=2.5), tags=dict(group="static", yaw_deg=74)),
    # --- spin speed sweep ------------------------------------------------------
    scen("n7_red_spin_neg", dict(number=7, color="red", speed=-1.65), tags=dict(group="speed", speed=-1.65)),
    scen("n3_blue_spin_fast", dict(number=3, color="blue", speed=3.0), capture=dict(frames=36), tags=dict(group="speed", speed=3.0)),
    scen("n1_blue_spin_slow", dict(number=1, color="blue", speed=0.6), capture=dict(frames=36), tags=dict(group="speed", speed=0.6)),
    scen("n3_blue_spin_4.8m_fast", dict(number=3, color="blue", x=0.0, speed=3.0), capture=dict(frames=36), tags=dict(group="speed", speed=3.0, dist=4.8)),
    # --- LED whiteness ---------------------------------------------------------
    scen("n7_blue_whiteness0", dict(number=7, color="blue", whiteness=0.0, speed=0.0, angle=0.0), capture=dict(frames=16, seconds=2.5), tags=dict(group="whiteness", whiteness=0.0)),
    scen("n3_red_whiteness25", dict(number=3, color="red", whiteness=0.25, speed=0.0, angle=0.0), capture=dict(frames=16, seconds=2.5), tags=dict(group="whiteness", whiteness=0.25)),
]
# fmt: on

# append a native-look twin of every scenario
_SCENARIOS_DEFAULT = list(SCENARIOS)
for _s in _SCENARIOS_DEFAULT:
    _t = dict(_s["target"])
    _tags = dict(_s["tags"])
    _tags["look"] = "native"
    SCENARIOS.append(dict(name=_s["name"] + "_native", target=_t, capture=dict(_s["capture"]),
                          notes=("native LED emission look (lamp_intensity=0, bloom=0.05); "
                                 "same target/capture as " + _s["name"]),
                          dist_m=_s["dist_m"], tags=_tags, camera=dict(NATIVE_LOOK)))
SCENARIOS_DEFAULT = _SCENARIOS_DEFAULT

BY_NAME = {s["name"]: s for s in SCENARIOS}

if __name__ == "__main__":
    import sys
    if "--names" in sys.argv:
        print("\n".join(s["name"] for s in SCENARIOS))
        sys.exit(0)
    if "--names-default" in sys.argv:
        print("\n".join(s["name"] for s in _SCENARIOS_DEFAULT))
        sys.exit(0)
    for s in SCENARIOS:
        t = s["target"]
        print(f"{s['name']:<28} n={t['number']} {t['color']:<4} dist={s['dist_m']:.2f}m "
              f"speed={t['speed']:<5} angle={t['angle']:<4} tilt={t['tilt']} "
              f"x={t['x']} y={t['y']} z={t['z']}")
    print(f"total {len(SCENARIOS)} scenarios")
