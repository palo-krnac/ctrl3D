"""Delta (parallel) robots for the library, drawn by ctrl3CAD from their published sizes: three arms on
motors round the vertical, parallelogram rods to a level platform, a fourth axis turning the flange;
hanging from a mounting plate, its base frame on the floor under it. The sizes are close to the makers' data sheets,
not their CAD: check them before relying on them.

    python3 tools/delta_robots.py app/resources/robots
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robots import cylinder, write_qrc, write_stl  # noqa: E402

# id, maker, name, payload kg, working diameter mm, stroke mm, base R, platform R, upper, lower, rod gap, axis names, body, arm, dark
DELTAS = [
    ("abb_irb360_1_800", "ABB", "IRB 360-1/800 FlexPicker", 1, 800, 200, 130, 45, 250, 600, 50, ["axis 1", "axis 2", "axis 3", "axis 4"],
     (0.94, 0.94, 0.92), (0.94, 0.94, 0.92), (0.30, 0.30, 0.32)),
    ("abb_irb360_8_1130", "ABB", "IRB 360-8/1130 FlexPicker", 8, 1130, 350, 200, 60, 350, 850, 70, ["axis 1", "axis 2", "axis 3", "axis 4"],
     (0.94, 0.94, 0.92), (0.94, 0.94, 0.92), (0.30, 0.30, 0.32)),
    ("fanuc_m1ia_0_5a", "FANUC", "M-1iA/0.5A", 0.5, 280, 100, 60, 25, 100, 230, 24, ["J1", "J2", "J3", "J4"],
     (0.98, 0.83, 0.05), (0.98, 0.83, 0.05), (0.22, 0.22, 0.24)),
    ("fanuc_m3ia_6s", "FANUC", "M-3iA/6S", 6, 1350, 500, 200, 60, 400, 950, 80, ["J1", "J2", "J3", "J4"],
     (0.98, 0.83, 0.05), (0.98, 0.83, 0.05), (0.22, 0.22, 0.24)),
    ("kuka_kr3_d1200", "KUKA", "KR 3 D1200 (KR DELTA)", 3, 1200, 300, 180, 50, 350, 850, 70, ["A1", "A2", "A3", "A4"],
     (0.92, 0.92, 0.90), (0.98, 0.42, 0.05), (0.25, 0.25, 0.27)),
    ("yaskawa_mpp3h", "Yaskawa", "MPP3H", 3, 1300, 500, 190, 55, 380, 900, 70, ["S", "L", "U", "T"],
     (0.85, 0.86, 0.88), (0.05, 0.36, 0.70), (0.22, 0.24, 0.28)),
]
LOW, HIGH, SPEED = -45.0, 110.0, 600.0


def unit(i):
    a = i * 2 * math.pi / 3
    return np.array([math.cos(a), math.sin(a), 0.0])


def platform_z(R, r, L, l, th):
    """The platform's height under the motors with all three at th degrees (straight down the middle)."""
    t = math.radians(th)
    radial = R + L * math.cos(t) - r
    return -L * math.sin(t) - math.sqrt(max(0.0, l * l - radial * radial))


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    v = np.array([[lo[0] if k & 1 == 0 else hi[0], lo[1] if k & 2 == 0 else hi[1], lo[2] if k & 4 == 0 else hi[2]] for k in range(8)])
    f = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)]
    return np.array([[v[a], v[b], v[c]] for a, b, c in f])


def make(robot, out):
    rid, maker, name, payload, diameter, stroke, R, r, L, l, gap, names, body, arm, dark = robot
    H = 300.0 - platform_z(R, r, L, l, 40.0) + stroke / 2.0  # the middle of the stroke a little over a 300 mm conveyor
    drop = max(15.0, 0.25 * r)
    folder = os.path.join(out, rid)
    os.makedirs(folder, exist_ok=True)
    links = ["base_link"] + [f"upper_arm_{i + 1}" for i in range(3)] + [f"rod_{i + 1}{s}" for i in range(3) for s in "ab"] + ["platform", "flange"]
    meshes = []
    # The base: the motors' housing and a mounting plate over it (the frame it hangs from is the cell's).
    top = H + 0.45 * R
    parts = [cylinder([0, 0, top], [0, 0, top + 0.1 * R], R * 1.7, 6)]
    hub = [cylinder([0, 0, H - 0.2 * R], [0, 0, top - 0.5], R * 1.15, 40)]
    motors = []
    for i in range(3):
        u = unit(i)
        t = np.array([-u[1], u[0], 0.0])
        c = u * R + np.array([0, 0, H])
        motors.append(cylinder(c - t * 0.45 * R, c + t * 0.45 * R, 0.32 * R, 28))
        motors.append(cylinder(c - u * 0.1 * R + np.array([0, 0, 0.3 * R]), c - u * 0.1 * R + np.array([0, 0, 0.44 * R]), 0.22 * R, 20))
    meshes.append([(np.concatenate(parts), dark), (np.concatenate(hub), body), (np.concatenate(motors), dark)])
    # An upper arm: along its X from the motor's axis (its Y) to the elbow's cross bar.
    w = max(8.0, 0.07 * L)
    for i in range(3):
        meshes.append([(box([0, -w, -w * 0.8], [L, w, w * 0.8]), arm), (cylinder([0, -w * 1.6, 0], [0, w * 1.6, 0], w * 1.5, 24), arm),
                       (cylinder([L, -gap / 2 - w * 0.6, 0], [L, gap / 2 + w * 0.6, 0], w * 0.75, 16), dark)])
    # A rod: down its Z, a ball at each end.
    rr = max(3.0, 0.011 * l)
    for _ in range(6):
        meshes.append([(cylinder([0, 0, rr], [0, 0, l - rr], rr, 14), dark), (cylinder([0, 0, -rr * 1.6], [0, 0, rr * 1.6], rr * 1.8, 14), (0.75, 0.75, 0.78)),
                       (cylinder([0, 0, l - rr * 1.6], [0, 0, l + rr * 1.6], rr * 1.8, 14), (0.75, 0.75, 0.78))])
    # The platform: a disc, a cross bar where each arm's rods come down.
    pl = [cylinder([0, 0, -0.18 * r], [0, 0, 0.18 * r], r * 0.95, 36)]
    for i in range(3):
        u = unit(i)
        t = np.array([-u[1], u[0], 0.0])
        pl.append(cylinder(u * r - t * (gap / 2 + rr), u * r + t * (gap / 2 + rr), rr * 1.4, 12))
    meshes.append([(np.concatenate(pl), arm)])
    # The flange (its Z down): a turning disc and a short shaft up to the platform.
    meshes.append([(cylinder([0, 0, -drop + 2], [0, 0, 0], r * 0.25, 20), dark), (cylinder([0, 0, 0], [0, 0, max(6.0, 0.1 * r)], r * 0.5, 28), dark)])
    files = []
    for k, (ln, parts) in enumerate(zip(links, meshes)):
        f = f"link_{k}.stl"
        write_stl(os.path.join(folder, f), parts)
        files.append({"name": ln, "mesh": f, "triangles": int(sum(len(p) for p, _ in parts))})
    joints = []
    for i in range(3):
        u = unit(i)
        joints.append({"name": names[i], "urdf": f"joint_{i + 1}", "type": "revolute", "parent": 0, "child": 1 + i,
                       "xyz": [round(float(u[0] * R), 4), round(float(u[1] * R), 4), round(H, 4)], "rpy": [0.0, 0.0, 120.0 * i], "axis": [0.0, 1.0, 0.0],
                       "low": LOW, "high": HIGH, "speed": SPEED})
    joints.append({"name": names[3], "urdf": "joint_4", "type": "revolute", "parent": 10, "child": 11, "xyz": [0.0, 0.0, -drop], "rpy": [180.0, 0.0, 0.0],
                   "axis": [0.0, 0.0, 1.0], "low": -360.0, "high": 360.0, "speed": 3000.0})
    data = {"id": rid, "maker": maker, "name": name, "payload": payload, "reach": diameter / 2.0,
            "source": "drawn by ctrl3CAD from the maker's published working range and sizes",
            "licence": "ctrl3CAD (LGPL-2.1-or-later)",
            "notice": "A delta robot drawn by ctrl3CAD: its sizes are close to the maker's data sheet, not its CAD; check them before relying on them.",
            "up": "z", "links": files, "joints": joints, "flange": {"link": 11, "xyz": [0, 0, 0], "rpy": [0, 0, 0]},
            "delta": {"baseRadius": R, "platformRadius": r, "upperArm": L, "lowerArm": l, "rodGap": gap, "height": round(H, 3), "flangeDrop": drop,
                      "fourth": True, "diameter": diameter, "stroke": stroke}}
    json.dump(data, open(os.path.join(folder, "robot.json"), "w"), indent=1)
    return data


def main():
    out = sys.argv[1]
    index = json.load(open(os.path.join(out, "index.json")))
    ids = {d[0] for d in DELTAS}
    index = [e for e in index if e["id"] not in ids]
    for robot in DELTAS:
        data = make(robot, out)
        index.append({k: data[k] for k in ("id", "maker", "name", "payload", "reach", "licence")})
        print(f"{robot[0]:22s} motors at {data['delta']['height']:.0f} mm, {sum(l['triangles'] for l in data['links'])} triangles")
    json.dump(index, open(os.path.join(out, "index.json"), "w"), indent=1)
    write_qrc(out)


if __name__ == "__main__":
    main()
