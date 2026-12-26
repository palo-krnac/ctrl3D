#!/usr/bin/env python3
"""Robot library: industrial robots from the ROS-Industrial support packages (and Universal Robots'
description) turned into ctrl3CAD's robot format.

    python3 tools/robots.py <folder with the cloned repositories> app/resources/robots [robot ids...]

The repositories: github.com/ros-industrial/kuka_experimental, /abb, /fanuc. Each robot becomes a folder:
robot.json (its maker, name, licence, the chain of joints: origins in mm and degrees, axes, limits,
speeds; its flange) and one binary STL per link in the link's own frame, in mm, each triangle's
colour in its attribute (0x8000 | RGB555). The meshes are simplified (vertex clustering) to keep the
library small; the collision meshes check that the visual ones stand where they should.
"""

import json
import math
import shutil
import os
import re
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

XACRO = "http://wiki.ros.org/xacro"
XACROS = ["{%s}" % XACRO, "{http://www.ros.org/wiki/xacro}", "{http://ros.org/wiki/xacro}"]

# ---- The robots: maker, its name, the package and xacro, its licence ----
ROBOTS = [
    # KUKA (Apache-2.0)
    ("kuka_kr3_r540", "KUKA", "KR 3 R540", "kuka_kr3_support", "kr3r540", 3, 541),
    ("kuka_kr6_r700_sixx", "KUKA", "KR 6 R700 sixx", "kuka_kr6_support", "kr6r700sixx", 6, 706),
    ("kuka_kr6_r900_sixx", "KUKA", "KR 6 R900 sixx", "kuka_kr6_support", "kr6r900sixx", 6, 901),
    ("kuka_kr10_r1100_sixx", "KUKA", "KR 10 R1100 sixx", "kuka_kr10_support", "kr10r1100sixx", 10, 1101),
    ("kuka_kr10_r1420", "KUKA", "KR 10 R1420", "kuka_kr10_support", "kr10r1420", 10, 1420),
    ("kuka_kr16_2", "KUKA", "KR 16-2", "kuka_kr16_support", "kr16_2", 16, 1611),
    ("kuka_kr120_r2500_pro", "KUKA", "KR 120 R2500 pro", "kuka_kr120_support", "kr120r2500pro", 120, 2496),
    ("kuka_kr150_r3100_2", "KUKA", "KR 150 R3100-2", "kuka_kr150_support", "kr150r3100_2", 150, 3100),
    ("kuka_kr210_l150", "KUKA", "KR 210 L150", "kuka_kr210_support", "kr210l150", 150, 3100),
    # ABB (Apache-2.0)
    ("abb_irb120", "ABB", "IRB 120-3/0.58", "abb_irb120_support", "irb120_3_58", 3, 580),
    ("abb_irb1200_5_90", "ABB", "IRB 1200-5/0.9", "abb_irb1200_support", "irb1200_5_90", 5, 901),
    ("abb_irb1200_7_70", "ABB", "IRB 1200-7/0.7", "abb_irb1200_support", "irb1200_7_70", 7, 703),
    ("abb_irb1600_10_145", "ABB", "IRB 1600-10/1.45", "abb_irb1600_support", "irb1600_10_145", 10, 1450),
    ("abb_irb2400", "ABB", "IRB 2400-16/1.55", "abb_irb2400_support", "irb2400", 16, 1550),
    ("abb_irb2600_12_165", "ABB", "IRB 2600-12/1.65", "abb_irb2600_support", "irb2600_12_165", 12, 1650),
    ("abb_irb4600_40_255", "ABB", "IRB 4600-40/2.55", "abb_irb4600_support", "irb4600_40_255", 40, 2550),
    ("abb_irb52_7_120", "ABB", "IRB 52-7/1.2", "abb_irb52_support", "irb52_7_120", 7, 1200),
    ("abb_irb6640_185_280", "ABB", "IRB 6640-185/2.8", "abb_irb6640_support", "irb6640_185_280", 185, 2800),
    ("abb_irb6700_200_260", "ABB", "IRB 6700-200/2.6", "abb_irb6700_support", "irb6700_200_260", 200, 2600),
    ("abb_irb7600_150_350", "ABB", "IRB 7600-150/3.5", "abb_irb7600_support", "irb7600_150_350", 150, 3500),
    ("abb_crb15000_5_95", "ABB", "CRB 15000 (GoFa) 5/0.95", "abb_crb15000_support", "crb15000_5_95", 5, 950),
    # FANUC (BSD-3-Clause)
    ("fanuc_lrmate200id", "FANUC", "LR Mate 200iD", "fanuc_lrmate200id_support", "lrmate200id", 7, 717),
    ("fanuc_lrmate200id7l", "FANUC", "LR Mate 200iD/7L", "fanuc_lrmate200id_support", "lrmate200id7l", 7, 911),
    ("fanuc_m10ia", "FANUC", "M-10iA", "fanuc_m10ia_support", "m10ia", 10, 1420),
    ("fanuc_m20ia", "FANUC", "M-20iA", "fanuc_m20ia_support", "m20ia", 20, 1811),
    ("fanuc_m20ib25", "FANUC", "M-20iB/25", "fanuc_m20ib_support", "m20ib25", 25, 1853),
    ("fanuc_m710ic50", "FANUC", "M-710iC/50", "fanuc_m710ic_support", "m710ic50", 50, 2050),
    ("fanuc_r2000ic165f", "FANUC", "R-2000iC/165F", "fanuc_r2000ic_support", "r2000ic165f", 165, 2655),
    ("fanuc_r2000ic210l", "FANUC", "R-2000iC/210L", "fanuc_r2000ic_support", "r2000ic210l", 210, 3100),
    ("fanuc_m900ib700", "FANUC", "M-900iB/700", "fanuc_m900ib_support", "m900ib700", 700, 2832),
    ("fanuc_cr7ia", "FANUC", "CR-7iA", "fanuc_cr7ia_support", "cr7ia", 7, 717),
    ("fanuc_cr35ia", "FANUC", "CR-35iA", "fanuc_cr35ia_support", "cr35ia", 35, 1813),
    ("fanuc_crx10ial", "FANUC", "CRX-10iA/L", "fanuc_crx10ia_support", "crx10ial", 10, 1418),
]
LICENCE = {"KUKA": ("Apache-2.0", "ros-industrial/kuka_experimental"), "ABB": ("Apache-2.0", "ros-industrial/abb"),
           "FANUC": ("BSD-3-Clause", "ros-industrial/fanuc")}
TRIANGLES = 24000  # a robot's meshes together at the most (simplified by ctrl3d-cli simplify-stl)
CLI = os.environ.get("CTRL3D_CLI", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "occ", "cli", "ctrl3d-cli"))


# ---- A small xacro: properties, macros (with blocks), includes, if/unless, ${} and $(find), $(arg) ----
class Xacro:
    def __init__(self, packages):
        self.packages = packages
        self.props = {}
        self.macros = {}
        self.args = {}

    def find(self, pkg):
        if pkg not in self.packages:
            raise KeyError("package " + pkg)
        return self.packages[pkg]

    def subst(self, text):
        if text is None:
            return None
        text = re.sub(r"\$\(find ([^)]+)\)", lambda m: self.find(m.group(1)), text)
        text = re.sub(r"\$\(arg ([^)]+)\)", lambda m: str(self.args.get(m.group(1), "")), text)
        if "${" not in text:
            return text
        parts = re.split(r"(\$\{[^}]*\})", text)
        if len(parts) == 3 and parts[0] == "" and parts[2] == "":
            v = self.eval(parts[1][2:-1])
            return v if isinstance(v, str) else repr_num(v)
        out = ""
        for p in parts:
            if p.startswith("${"):
                v = self.eval(p[2:-1])
                out += v if isinstance(v, str) else repr_num(v)
            else:
                out += p
        return out

    def eval(self, expr):
        scope = {"pi": math.pi, "radians": math.radians, "degrees": math.degrees, "sin": math.sin, "cos": math.cos,
                 "tan": math.tan, "sqrt": math.sqrt, "abs": abs, "min": min, "max": max, "True": True, "False": False,
                 "true": True, "false": False, "math": math}
        scope.update(self.props)
        try:
            return eval(expr, {"__builtins__": {}}, scope)
        except Exception:
            return expr

    def value(self, v):
        if isinstance(v, str):
            try:
                return float(v)
            except ValueError:
                return v
        return v

    def expand(self, node, parent, blocks):
        tag = node.tag
        local = None
        for x in XACROS:
            if tag.startswith(x):
                local = tag[len(x):]
        if isinstance(tag, str) and tag.startswith("xacro:"):
            local = tag[6:]
        if local is not None:
            if local == "include":
                path = self.subst(node.get("filename"))
                root = ET.parse(path).getroot()
                for child in list(root):
                    self.expand(child, parent, blocks)
            elif local == "property":
                name = node.get("name")
                if node.get("value") is not None:
                    self.props[name] = self.value(self.subst(node.get("value")))
                else:
                    self.props[name] = list(node)
            elif local == "arg":
                self.args.setdefault(node.get("name"), self.subst(node.get("default", "")))
            elif local == "macro":
                self.macros[node.get("name")] = node
            elif local in ("if", "unless"):
                v = self.subst(node.get("value"))
                truth = str(v).lower() in ("1", "true", "1.0") if not isinstance(v, bool) else v
                if (local == "if") == bool(truth):
                    for child in list(node):
                        self.expand(child, parent, blocks)
            elif local == "insert_block":
                for child in blocks.get(node.get("name"), []):
                    self.expand(child, parent, blocks)
            elif local in self.macros:
                self.call(self.macros[local], node, parent)
            elif local in ("element", "attribute"):
                pass
            return
        out = ET.SubElement(parent, tag)
        for k, v in node.attrib.items():
            out.set(k, str(self.subst(v)))
        for child in list(node):
            self.expand(child, out, blocks)

    def call(self, macro, node, parent):
        saved = dict(self.props)
        params = (macro.get("params") or "").split()
        children = [c for c in list(node)]
        blocks = {}
        for p in params:
            name, default = p, None
            if ":=" in p:
                name, default = p.split(":=", 1)
            elif "=" in p:
                name, default = p.split("=", 1)
            if name.startswith("**"):
                blocks[name[2:]] = children
                continue
            if name.startswith("*"):
                blocks[name[1:]] = [children.pop(0)] if children else []
                continue
            if node.get(name) is not None:
                self.props[name] = self.value(self.subst(node.get(name)))
            elif default is not None:
                d = default[1:] if default.startswith("^|") else default.lstrip("^")
                self.props[name] = self.value(self.subst(d))
        for child in list(macro):
            self.expand(child, parent, blocks)
        self.props = saved


def repr_num(v):
    if isinstance(v, float):
        return repr(v)
    return str(v)


def packages_in(root):
    out = {}
    for dirpath, dirnames, filenames in os.walk(root):
        if "package.xml" in filenames:
            out[os.path.basename(dirpath)] = dirpath
            dirnames[:] = [d for d in dirnames if d not in ("meshes", "urdf", "config", "launch")]
    return out


def urdf_of(xacro_path, packages):
    x = Xacro(packages)
    root = ET.parse(xacro_path).getroot()
    robot = ET.Element("robot")
    for child in list(root):
        x.expand(child, robot, {})
    return robot


# ---- Transforms ----
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin_of(el):
    T = np.eye(4)
    if el is None:
        return T
    o = el.find("origin")
    if o is None:
        return T
    xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()]
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def to_rpy(R):
    # ZYX: R = Rz(y) Ry(p) Rx(r)
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = math.atan2(-R[1, 2], R[1, 1])
        y = 0.0
    return r, p, y


# ---- Meshes: STL and COLLADA, each a list of (triangles Nx3x3 in m, rgb) ----
def read_stl(path):
    data = open(path, "rb").read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            arr = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n)
            return arr["v"].astype(np.float64)
    tris, cur = [], []
    for line in data.decode("latin-1").splitlines():
        s = line.strip().split()
        if s and s[0] == "vertex":
            cur.append([float(s[1]), float(s[2]), float(s[3])])
            if len(cur) == 3:
                tris.append(cur)
                cur = []
    return np.array(tris, dtype=np.float64).reshape(-1, 3, 3)


def dae_matrix(node, ns):
    M = np.eye(4)
    for child in list(node):
        t = child.tag.replace(ns, "")
        vals = [float(v) for v in (child.text or "").split()]
        if t == "matrix" and len(vals) == 16:
            M = M @ np.array(vals).reshape(4, 4)
        elif t == "translate":
            T = np.eye(4)
            T[:3, 3] = vals
            M = M @ T
        elif t == "rotate":
            ax = np.array(vals[:3])
            ax = ax / (np.linalg.norm(ax) or 1)
            a = math.radians(vals[3])
            K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            T = np.eye(4)
            T[:3, :3] = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
            M = M @ T
        elif t == "scale":
            T = np.eye(4)
            T[0, 0], T[1, 1], T[2, 2] = vals
            M = M @ T
    return M


def read_dae(path, honour_up=True, unit_scale=None):
    root = ET.parse(path).getroot()
    ns = root.tag[: root.tag.index("}") + 1] if root.tag.startswith("{") else ""
    q = lambda p: p.replace("/", "/" + ns).replace("//" + ns, "//" + ns) if ns else p
    unit = root.find(f"{ns}asset/{ns}unit")
    scale = float(unit.get("meter")) if unit is not None and unit.get("meter") else 1.0
    if unit_scale is not None:
        scale = unit_scale
    up = root.find(f"{ns}asset/{ns}up_axis")
    up = up.text.strip() if up is not None and up.text else "Y_UP"
    # Materials: effect colours.
    effects = {}
    for eff in root.iter(f"{ns}effect"):
        col = None
        for d in eff.iter(f"{ns}diffuse"):
            c = d.find(f"{ns}color")
            if c is not None:
                col = [float(v) for v in c.text.split()][:3]
        effects[eff.get("id")] = col
    materials = {}
    for mat in root.iter(f"{ns}material"):
        ie = mat.find(f"{ns}instance_effect")
        if ie is not None:
            materials[mat.get("id")] = effects.get(ie.get("url", "#")[1:])
    geoms = {g.get("id"): g for g in root.iter(f"{ns}geometry")}
    nodes = {n.get("id"): n for n in root.iter(f"{ns}node") if n.get("id")}
    parts = []

    def geometry(g, M, binding):
        mesh = g.find(f"{ns}mesh")
        if mesh is None:
            return
        sources = {}
        for s in mesh.findall(f"{ns}source"):
            fa = s.find(f"{ns}float_array")
            acc = s.find(f".//{ns}accessor")
            stride = int(acc.get("stride", "3")) if acc is not None else 3
            if fa is not None and fa.text:
                sources[s.get("id")] = np.array([float(v) for v in fa.text.split()]).reshape(-1, stride)[:, :3]
        verts = {}
        for v in mesh.findall(f"{ns}vertices"):
            for inp in v.findall(f"{ns}input"):
                if inp.get("semantic") == "POSITION":
                    verts[v.get("id")] = sources.get(inp.get("source")[1:])
        for prim in list(mesh):
            kind = prim.tag.replace(ns, "")
            if kind not in ("triangles", "polylist", "polygons"):
                continue
            inputs = prim.findall(f"{ns}input")
            stride = max(int(i.get("offset", "0")) for i in inputs) + 1 if inputs else 1
            off, pos = 0, None
            for i in inputs:
                if i.get("semantic") == "VERTEX":
                    off, pos = int(i.get("offset", "0")), verts.get(i.get("source")[1:])
                elif i.get("semantic") == "POSITION" and pos is None:
                    off, pos = int(i.get("offset", "0")), sources.get(i.get("source")[1:])
            if pos is None:
                continue
            polys = []
            if kind == "polygons":
                for pe in prim.findall(f"{ns}p"):
                    idx = np.array([int(v) for v in pe.text.split()]).reshape(-1, stride)[:, off]
                    polys.append(idx)
            else:
                pe = prim.find(f"{ns}p")
                if pe is None or not pe.text:
                    continue
                idx = np.array([int(v) for v in pe.text.split()]).reshape(-1, stride)[:, off]
                if kind == "triangles":
                    polys = list(idx.reshape(-1, 3))
                else:
                    vc = [int(v) for v in prim.find(f"{ns}vcount").text.split()]
                    k = 0
                    for c in vc:
                        polys.append(idx[k:k + c])
                        k += c
            tri = []
            for poly in polys:
                for j in range(1, len(poly) - 1):
                    tri.append((poly[0], poly[j], poly[j + 1]))
            if not tri:
                continue
            tri = np.array(tri)
            P = np.c_[pos, np.ones(len(pos))] @ M.T
            T = P[:, :3][tri]
            col = materials.get(binding.get(prim.get("material"), prim.get("material")))
            parts.append((T * scale, col))

    def walk(node, M):
        M = M @ dae_matrix(node, ns)
        for ig in node.findall(f"{ns}instance_geometry"):
            binding = {}
            for im in ig.iter(f"{ns}instance_material"):
                binding[im.get("symbol")] = im.get("target", "#")[1:]
            g = geoms.get(ig.get("url", "#")[1:])
            if g is not None:
                geometry(g, M, binding)
        for inode in node.findall(f"{ns}instance_node"):
            n = nodes.get(inode.get("url", "#")[1:])
            if n is not None:
                walk(n, M)
        for child in node.findall(f"{ns}node"):
            walk(child, M)

    for scene in root.iter(f"{ns}visual_scene"):
        for n in scene.findall(f"{ns}node"):
            walk(n, np.eye(4))
    if not honour_up:
        return parts
    if up == "Y_UP":
        R = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)  # y up to z up
        parts = [(T @ R.T, c) for T, c in parts]
    elif up == "X_UP":
        R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
        parts = [(T @ R.T, c) for T, c in parts]
    return parts


# ---- Simplifying: vertex clustering, colour by colour ----
def cluster(tris, cell):
    if len(tris) == 0:
        return tris
    pts = tris.reshape(-1, 3)
    keys = np.floor(pts / cell).astype(np.int64)
    uniq, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    sums = np.zeros((len(uniq), 3))
    np.add.at(sums, inverse, pts)
    counts = np.bincount(inverse, minlength=len(uniq)).reshape(-1, 1)
    centres = sums / counts
    idx = inverse.reshape(-1, 3)
    keep = (idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])
    idx = idx[keep]
    # The same triangle twice: once.
    s = np.sort(idx, axis=1)
    _, first = np.unique(s, axis=0, return_index=True)
    idx = idx[np.sort(first)]
    return centres[idx]


def simplify(links, target):
    total = sum(len(t) for parts in links.values() for t, _ in parts)
    if total <= target:
        return links, 0.0
    allpts = np.concatenate([t.reshape(-1, 3) for parts in links.values() for t, _ in parts])
    size = float(np.max(allpts.max(axis=0) - allpts.min(axis=0)))
    lo, hi = size * 1e-4, size * 0.05
    best = None
    for _ in range(18):
        cell = math.sqrt(lo * hi)
        out = {k: [(cluster(t, cell), c) for t, c in parts] for k, parts in links.items()}
        n = sum(len(t) for parts in out.values() for t, _ in parts)
        if n > target:
            lo = cell
        else:
            hi = cell
            best = (out, cell)
    return best if best else (links, 0.0)


def rgb555(c):
    r, g, b = [max(0, min(31, int(round(v * 31)))) for v in c]
    return 0x8000 | (r << 10) | (g << 5) | b


def write_stl(path, parts):
    tris = [(t, c) for t, c in parts if len(t)]
    n = sum(len(t) for t, _ in tris)
    with open(path, "wb") as f:
        f.write(b"ctrl3CAD robot link, mm, colour 0x8000|RGB555".ljust(80, b" "))
        f.write(struct.pack("<I", n))
        for t, c in tris:
            attr = rgb555(c)
            nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
            ln = np.linalg.norm(nrm, axis=1).reshape(-1, 1)
            nrm = np.where(ln > 0, nrm / np.where(ln > 0, ln, 1), 0)
            rec = np.zeros(len(t), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
            rec["n"] = nrm
            rec["v"] = t
            rec["a"] = attr
            f.write(rec.tobytes())


def colour_of(el, urdf):
    mat = el.find("material") if el is not None else None
    if mat is None:
        return None
    c = mat.find("color")
    if c is None:
        for m in urdf.findall("material"):
            if m.get("name") == mat.get("name") and m.find("color") is not None:
                c = m.find("color")
    if c is None or not c.get("rgba"):
        return None
    return [float(v) for v in c.get("rgba").split()][:3]


def bbox(tris):
    p = tris.reshape(-1, 3)
    return p.min(axis=0), p.max(axis=0)


def convert(robot, packages, out_root):
    rid, maker, name, pkg, xacro, payload, reach = robot
    path = os.path.join(packages[pkg], "urdf", xacro + ".xacro")
    urdf = urdf_of(path, packages)
    links = {l.get("name"): l for l in urdf.findall("link")}
    joints = urdf.findall("joint")
    child_of = {j.find("child").get("link"): j for j in joints}
    # The chain from the root to the flange (or tool0, or the last link).
    roots = [n for n in links if n not in child_of]
    root = roots[0]
    children = {}
    for j in joints:
        children.setdefault(j.find("parent").get("link"), []).append(j)

    def depth(link):
        return max([1 + depth(j.find("child").get("link")) for j in children.get(link, [])] or [0])

    # Every link's frame at zero, from the root.
    frames = {root: np.eye(4)}
    order = [root]
    k = 0
    while k < len(order):
        for j in children.get(order[k], []):
            c = j.find("child").get("link")
            frames[c] = frames[order[k]] @ origin_of(j)
            order.append(c)
        k += 1
    moving = [j for j in joints if j.get("type") in ("revolute", "continuous", "prismatic")]
    # Each moving joint's body: its child link and everything fixed to it.
    body_of = {}
    for link in order:
        j = child_of.get(link)
        if j is None:
            body_of[link] = root
        elif j.get("type") in ("revolute", "continuous", "prismatic"):
            body_of[link] = link
        else:
            body_of[link] = body_of[j.find("parent").get("link")]
    bodies = [root] + [j.find("child").get("link") for j in moving]
    meshes = {b: [] for b in bodies}
    warnings = []
    for link in order:
        el = links[link]
        body = body_of[link]
        Tb = np.linalg.inv(frames[body]) @ frames[link]
        for vis in el.findall("visual"):
            geo = vis.find("geometry")
            m = geo.find("mesh") if geo is not None else None
            if m is None:
                continue
            fn = m.get("filename")
            mp = re.sub(r"^package://([^/]+)", lambda mm: packages[mm.group(1)], fn)
            sc = [float(v) for v in (m.get("scale") or "1 1 1").split()]
            col = colour_of(vis, urdf) or [0.7, 0.7, 0.7]
            parts = read_dae(mp) if mp.lower().endswith(".dae") else [(read_stl(mp), None)]
            # Some files' up axis or unit is not what the robot's description reads them as: the
            # reading whose size matches the collision mesh best.
            colm = el.find("collision/geometry/mesh")
            cp = re.sub(r"^package://([^/]+)", lambda mm: packages[mm.group(1)], colm.get("filename")) if colm is not None else ""
            Rv = origin_of(vis)[:3, :3]
            Rc = origin_of(el.find("collision"))[:3, :3]
            if cp and os.path.exists(cp) and cp.lower().endswith(".stl"):
                clo, chi = bbox(read_stl(cp) @ Rc.T)
                ce = chi - clo
                best, err, default_err = parts, None, 0.0
                for up_ in (True, False):
                    for us in (None, 1.0, 0.1, 0.01, 0.001, 0.0254):
                        if mp.lower().endswith(".dae"):
                            cand = read_dae(mp, up_, us)
                        elif up_:
                            cand = [(read_stl(mp) * (us or 1.0), None)]
                        else:
                            continue
                        if not cand:
                            continue
                        lo_, hi_ = bbox((np.concatenate([tt for tt, _ in cand]) * np.array(sc)) @ Rv.T)
                        e = float(np.max(np.abs(np.log((hi_ - lo_ + 1e-4) / (ce + 1e-4)))))
                        if us is None and up_:
                            default_err = e
                        if err is None or e < err - 1e-9:
                            best, err = cand, e
                # Another reading only where the file's own is plainly wrong and the other fits.
                if default_err > 0.12 and err < default_err / 2.0:
                    parts = best
            T = Tb @ origin_of(vis)
            for tris, c in parts:
                t = tris * np.array(sc)
                t = t @ T[:3, :3].T + T[:3, 3]
                meshes[body].append((t * 1000.0, c if c is not None else col))
            if parts and cp and os.path.exists(cp) and cp.lower().endswith(".stl"):
                vlo, vhi = bbox((np.concatenate([tt for tt, _ in parts]) * np.array(sc)) @ Rv.T)
                clo, chi = bbox(read_stl(cp) @ Rc.T)
                if np.max(np.abs((vhi - vlo) - (chi - clo))) > 0.1 * max(1e-6, np.max(chi - clo)) + 0.01:
                    warnings.append(f"{link}: visual {np.round(vhi - vlo, 3)} m, collision {np.round(chi - clo, 3)} m")
    folder = os.path.join(out_root, rid)
    os.makedirs(folder, exist_ok=True)
    total = sum(len(tt) for parts in meshes.values() for tt, _ in parts)
    out_links = []
    for i, b in enumerate(bodies):
        file = f"link_{i}.stl"
        path = os.path.join(folder, file)
        write_stl(path, meshes[b])
        n = sum(len(tt) for tt, _ in meshes[b])
        if total > TRIANGLES and n > 200:
            want = max(200, int(TRIANGLES * n / total))
            subprocess.run([CLI, "simplify-stl", path, path, str(want)], check=True, capture_output=True)
            n = struct.unpack("<I", open(path, "rb").read(84)[80:84])[0]
        out_links.append({"name": b, "mesh": file, "triangles": int(n)})  # its URDF link name
    cell = total
    out_joints = []
    names = {}
    axis_no = 0
    for i, j in enumerate(moving):
        if j.find("mimic") is None:
            axis_no += 1
            names[j.get("name")] = (f"A{axis_no}" if maker == "KUKA" else (f"J{axis_no}" if maker == "FANUC" else f"axis {axis_no}"))
        else:
            names[j.get("name")] = "linkage " + str(i + 1)
    for i, j in enumerate(moving):
        parent_body = body_of[j.find("parent").get("link")]
        child = j.find("child").get("link")
        T = np.linalg.inv(frames[parent_body]) @ frames[child]  # the child's frame in its body's parent
        r, p, y = to_rpy(T[:3, :3])
        lim = j.find("limit")
        axis = [float(v) for v in (j.find("axis").get("xyz") if j.find("axis") is not None else "1 0 0").split()]
        rot = j.get("type") != "prismatic"
        f = math.degrees if rot else (lambda v: v * 1000.0)
        item = {"name": names[j.get("name")], "urdf": j.get("name"),
                "type": "revolute" if rot else "prismatic",
                "parent": bodies.index(parent_body), "child": bodies.index(child),
                "xyz": [round(v * 1000.0, 4) for v in T[:3, 3]], "rpy": [round(math.degrees(v), 6) for v in (r, p, y)],
                "axis": axis,
                "low": round(f(float(lim.get("lower", "-3.14159"))), 4) if lim is not None else -360,
                "high": round(f(float(lim.get("upper", "3.14159"))), 4) if lim is not None else 360,
                "speed": round(f(float(lim.get("velocity", "0"))), 3) if lim is not None else 0}
        mim = j.find("mimic")
        if mim is not None:
            src_name = mim.get("joint")
            src = [k for k, jj in enumerate(moving) if jj.get("name") == src_name]
            if src:
                item["mimic"] = {"joint": src[0], "ratio": float(mim.get("multiplier", "1")), "offset": f(float(mim.get("offset", "0")))}
        out_joints.append(item)
    # The flange: tool0 (REP 199 flange) in the last body.
    flange = None
    for nm in ("tool0", "flange"):
        if nm in frames:
            T = np.linalg.inv(frames[body_of[nm]]) @ frames[nm]
            r, p, y = to_rpy(T[:3, :3])
            flange = {"link": bodies.index(body_of[nm]), "xyz": [round(v * 1000.0, 4) for v in T[:3, 3]],
                      "rpy": [round(math.degrees(v), 6) for v in (r, p, y)], "frame": nm}
            break
    lic, repo = LICENCE[maker]
    data = {"id": rid, "maker": maker, "name": name, "payload": payload, "reach": reach,
            "source": f"https://github.com/{repo} ({pkg}/{xacro})", "licence": lic,
            "notice": "Model data from the ROS-Industrial project; check it against the maker's data sheet before relying on it.",
            "up": "z", "links": out_links, "joints": out_joints, "flange": flange}
    json.dump(data, open(os.path.join(folder, "robot.json"), "w"), indent=1)
    return data, warnings, cell


# ---- More makers, read by ctrl3CAD's own URDF/xacro reader (ctrl3d-cli urdf) ----
# (id, maker, name, repository folder, xacro (in the repository), xacro arguments, payload kg)
ROBOTS_CLI = [
    # Universal Robots: their meshes under UR's Terms and Conditions for Use of Graphical Documentation
    ("ur_ur3e", "Universal Robots", "UR3e", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur3e", "name": "ur3e"}, 3),
    ("ur_ur5e", "Universal Robots", "UR5e", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur5e", "name": "ur5e"}, 5),
    ("ur_ur7e", "Universal Robots", "UR7e", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur7e", "name": "ur7e"}, 7.5),
    ("ur_ur10e", "Universal Robots", "UR10e", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur10e", "name": "ur10e"}, 12.5),
    ("ur_ur12e", "Universal Robots", "UR12e", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur12e", "name": "ur12e"}, 12),
    ("ur_ur15", "Universal Robots", "UR15", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur15", "name": "ur15"}, 15),
    ("ur_ur16e", "Universal Robots", "UR16e", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur16e", "name": "ur16e"}, 16),
    ("ur_ur20", "Universal Robots", "UR20", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur20", "name": "ur20"}, 20),
    ("ur_ur30", "Universal Robots", "UR30", "Universal_Robots_ROS2_Description", "urdf/ur.urdf.xacro", {"ur_type": "ur30", "name": "ur30"}, 30),
    # Yaskawa Motoman (BSD-3-Clause)
    ("yaskawa_motomini", "Yaskawa", "MotoMINI", "motoman", "motoman_motomini_support/urdf/motomini.xacro", {}, 0.5),
    ("yaskawa_gp7", "Yaskawa", "GP7", "motoman", "motoman_gp7_support/urdf/gp7.xacro", {}, 7),
    ("yaskawa_gp8", "Yaskawa", "GP8", "motoman", "motoman_gp8_support/urdf/gp8.xacro", {}, 8),
    ("yaskawa_gp12", "Yaskawa", "GP12", "motoman", "motoman_gp12_support/urdf/gp12.xacro", {}, 12),
    ("yaskawa_gp25", "Yaskawa", "GP25", "motoman", "motoman_gp25_support/urdf/gp25.xacro", {}, 25),
    ("yaskawa_gp50", "Yaskawa", "GP50", "motoman", "motoman_gp50_support/urdf/gp50.xacro", {}, 50),
    ("yaskawa_gp88", "Yaskawa", "GP88", "motoman", "motoman_gp88_support/urdf/gp88.xacro", {}, 88),
    ("yaskawa_gp180", "Yaskawa", "GP180", "motoman", "motoman_gp180_support/urdf/gp180.xacro", {}, 180),
    ("yaskawa_gp225", "Yaskawa", "GP225", "motoman", "motoman_gp225_support/urdf/gp225.xacro", {}, 225),
    ("yaskawa_ar2010", "Yaskawa", "AR2010", "motoman", "motoman_ar2010_support/urdf/ar2010.xacro", {}, 12),
    ("yaskawa_hc10", "Yaskawa", "HC10", "motoman", "motoman_hc10_support/urdf/hc10.xacro", {}, 10),
    ("yaskawa_hc20", "Yaskawa", "HC20", "motoman", "motoman_hc20_support/urdf/hc20.xacro", {}, 20),
    # Staubli (Apache-2.0)
    ("staubli_tx60", "Staubli", "TX60", "staubli_experimental", "staubli_tx60_support/urdf/tx60.xacro", {}, 3.5),
    ("staubli_tx60l", "Staubli", "TX60L", "staubli_experimental", "staubli_tx60_support/urdf/tx60l.xacro", {}, 2),
    ("staubli_tx90", "Staubli", "TX90", "staubli_experimental", "staubli_tx90_support/urdf/tx90.xacro", {}, 7),
    ("staubli_tx90l", "Staubli", "TX90L", "staubli_experimental", "staubli_tx90_support/urdf/tx90l.xacro", {}, 6),
    ("staubli_tx90xl", "Staubli", "TX90XL", "staubli_experimental", "staubli_tx90_support/urdf/tx90xl.xacro", {}, 5),
    ("staubli_tx2_60", "Staubli", "TX2-60", "staubli_experimental", "staubli_tx2_60_support/urdf/tx2_60.xacro", {}, 4.5),
    ("staubli_tx2_60l", "Staubli", "TX2-60L", "staubli_experimental", "staubli_tx2_60_support/urdf/tx2_60l.xacro", {}, 3.7),
    ("staubli_tx2_90", "Staubli", "TX2-90", "staubli_experimental", "staubli_tx2_90_support/urdf/tx2_90.xacro", {}, 14),
    ("staubli_tx2_90l", "Staubli", "TX2-90L", "staubli_experimental", "staubli_tx2_90_support/urdf/tx2_90l.xacro", {}, 12),
    ("staubli_tx2_90xl", "Staubli", "TX2-90XL", "staubli_experimental", "staubli_tx2_90_support/urdf/tx2_90xl.xacro", {}, 7),
    ("staubli_rx160", "Staubli", "RX160", "staubli", "staubli_rx160_support/urdf/rx160.xacro", {}, 20),
    ("staubli_rx160l", "Staubli", "RX160L", "staubli", "staubli_rx160_support/urdf/rx160l.xacro", {}, 14),
    # Kawasaki (kinematics BSD; the maker's CAD meshes are not redistributed: drawn by ctrl3CAD)
    ("kawasaki_rs007n", "Kawasaki", "RS007N", "khi_robot", "khi_rs_description/urdf/rs007n.urdf.xacro", {}, 7),
    ("kawasaki_rs007l", "Kawasaki", "RS007L", "khi_robot", "khi_rs_description/urdf/rs007l.urdf.xacro", {}, 7),
    ("kawasaki_rs013n", "Kawasaki", "RS013N", "khi_robot", "khi_rs_description/urdf/rs013n.urdf.xacro", {}, 13),
    ("kawasaki_rs020n", "Kawasaki", "RS020N", "khi_robot", "khi_rs_description/urdf/rs020n.urdf.xacro", {}, 20),
    ("kawasaki_rs025n", "Kawasaki", "RS025N", "khi_robot", "khi_rs_description/urdf/rs025n.urdf.xacro", {}, 25),
    ("kawasaki_rs030n", "Kawasaki", "RS030N", "khi_robot", "khi_rs_description/urdf/rs030n.urdf.xacro", {}, 30),
    ("kawasaki_rs080n", "Kawasaki", "RS080N", "khi_robot", "khi_rs_description/urdf/rs080n.urdf.xacro", {}, 80),
]
LICENCE.update({"Universal Robots": ("BSD-3-Clause; meshes: UR Terms and Conditions for Use of Graphical Documentation", "UniversalRobots/Universal_Robots_ROS2_Description"),
                "Yaskawa": ("BSD-3-Clause", "ros-industrial/motoman"), "Staubli": ("Apache-2.0", "ros-industrial/staubli_experimental"),
                "Kawasaki": ("BSD-3-Clause (kinematics); meshes drawn by ctrl3CAD", "Kawasaki-Robotics/khi_robot")})
AXIS_NAMES = {"KUKA": "A{n}", "FANUC": "J{n}", "ABB": "axis {n}", "Universal Robots": None, "Yaskawa": "SLURBT", "Staubli": "J{n}", "Kawasaki": "JT{n}"}
UR_REACH = {"ur_ur3e": 500, "ur_ur5e": 850, "ur_ur7e": 850, "ur_ur10e": 1300, "ur_ur12e": 1300, "ur_ur15": 1300, "ur_ur16e": 900,
            "ur_ur20": 1750, "ur_ur30": 1300}  # UR gives its reach to the tool flange's edge
UR_NOTICE = ("\u00a9 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of Graphical "
             "Documentation (LICENSE-UR-Graphical-Documentation.txt).")


def fk_points(data, axes):
    """Each link's frame (4x4, mm) for the axes' values, from robot.json."""
    joints = data["joints"]
    main = [i for i, j in enumerate(joints) if "mimic" not in j]
    values = [0.0] * len(joints)
    for k, i in enumerate(main):
        values[i] = axes[k] if k < len(axes) else 0.0
    for i, j in enumerate(joints):
        if "mimic" in j:
            values[i] = j["mimic"]["offset"] + j["mimic"]["ratio"] * values[j["mimic"]["joint"]]
    frames = {0: np.eye(4)}
    for _ in range(4):
        for i, j in enumerate(joints):
            if j["parent"] not in frames or j["child"] in frames:
                continue
            T = np.eye(4)
            T[:3, :3] = rpy_matrix(*[math.radians(v) for v in j["rpy"]])
            T[:3, 3] = j["xyz"]
            M = np.eye(4)
            ax = np.array(j["axis"], dtype=float)
            ax /= np.linalg.norm(ax)
            if j["type"] == "revolute":
                a = math.radians(values[i])
                K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                M[:3, :3] = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
            else:
                M[:3, 3] = ax * values[i]
            frames[j["child"]] = frames[j["parent"]] @ T @ M
    return frames


def wrist_reach(data, axis=5):
    """The farthest the wrist point (the fifth axis' frame; for UR and Staubli the sixth, as they
    give it) gets from the first axis, mm."""
    joints = data["joints"]
    main = [i for i, j in enumerate(joints) if "mimic" not in j]
    if len(main) < 5:
        return 0.0
    j2, j3, j5 = joints[main[1]], joints[main[2]], joints[main[axis - 1]]
    best = 0.0
    for a in np.linspace(j2["low"], j2["high"], 61):
        for b in np.linspace(j3["low"], j3["high"], 61):
            ax = [0.0] * len(main)
            ax[1], ax[2] = a, b
            f = fk_points(data, ax)
            p = f[j5["child"]][:3, 3]
            best = max(best, math.hypot(p[0], p[1]))
    return best


def cylinder(p0, p1, r, n=20):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = np.linalg.norm(d)
    if L < 1e-6:
        return np.zeros((0, 3, 3))
    w = d / L
    u = np.cross(w, [1, 0, 0] if abs(w[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    v = np.cross(w, u)
    tris = []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        c0, c1 = r * (math.cos(a0) * u + math.sin(a0) * v), r * (math.cos(a1) * u + math.sin(a1) * v)
        tris += [(p0 + c0, p0 + c1, p1 + c1), (p0 + c0, p1 + c1, p1 + c0), (p0, p0 + c1, p0 + c0), (p1, p1 + c0, p1 + c1)]
    return np.array(tris)


def drawn_meshes(folder, data, payload):
    """Plain shapes for each link where the maker's meshes may not be shared: a cylinder from each
    link's frame to each of its children's joints, a housing round each joint, a base."""
    scale = max(45.0, 0.075 * data["reach"]) if data.get("reach") else max(40.0, 30.0 + 2.2 * payload ** 0.75)
    body, dark = (0.93, 0.93, 0.90), (0.25, 0.25, 0.26)
    joints = data["joints"]
    for i, link in enumerate(data["links"]):
        parts = []
        r = scale * (1.0 if i < 3 else 0.72 if i < 5 else 0.5)
        if i == 0:
            parts.append((cylinder([0, 0, 0], [0, 0, 0.35 * scale * 3], scale * 1.9, 40) / 1000.0, dark))
        for j in joints:
            if j["parent"] != i:
                continue
            end = np.array(j["xyz"], float)
            if np.linalg.norm(end) > 1:
                parts.append((cylinder([0, 0, 0], end, r) / 1000.0, body))
        # The joint's own housing: a short drum along its axis at the link's frame.
        own = [j for j in joints if j["child"] == i]
        if own:
            ax = np.array(own[0]["axis"], float)
            ax /= np.linalg.norm(ax)
            parts.append((cylinder(-ax * r * 1.1, ax * r * 1.1, r * 1.3, 32) / 1000.0, dark if i >= 4 else body))
        if i == len(data["links"]) - 1:
            parts.append((cylinder([0, 0, 0], [0, 0, 8], r * 0.8) / 1000.0, dark))
        write_stl(os.path.join(folder, link["mesh"]), [(t * 1000.0, c) for t, c in parts])


def convert_cli(robot, root, out_root):
    rid, maker, name, repo, xacro, args, payload = robot
    folder = os.path.join(out_root, rid)
    shutil.rmtree(folder, ignore_errors=True)
    cmd = [CLI, "urdf", os.path.join(root, repo, xacro), folder, "--packages", os.path.join(root, repo), "--triangles", str(TRIANGLES)]
    if repo.startswith("staubli"):
        cmd += ["--packages", os.path.join(root, "staubli"), "--packages", os.path.join(root, "staubli_experimental")]
    cmd += [f"{k}:={v}" for k, v in args.items()]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(r.stderr.strip() or r.stdout.strip())
    warnings = [l.strip()[9:] for l in r.stdout.splitlines() if l.strip().startswith("warning:")]
    data = json.load(open(os.path.join(folder, "robot.json")))
    main = [j for j in data["joints"] if "mimic" not in j]
    pattern = AXIS_NAMES.get(maker)
    passive = 0
    for k, j in enumerate(main):
        if pattern is None:
            continue
        j["name"] = pattern[k] if len(pattern) == 6 and "{" not in pattern and k < 6 else pattern.format(n=k + 1)
    for j in data["joints"]:
        if "mimic" in j:
            passive += 1
            j["name"] = "linkage " + str(passive)
    lic, src = LICENCE[maker]
    data.update({"id": rid, "maker": maker, "name": name, "payload": payload, "licence": lic,
                 "source": f"https://github.com/{src} ({xacro})",
                 "notice": (UR_NOTICE + " " if maker == "Universal Robots" else "")
                 + "Model data from its ROS description; check it against the maker's data sheet before relying on it."})
    if maker == "Kawasaki":
        data["reach"] = round(wrist_reach(data, 5))
        drawn_meshes(folder, data, payload)
        data["notice"] = ("Kinematics from Kawasaki's ROS description; the shapes are drawn by ctrl3CAD (the maker's CAD data is not "
                          "redistributed: import khi_robot's URDF for them). Check it against the data sheet.")
    data["reach"] = UR_REACH.get(rid) or round(wrist_reach(data, 6 if maker == "Staubli" else 5))
    json.dump(data, open(os.path.join(folder, "robot.json"), "w"), indent=1)
    if maker == "Universal Robots":
        shutil.copy(os.path.join(root, repo, "meshes/ur20/LICENSE.txt"), os.path.join(folder, "LICENSE-UR-Graphical-Documentation.txt"))
    recolour(folder, maker, rid)
    return data, warnings


# ---- The makers' own colours ----
# ABB: Graphite White with the red label on the lower arm (a plain red patch where the maker puts its
# logo; the logo itself is not drawn); KUKA: KUKA orange; FANUC: its yellow (CR: green, CRX: white).
WHITE, RED, KUKA_ORANGE, FANUC_YELLOW, DARK = (0.94, 0.94, 0.92), (0.88, 0.0, 0.06), (1.0, 0.42, 0.07), (0.98, 0.78, 0.0), (0.16, 0.16, 0.16)


def hsv(c):
    import colorsys
    return colorsys.rgb_to_hsv(*c)


def palette(maker, rid, c):
    h, s_, v = hsv(c)
    if rid == "abb_crb15000_5_95":
        return WHITE if v > 0.3 else (0.62, 0.63, 0.64)
    if maker == "ABB":
        if s_ > 0.8 and (h < 0.03 or h > 0.97) and v > 0.5:
            return RED  # its own red label (IRB 1200)
        if v < 0.25:
            return DARK
        return WHITE
    if maker == "KUKA":
        if v < 0.2:
            return c
        if (0.0 <= h <= 0.12 and s_ > 0.45) or rid == "kuka_kr3_r540" and v > 0.85:
            return KUKA_ORANGE
        if s_ < 0.35 and 0.35 < v < 0.7:
            return (0.22, 0.22, 0.22)  # motors and the base, dark grey
        return c
    if maker == "Yaskawa":
        if 0.55 < h < 0.72 and s_ > 0.4 and v > 0.2:
            return (0.12, 0.38, 0.78)  # Motoman blue
        return c
    if maker == "FANUC":
        if 0.1 < h < 0.18 and s_ > 0.6:
            return FANUC_YELLOW
        return c
    return c


def rgb_of(attr):
    return (((attr >> 10) & 31) / 31.0, ((attr >> 5) & 31) / 31.0, (attr & 31) / 31.0)


def label(rec):
    """A plain red plate on each flat side of a lower arm, where ABB puts its label (the logo
    itself is not drawn): two triangles each, just off the surface."""
    v = rec["v"].astype(np.float64)
    centre = v.mean(axis=1)
    nrm = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    area = np.linalg.norm(nrm, axis=1) / 2.0
    nrm = nrm / np.where(area > 0, 2 * area, 1).reshape(-1, 1)
    lo, hi = v.reshape(-1, 3).min(axis=0), v.reshape(-1, 3).max(axis=0)
    along = 2 if (hi[2] - lo[2]) >= (hi[0] - lo[0]) else 0
    across = 0 if along == 2 else 2
    length, width = hi[along] - lo[along], hi[across] - lo[across]
    out = []
    for side in (1, -1):
        band = (nrm[:, 1] * side > 0.95) & (centre[:, along] > lo[along] + 0.35 * length) & (centre[:, along] < lo[along] + 0.75 * length)
        if area[band].sum() < 0.05 * length * width:
            continue
        # The flat face with the most area there: its height, and its extent across.
        ys = np.round(centre[band, 1] * side, 0)
        weights = {}
        for y, a in zip(ys, area[band]):
            weights[y] = weights.get(y, 0.0) + a
        y0 = max(weights, key=weights.get)
        face = band & (np.abs(centre[:, 1] * side - y0) < 1.0)
        pts = v[face].reshape(-1, 3)
        c_al = np.median(pts[:, along])
        c_ac = np.median(pts[:, across])
        span_ac = np.percentile(pts[:, across], 85) - np.percentile(pts[:, across], 15)
        w2, h2 = 0.32 * span_ac, 0.11 * length
        y = side * (y0 + 0.6)
        corners = []
        for da, dc in ((-h2, -w2), (h2, -w2), (h2, w2), (-h2, w2)):
            p = [0.0, y, 0.0]
            p[along] = c_al + da
            p[across] = c_ac + dc
            corners.append(p)
        tri = [(0, 1, 2), (0, 2, 3)]
        for t in tri:
            r = np.zeros(1, dtype=rec.dtype)
            q = [corners[t[0]], corners[t[1]], corners[t[2]]]
            nn = np.cross(np.subtract(q[1], q[0]), np.subtract(q[2], q[0]))
            if nn[1] * side < 0:
                q = [q[0], q[2], q[1]]
            r["v"] = np.array(q)
            r["n"] = [0, side, 0]
            r["a"] = rgb555(RED)
            out.append(r)
    return np.concatenate(out) if out else np.zeros(0, dtype=rec.dtype)


def recolour(folder, maker, rid):
    """The links' colours to the maker's, and ABB's red label on the lower arm's sides."""
    data = json.load(open(os.path.join(folder, "robot.json")))
    for i, link in enumerate(data["links"]):
        path = os.path.join(folder, link["mesh"])
        b = bytearray(open(path, "rb").read())
        n = struct.unpack("<I", b[80:84])[0]
        rec = np.frombuffer(bytes(b[84:84 + 50 * n]), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])).copy()
        cache = {}
        for k in range(n):
            a = int(rec["a"][k])
            if a not in cache:
                cache[a] = rgb555(palette(maker, rid, rgb_of(a)))
            rec["a"][k] = cache[a]
        if maker == "ABB" and rid != "abb_crb15000_5_95" and i == 2 and not any(rgb_of(int(x)) == rgb_of(rgb555(RED)) for x in rec["a"]):
            rec = np.concatenate([rec, label(rec)])
            n = len(rec)
            b[80:84] = struct.pack("<I", n)
            b = b[:84]
            b += bytearray(50 * n)
        b[84:84 + 50 * n] = rec.tobytes()
        open(path, "wb").write(bytes(b))


def main():
    if sys.argv[1] == "--recolour":
        out = sys.argv[2]
        for r in ROBOTS:
            if os.path.isdir(os.path.join(out, r[0])):
                recolour(os.path.join(out, r[0]), r[1], r[0])
        return
    src, out = sys.argv[1], sys.argv[2]
    only = set(sys.argv[3:])
    if os.path.exists(os.path.join(out, "index.json")):
        index = json.load(open(os.path.join(out, "index.json")))
    else:
        index = []
    done = {e["id"] for e in index}
    for r in ROBOTS_CLI:
        if only and r[0] not in only:
            continue
        try:
            data, warnings = convert_cli(r, src, out)
        except Exception as e:  # noqa: BLE001
            print("FAILED", r[0], type(e).__name__, e)
            continue
        tris = sum(l.get("triangles", 0) for l in data["links"])
        print(f"{r[0]:26s} {len(data['joints'])} joints, reach {data['reach']} mm", ("; " + "; ".join(warnings)) if warnings else "")
        entry = {k: data[k] for k in ("id", "maker", "name", "payload", "reach", "licence")}
        index = [e for e in index if e["id"] != r[0]] + [entry]
    if only and all(o.split("_")[0] in ("ur", "yaskawa", "staubli", "kawasaki") for o in only) or os.environ.get("CTRL3D_ONLY_CLI"):
        order = [x[0] for x in ROBOTS] + [x[0] for x in ROBOTS_CLI]
        index.sort(key=lambda e: order.index(e["id"]) if e["id"] in order else 999)
        json.dump(index, open(os.path.join(out, "index.json"), "w"), indent=1)
        write_qrc(out)
        return
    index = [e for e in index if e["id"] not in {x[0] for x in ROBOTS}]
    packages = packages_in(src)
    index = []
    for r in ROBOTS:
        if only and r[0] not in only:
            continue
        try:
            data, warnings, cell = convert(r, packages, out)
        except Exception as e:  # noqa: BLE001
            print("FAILED", r[0], type(e).__name__, e)
            continue
        recolour(os.path.join(out, r[0]), r[1], r[0])
        tris = sum(l["triangles"] for l in data["links"])
        print(f"{r[0]:26s} {len(data['joints'])} joints, {tris:6d} triangles of {cell}", ("; " + "; ".join(warnings)) if warnings else "")
        index.append({k: data[k] for k in ("id", "maker", "name", "payload", "reach", "licence")})
    order = [x[0] for x in ROBOTS] + [x[0] for x in ROBOTS_CLI]
    index.sort(key=lambda e: order.index(e["id"]) if e["id"] in order else 999)
    if not only:
        json.dump(index, open(os.path.join(out, "index.json"), "w"), indent=1)
        write_qrc(out)


def write_qrc(out):
    """robots.qrc beside the library folder: every file under the prefix /robots."""
    lines = ["<!DOCTYPE RCC>", "<RCC version=\"1.0\">", "  <qresource prefix=\"/robots\">"]
    for dirpath, _, files in sorted(os.walk(out)):
        for f in sorted(files):
            rel = os.path.relpath(os.path.join(dirpath, f), out).replace(os.sep, "/")
            lines.append(f"    <file alias=\"{rel}\">robots/{rel}</file>")
    lines += ["  </qresource>", "</RCC>", ""]
    open(os.path.join(os.path.dirname(os.path.abspath(out)), "robots.qrc"), "w").write("\n".join(lines))


if __name__ == "__main__":
    main()
