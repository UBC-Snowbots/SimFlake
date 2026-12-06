#!/usr/bin/env python3
"""Turn the OpenGameArt "Double Barrel Shotgun" (Jean PFP, CC0, https://opengameart.org/content/double-barrel-shotgun)
into what Unity's Standard shader wants. Usage:

    python3 -s tools/shotgun/prepare_shotgun.py <unzipped Shotgun dir> rover_sim/Assets/ThirdParty/OpenGameArt/DoubleBarrelShotgun

The pack has a low-poly OBJ (~4.5k triangles; the 22k "high" version is only in a .blend) and 2048 maps baked in
Blender: D (diffuse, nearly black: baked with little light), R (roughness), G (glossy colour), AO. Written:
  doubleBarrel.obj (+ .mtl)        the mesh, big polygons triangulated; the .mtl only names the two materials
  Shotgun_Wood_Albedo.png          D brightened to a walnut stock (for the OBJ's "Wood" faces)
  Shotgun_Steel_Albedo.png         bright nickel steel with the gloss map's wear (for its "_Metal" faces)
  Shotgun_*_MetallicSmoothness.png R = metallic (0 / 1), A = smoothness from the roughness map
  Shotgun_Occlusion.png            the AO map
Empty texels are filled from their neighbours (no dark seams at UV edges with mipmaps).

    python3 -s tools/shotgun/prepare_shotgun.py --repair rover_sim/Assets/ThirdParty/OpenGameArt/DoubleBarrelShotgun/doubleBarrel.obj

repairs an OBJ written by an older version of this script in place (see repair: it scrambled the receiver and stock).

    python3 -s tools/shotgun/prepare_shotgun.py --groups rover_sim/Assets/ThirdParty/OpenGameArt/DoubleBarrelShotgun/doubleBarrel.obj

names the OBJ's three objects as groups in place (write_obj does it too): Unity's importer ignores "o" and puts everything
in one mesh "default", but makes a child per "g". ShotgunItem hinges the "Barrels" child (barrels + forend) on the pin to
break the gun open; "Frame" is the action, stock and guard, "Triggers" the two triggers.
"""
import os
import shutil
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter


def load(path):
    return np.asarray(Image.open(path).convert("RGBA")).astype(np.float32) / 255.0


def metal_mask(obj_path, size):
    vt, mat, polys = [], None, []
    for line in open(obj_path):
        p = line.split()
        if not p:
            continue
        if p[0] == "vt":
            vt.append((float(p[1]), float(p[2])))
        elif p[0] == "usemtl":
            mat = p[1]
        elif p[0] == "f":
            idx = [int(q.split("/")[1]) - 1 for q in p[1:] if "/" in q and q.split("/")[1]]
            polys.append((mat, idx))
    img = Image.new("L", (size, size), 0)
    d = ImageDraw.Draw(img)
    for mat, idx in polys:
        if len(idx) < 3:
            continue
        pts = [(vt[i][0] * size, (1 - vt[i][1]) * size) for i in idx]
        d.polygon(pts, fill=255 if mat == "_Metal" else 128)
    return np.asarray(img)


def dilate(rgba, filled, steps=24):
    """Grow the filled area outwards so mipmaps don't pull in the empty background."""
    out = rgba.copy()
    f = filled.copy()
    for _ in range(steps):
        acc = np.zeros_like(out)
        cnt = np.zeros(f.shape, np.float32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            sf = np.roll(np.roll(f, dy, 0), dx, 1)
            acc += np.roll(np.roll(out, dy, 0), dx, 1) * sf[..., None]
            cnt += sf
        grow = (~f) & (cnt > 0)
        out[grow] = acc[grow] / cnt[grow][:, None]
        f = f | grow
    out[~f] = out[filled].mean(0)
    return out


def triangulate(pts):
    """Ear clipping of one planar polygon (n x 3 points, in order). Returns index triples with the polygon's winding.
    A fan (from a corner or the centre) folds triangles back over each other on concave outlines: the receiver's
    side plates are concave, and the folded triangles looked like shards of wood and steel."""
    pts = np.asarray(pts, float)
    n = np.zeros(3)
    for k in range(len(pts)):
        n += np.cross(pts[k], pts[(k + 1) % len(pts)])   # Newell: the polygon winds counter-clockwise about n
    n /= max(np.linalg.norm(n), 1e-12)
    u = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0]); u /= np.linalg.norm(u)
    w = np.cross(n, u)
    p2 = [(float(np.dot(q, u)), float(np.dot(q, w))) for q in pts]
    cross = lambda a, b, c: (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    idx, tris = list(range(len(pts))), []
    while len(idx) > 3:
        for k in range(len(idx)):
            a, b, c = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            if cross(p2[a], p2[b], p2[c]) <= 1e-12:
                continue   # reflex corner
            if any(cross(p2[a], p2[b], p2[o]) >= 0 and cross(p2[b], p2[c], p2[o]) >= 0 and cross(p2[c], p2[a], p2[o]) >= 0
                   for o in idx if o not in (a, b, c)):
                continue   # another corner inside
            tris.append((a, b, c)); idx.pop(k)
            break
        else:
            tris += [(idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1)]   # degenerate: give up, fan the rest
            return tris
    tris.append(tuple(idx))
    return tris


def repair(path):
    """Fix an OBJ written by the old write_obj in place. It fanned each big polygon round a centre vertex that it
    wrote into the middle of the vertex list ("v" right after a face), but kept the source's indices in every later
    face: from the first fan on, faces pointed at the wrong vertices (15 off for the hinge and the whole receiver and
    stock, which became long triangles from the butt to the barrels). Here the centres (and their vt/vn) are taken
    out again, which puts every index back on its source vertex, and each fan becomes its ear-clipped polygon."""
    lines = open(path).read().split("\n")
    out, v, centres, fixed = [], [], {}, 0
    n_v = 0                 # "v" lines seen so far, centres included (what a centre's index meant)
    prev = ""
    i = 0
    while i < len(lines):
        line = lines[i]
        p = line.split()
        if p and p[0] == "v" and prev.startswith("f "):
            # a centre: skip it and its vt / vn, then turn the faces fanned round it back into one polygon
            n_v += 1
            c = n_v
            i += 1
            while i < len(lines) and lines[i].split()[:1] in (["vt"], ["vn"]):
                i += 1
            corners = []
            while i < len(lines) and lines[i].startswith("f ") and int(lines[i].split()[1].split("/")[0]) == c:
                corners.append(lines[i].split()[2]); i += 1
            P = [v[int(q.split("/")[0]) - 1] for q in corners]
            out += ["f " + " ".join(corners[k] for k in t) for t in triangulate(P)]
            centres[c] = len(corners); fixed += 1
            prev = out[-1]
            continue
        if p and p[0] == "v":
            n_v += 1
            v.append([float(x) for x in p[1:4]])
        out.append(line)
        if line.strip():
            prev = line
        i += 1
    open(path, "w").write("\n".join(out))
    print(f"took out {fixed} fan centres, re-triangulated their polygons")


# the pack's objects -> group names (ShotgunItem finds "Barrels" by name)
GROUPS = {"Cylinder": "Barrels", "Cylinder.007_Cylinder.008": "Triggers", "Circle.004_Circle.001": "Frame"}


def add_groups(path):
    """Put a "g <name>" line (GROUPS) after each "o" line of an OBJ, in place; running it again changes nothing."""
    lines = open(path).read().split("\n")
    out, added = [], 0
    for i, line in enumerate(lines):
        if line.startswith("g "):
            continue
        out.append(line)
        if line.startswith("o "):
            name = line[2:].strip()
            out.append("g " + GROUPS.get(name, name))
            added += 1
    open(path, "w").write("\n".join(out))
    print(f"named {added} groups: {', '.join(GROUPS.values())}")


def write_obj(src, dst):
    """Copy the OBJ; polygons of more than 4 sides (the muzzle and stock caps) are ear-clipped into triangles:
    Unity's importer drops them as "self-intersecting"."""
    v, vt, vn = [], [], []
    with open(src) as fi, open(dst, "w") as fo:
        for line in fi:
            p = line.split()
            if not p:
                pass
            elif p[0] == "v":
                v.append([float(x) for x in p[1:4]])
            elif p[0] == "vt":
                vt.append([float(x) for x in p[1:3]])
            elif p[0] == "vn":
                vn.append([float(x) for x in p[1:4]])
            elif p[0] == "f" and len(p) > 5:
                corners = p[1:]
                P = [v[int(q.split("/")[0]) - 1] for q in corners]
                for t in triangulate(P):
                    fo.write("f %s\n" % " ".join(corners[k] for k in t))
                continue
            fo.write(line)
    add_groups(dst)


def main(src, dst):
    os.makedirs(dst, exist_ok=True)
    D = load(os.path.join(src, "doubleBarrelD.png"))
    R = load(os.path.join(src, "doubleBarrelR.png"))
    G = load(os.path.join(src, "doubleBarrelG.png"))
    AO = load(os.path.join(src, "doubleBarrelAO.png"))
    n = D.shape[0]
    mask = metal_mask(os.path.join(src, "doubleBarrel.obj"), n)
    metal = mask > 200
    wood = (mask > 60) & ~metal
    filled = mask > 0

    rough = R[..., 0]
    # Two materials (the OBJ's "Wood" and "_Metal" faces; their UV islands overlap in places, so one shared map with a
    # metal mask would put wood on metal): each gets its own albedo and metallic-smoothness map over the whole sheet.
    # walnut: the baked diffuse keeps the grain; scale it so the mean lands on a mid walnut brown (sRGB ~ 120, 62, 32)
    target = np.array([0.47, 0.24, 0.12])
    gain = target / np.maximum(D[..., :3][wood].mean(0), 1e-3)
    wood_alb = np.clip(D[..., :3] * gain, 0, 1)
    dark = wood_alb.mean(-1) < 0.08   # a few faces were baked black: plain walnut there, shaded by the AO
    wood_alb[dark] = target[None, :] * 0.8 * (0.6 + 0.4 * AO[..., 0][dark][:, None])
    # nickel steel with wear from the gloss map
    g = G[..., :3].mean(-1)
    gn = np.clip((g - np.percentile(g[metal], 2)) / max(np.percentile(g[metal], 98) - np.percentile(g[metal], 2), 1e-3), 0, 1)
    steel_alb = np.array([0.70, 0.70, 0.72])[None, None, :] * (0.8 + 0.25 * gn[..., None])

    def ms(metallic, smooth):
        a = np.zeros((n, n, 4), np.float32)
        a[..., :3] = metallic
        a[..., 3] = smooth
        return a

    ao = np.repeat(AO[..., :1], 3, -1)

    def save(name, arr, mode):
        arr = dilate(arr, filled)
        Image.fromarray((np.clip(arr, 0, 1) * 255 + 0.5).astype(np.uint8), mode).save(os.path.join(dst, name), optimize=True)

    save("Shotgun_Wood_Albedo.png", wood_alb, "RGB")
    save("Shotgun_Wood_MetallicSmoothness.png", ms(0.0, np.clip(0.85 - rough, 0, 1)), "RGBA")
    save("Shotgun_Steel_Albedo.png", steel_alb, "RGB")
    save("Shotgun_Steel_MetallicSmoothness.png", ms(1.0, np.clip(1.15 - rough, 0, 1)), "RGBA")
    save("Shotgun_Occlusion.png", ao, "RGB")
    for old in ("Shotgun_Albedo.png", "Shotgun_MetallicSmoothness.png"):
        for f in (old, old + ".meta"):
            if os.path.exists(os.path.join(dst, f)):
                os.remove(os.path.join(dst, f))
    write_obj(os.path.join(src, "doubleBarrel.obj"), os.path.join(dst, "doubleBarrel.obj"))
    # without a .mtl Unity merges all faces into one submesh; the materials themselves come from ShotgunSetup (remap by name)
    with open(os.path.join(dst, "doubleBarrel.mtl"), "w") as f:
        f.write("# Only the names matter: Unity's ShotgunSetup remaps them to Shotgun_Wood / Shotgun_Steel\n"
                "newmtl Wood\nKd 0.47 0.24 0.12\n\nnewmtl _Metal\nKd 0.7 0.7 0.72\n")
    print(f"metal faces cover {metal.mean():.3f}, wood {wood.mean():.3f} of the sheet; wood gain {gain.round(2)}")


if __name__ == "__main__":
    if sys.argv[1] == "--repair":
        repair(sys.argv[2])
    elif sys.argv[1] == "--groups":
        add_groups(sys.argv[2])
    else:
        main(sys.argv[1], sys.argv[2])
