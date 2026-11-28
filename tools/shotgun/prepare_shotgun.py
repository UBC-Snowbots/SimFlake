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


def write_obj(src, dst):
    """Copy the OBJ; polygons of more than 4 sides (the muzzle and stock caps) become a fan round an
    added centre vertex: Unity's importer drops them as "self-intersecting"."""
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
                idx = [[int(x) if x else 0 for x in q.split("/")] + [0, 0] for q in p[1:]]
                cv = np.mean([v[i[0] - 1] for i in idx], 0)
                fo.write("v %.6f %.6f %.6f\n" % tuple(cv)); v.append(list(cv))
                ref = [len(v), 0, 0]
                if idx[0][1]:
                    ct = np.mean([vt[i[1] - 1] for i in idx], 0)
                    fo.write("vt %.6f %.6f\n" % tuple(ct)); vt.append(list(ct)); ref[1] = len(vt)
                if idx[0][2]:
                    cn = np.mean([vn[i[2] - 1] for i in idx], 0)
                    cn = cn / max(np.linalg.norm(cn), 1e-9)
                    fo.write("vn %.4f %.4f %.4f\n" % tuple(cn)); vn.append(list(cn)); ref[2] = len(vn)
                fmt = lambda i: "/".join([str(i[0]), str(i[1]) if i[1] else "", str(i[2]) if i[2] else ""]).rstrip("/")
                for k in range(len(idx)):
                    a, b = idx[k], idx[(k + 1) % len(idx)]
                    fo.write("f %s %s %s\n" % (fmt(ref), fmt(a), fmt(b)))
                continue
            fo.write(line)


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
    main(sys.argv[1], sys.argv[2])
