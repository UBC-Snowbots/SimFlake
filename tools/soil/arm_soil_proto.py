#!/usr/bin/env python3
"""Reference prototype of the rules in claude/arm-soil-plan.md: how a tool (gripper finger, prop) moves soil in a height grid.
Plain numpy, no Unity. Not used by the sim: it is here to port from and to check the C# version against (same cases, same numbers).

  python3 tools/soil/arm_soil_proto.py                 # the table of cases
  python3 tools/soil/arm_soil_proto.py --pics <dir>    # + pictures of a drag and a pickup (needs matplotlib)

Per step, for every tool: (1) points of the tool's volume -> per cell its coverage c (0..1) and mean underside y; (2) a cell may hold at
most cap = c y + (1 - c) L (L = the highest free cell next to it), what is over that is cut; (3) the cut soil goes to the free cells round the
tool, ahead of its motion (or outward when it goes straight down), part of it is compacted if that depth is reached for the first time;
(4) slopes steeper than the angle of repose slump; soil may flow into a tool's cell only up to its cap.
Then how hard the soil can push back (bearing, drag): see Bearing and drag.
The C# port is Scripts/Soil/ToolSoil.cs; Editor/ToolRig.cs runs the same cases. Change both together.
"""
import argparse, math
import numpy as np

DT = 0.005
FLOW = 0.4       # share of what is too steep that slides in one pass (stable below 0.5: a cell has two neighbours along an axis)
SAND = dict(kc=0.99e3, kphi=1528e3, n=1.1, crust=0, c=1040, phi=30, rho=1550, intact=33, spoil=33, comp=0.35)       # Mdrs_WashSand
HARD = dict(kc=20e3, kphi=20000e3, n=0.9, crust=60e3, c=4000, phi=33, rho=1650, intact=55, spoil=37, comp=0.7)     # Mdrs_Hardpack
CLAY = dict(kc=2e3, kphi=800e3, n=0.8, crust=12e3, c=3000, phi=24, rho=1200, intact=62, spoil=37, comp=0.75)        # Mdrs_BentoniteCrust


def lattice(sx, sy, sz, d=0.003):
    """Points filling a box, spacing ~d; origin = middle of its bottom face (the fingertip)."""
    f = lambda L: (np.arange(max(1, round(L / d))) + .5) * L / max(1, round(L / d)) - L / 2
    X, Y, Z = np.meshgrid(f(sx), f(sy) + sy / 2, f(sz), indexing='ij')
    return np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)


def turn(axis, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return {'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), 'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]),
            'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])}[axis]


def dilate(m):
    r = m.copy(); r[1:] |= m[:-1]; r[:-1] |= m[1:]; r[:, 1:] |= m[:, :-1]; r[:, :-1] |= m[:, 1:]
    return r


class Soil:
    def __init__(s, g, cell=0.01, size=0.8, sub=2, settle=3e-4, passes=12):
        s.g, s.c, s.n, s.sub, s.settle, s.passes = g, cell, 2 * int(size / cell / 2), sub, settle, passes
        s.h = np.zeros((s.n, s.n)); s.floor = np.zeros((s.n, s.n)); s.mark = np.zeros((s.n, s.n), bool); s.compacted = 0.0; s.ran = []

    def cover(s, P):
        m = s.n * s.sub; q = s.c / s.sub
        ix = np.floor(P[:, 0] / q).astype(int) + m // 2; iz = np.floor(P[:, 2] / q).astype(int) + m // 2
        low = np.full((m, m), np.inf); np.minimum.at(low, (ix, iz), P[:, 1]); hit = np.isfinite(low)
        r = lambda a: a.reshape(s.n, s.sub, s.n, s.sub).transpose(0, 2, 1, 3).reshape(s.n, s.n, -1)
        lo, h = r(low), r(hit)
        return h.mean(2), np.where(h, lo, 0).sum(2) / np.maximum(h.sum(2), 1)

    def volume_error(s):
        """cm3 gained (+) or lost (-) so far, compaction accounted for."""
        return (s.h.sum() * s.c ** 2 + s.compacted) * 1e6

    def step(s, tools):
        """tools: [(points, velocity)]. Returns per tool a dict: level round it and ahead of it, the floor there, its lowest point, its cells."""
        tools = [(*s.cover(P), np.asarray(v, float)) for P, v in tools]
        ceil = np.full((s.n, s.n), np.inf); out = []; anyt = np.zeros((s.n, s.n), bool)
        for c, y, v in tools: anyt |= (c > 0) & (y < s.h + 1e-4)
        for c, y, v in tools:
            m = (c > 0) & (y < s.h + 1e-4)
            if not m.any(): out.append(None); continue
            ring = dilate(dilate(m)) & ~anyt
            H = s.h[ring].mean() if ring.any() else s.h[m].mean()
            # the free part of a cell stands as high as the free cells next to it (with the mean level instead, soil churned at the tool's front)
            free = np.where(ring, s.h, -np.inf); pad = np.pad(free, 1, constant_values=-np.inf)
            L = np.max([pad[2:, 1:-1], pad[:-2, 1:-1], pad[1:-1, 2:], pad[1:-1, :-2]], 0); L = np.where(np.isfinite(L), L, y)          # none: a gap between tools smaller than a cell holds nothing
            cap = c * y + (1 - c) * np.maximum(L, y); ceil[m] = np.minimum(ceil[m], cap[m])
            cut = np.where(m, np.maximum(0, s.h - cap), 0)
            sp = np.linalg.norm(v) + 1e-9; down = max(0, -v[1]) / sp; vh = np.array([v[0], v[2]])
            ri = np.argwhere(ring); cen = np.argwhere(m).mean(0); ahead = H; F = np.minimum(s.floor, s.h)[ring].mean() if ring.any() else 0; aheadF = F; open_ = 1.0
            if np.linalg.norm(vh) > 1e-4 and len(ri):
                u = vh / np.linalg.norm(vh); w = np.maximum(0, ((ri - cen) * u).sum(1) / np.linalg.norm(ri - cen, axis=1)) ** 2
                # how much of its front is behind another tool: look one cell ahead from each of its cells, deep ones count more
                q = np.argwhere(m); o = np.clip(q + np.rint(u).astype(int), 0, s.n - 1); front = ~m[o[:, 0], o[:, 1]]; dz = np.maximum(0, H - y[m]) * front
                open_ = (dz * ~anyt[o[:, 0], o[:, 1]]).sum() / max(dz.sum(), 1e-9)
                if w.sum() > 1e-6: ahead = (s.h[ring] * w).sum() / w.sum(); aheadF = (np.minimum(s.floor, s.h)[ring] * w).sum() / w.sum()
            out.append(dict(level=H, floor=F, ahead=ahead, ahead_floor=aheadF, low=y[m].min(), c=c[m], y=y[m], cells=np.argwhere(m), open=open_))
            if cut.sum() <= 0 or not len(ri): continue
            new = s.h - cut; fresh = np.maximum(0, np.minimum(s.floor, s.h) - new)        # depth reached for the first time
            k = s.g['comp'] * down * fresh; s.compacted += k.sum() * s.c ** 2
            s.h = new; s.floor = np.minimum(s.floor, s.h); give = cut - k; s.mark |= m
            ci = np.argwhere(cut > 1e-9); d = (ri[None] - ci[:, None]).astype(float); r = np.linalg.norm(d, axis=2) + 1e-9
            rad = ci - cen; rad = rad / (np.linalg.norm(rad, axis=1, keepdims=True) + 1e-9)
            D = vh[None] / sp + rad * down; dn = np.linalg.norm(D, axis=1, keepdims=True); D = np.where(dn > 1e-6, D / np.maximum(dn, 1e-9), 0)
            w = (np.maximum(0, (d / r[..., None] * D[:, None]).sum(2)) ** 2 + 0.02) / r ** 2; w /= w.sum(1, keepdims=True)
            s.h[ring] += (w * give[ci[:, 0], ci[:, 1]][:, None]).sum(0); s.mark[ring] = True
        s.slump(ceil)
        return out

    def slump(s, ceil):
        ti, ts = (math.tan(math.radians(s.g[k])) * s.c for k in ('intact', 'spoil'))
        for p in range(s.passes):
            most = 0.0
            for ax in (0, 1):
                a, b = s.h, np.roll(s.h, -1, ax); fa, fb = s.floor, np.roll(s.floor, -1, ax)
                ok = s.mark | np.roll(s.mark, -1, ax)
                if ax == 0: ok[-1] = False
                else: ok[:, -1] = False
                df = a - b; hi, f = np.maximum(a, b), np.where(df > 0, fa, fb)
                loose = hi - f > 1e-4                                   # the higher cell has loose soil on top: the spoil's angle
                md = np.where(loose, ts, ti)
                q = np.where(ok & (np.abs(df) > md), FLOW * (np.abs(df) - md), 0)
                q = np.where(loose, np.minimum(q, hi - f), q) * np.sign(df)
                room = np.maximum(0, ceil - s.h); q = np.where(q > 0, np.minimum(q, np.roll(room, -1, ax)), -np.minimum(-q, room))
                s.h = a - q + np.roll(q, 1, ax); s.floor = np.minimum(s.floor, s.h)
                ch = np.abs(q) > 1e-6; s.mark |= ch | np.roll(ch, 1, ax); most = max(most, np.abs(q).max())
            if most < s.settle: break
        s.ran.append(p + 1)


LOOSE = dict(kc=0.99e3, kphi=1528e3, n=1.1, c=1040)      # dug-up soil of any kind, as loose sand


class Forces:
    """What the soil can hold against a tool. Keeps what depends on the tool's past: the level it went in at, and the smoothed depth ahead."""
    def __init__(s, g, cell): s.g, s.cell, s.ref, s.z, s.loose = g, cell, None, None, None

    def update(s, r, P, v, d, sub):
        """r: from Soil.step; P: the tool's points, d apart; v: its velocity. -> bearing, drag (N)"""
        g = s.g; moved = math.hypot(v[0], v[2]) * DT
        # The footprint's two sides, exactly, from the points under the surface: covered sub-cells overstate a thin finger by up to 40 %.
        Q = P[P[:, 1] < r['level']][:, [0, 2]]; side = lambda e: np.ptp(Q @ e) + d if len(Q) else d
        q = r['cells'] - np.average(r['cells'], axis=0, weights=r['c']); C = (q * r['c'][:, None]).T @ q
        a = 0.5 * math.atan2(2 * C[0, 1], C[0, 0] - C[1, 1]); s1, s2 = side(np.array([math.cos(a), math.sin(a)])), side(np.array([-math.sin(a), math.cos(a)]))
        more = s.cell / sub - d; covered = r['c'].sum() * s.cell ** 2; full = (s1 + more) * (s2 + more)      # what a full rectangle covers, on average
        area = s1 * s2 * min(1, covered / full); b = min(s1, s2)
        if moved > 1e-7: s.w = side(np.array([-v[2], v[0]]) / math.hypot(v[0], v[2]))
        w = getattr(s, 'w', max(s1, s2))
        # Bearing: depth under the level the soil had before this tool raised a rim round itself. The memory fades as the tool moves on.
        s.ref = r['level'] if s.ref is None else min(r['level'], s.ref + (r['level'] - s.ref) * min(1, moved / 0.03))
        k, n = g['kc'] / max(b, .01) + g['kphi'], g['n']; kl = LOOSE['kc'] / max(b, .01) + LOOSE['kphi']
        loose = lambda z: np.minimum(kl * np.maximum(z, 0) ** LOOSE['n'], k * np.maximum(z, 0) ** n)
        F = min(r['floor'], s.ref); unbroken = min(1, max(0, 1 + min(F, 0) / 0.003))         # (the undisturbed surface is at 0 here)
        zl = (loose(s.ref - F) / k) ** (1 / n)                  # the loose layer on top, as a depth of intact soil that presses the same
        zc = (g['crust'] / k) ** (1 / n) * unbroken             # the crust likewise (as under the wheels)
        p = np.where(r['y'] >= F, loose(s.ref - r['y']), k * (np.maximum(F - r['y'], 0) + zl + zc) ** n)
        bearing = (r['c'] * p).sum() / r['c'].sum() * area; s.area = area
        # Drag: passive earth pressure over the depth ahead, a wedge up to 3x as wide as the tool (ESTIMATE); loose soil has little cohesion.
        z, l = max(0, r['ahead'] - r['low']), max(0, r['ahead'] - r['ahead_floor']); f = DT / 0.04
        s.z, s.loose, s.open = (z, l, r['open']) if s.z is None else (s.z + (z - s.z) * f, s.loose + (l - s.loose) * f, s.open + (r['open'] - s.open) * f)
        z, l = s.z, min(s.z, s.loose); Kp = math.tan(math.radians(45 + g['phi'] / 2)) ** 2
        drag = s.open * w * (1 + min(z / w, 2)) * (.5 * g['rho'] * 9.81 * z * z * Kp + 2 * math.sqrt(Kp) * (min(g['c'], LOOSE['c']) * l + g['c'] * (z - l)))
        return bearing, drag


FINGER = (0.0145, 0.08, 0.055)      # one closed finger's thickness, some length, width (m)


def case_drag(name, g, cell=0.01, speed=0.05, depth=0.05, tilt=0, yaw=0, sub=2, lat=0.003):
    s = Soil(g, cell, sub=sub); L = lattice(*FINGER, lat) @ turn('z', tilt).T @ turn('y', yaw).T; p = np.array([-.15, .02, 0.]); rec, snaps = [], []
    fo = Forces(g, cell)
    def go(v, T):
        nonlocal p
        v = np.array(v, float)
        for _ in range(int(round(T / DT))):
            p = p + v * DT; r = s.step([(L + p, v)])[0]
            if r: rec.append((r['ahead'], *fo.update(r, L + p, v, lat, sub)))
        snaps.append(s.h.copy())
    go((0, -.05, 0), (.02 + depth) / .05); push = rec[-1][1]; a = len(rec); go((speed, 0, 0), .2 / speed); b = len(rec); go((0, .05, 0), (.05 + depth) / .05); go((0, 0, 0), .5)
    r = np.array(rec)[a + (b - a) // 2:b]
    print(f"{name:34s} {s.volume_error():+8.4f} {s.compacted * 1e6:7.1f} {push:7.0f} {r[:, 0].mean() * 1e3:8.0f} {r[:, 2].mean():7.0f} {r[:, 2].std():5.1f} {np.abs(np.diff(r[:, 2])).max():6.1f} "
          f"{-s.h.min() * 1e3:7.1f} {s.h.max() * 1e3:5.1f} {np.mean(s.ran):6.1f}")
    return snaps


def case_pair(name, g, depth=0.05):
    """Both fingers, closed, pushed in and dragged the way they close: the second one is in the first one's shadow."""
    s = Soil(g); L = lattice(*FINGER); p = np.array([-.1, .02, 0.]); fo = [Forces(g, .01), Forces(g, .01)]; rec = []
    for v, T in (((0, -.05, 0), (.02 + depth) / .05), ((.05, 0, 0), 4)):
        for _ in range(int(round(T / DT))):
            p = p + np.array(v) * DT; P = [L + p + np.array([k * FINGER[0] / 2, 0, 0]) for k in (-1, 1)]
            res = s.step([(q, v) for q in P]); rec.append([sum(x) for x in zip(*(f.update(r, q, v, .003, 2) for f, r, q in zip(fo, res, P) if r))] or [0, 0])
        if v[1]: push = rec[-1][0]; a = len(rec)
    r = np.array(rec[a:])[len(rec[a:]) // 2:]
    print(f"{name:34s} {s.volume_error():+8.4f} {s.compacted * 1e6:7.1f} {push:7.0f} {'':8s} {r[:, 1].mean():7.0f} {r[:, 1].std():5.1f} {np.abs(np.diff(r[:, 1])).max():6.1f} {-s.h.min() * 1e3:7.1f} {s.h.max() * 1e3:5.1f} {np.mean(s.ran):6.1f}")


def case_pickup(g):
    """Two fingers, 80 mm open, tips 25 mm in, close on a 17 mm bar lying on the sand and lift it."""
    s = Soil(g); F, B = lattice(*FINGER), lattice(.017, .017, .18); snaps = []
    def run(T, g0, g1, y0, y1, b0, b1):
        n = int(T / DT)
        for i in range(n):
            u = (i + 1) / n; gap, y, by = g0 + (g1 - g0) * u, y0 + (y1 - y0) * u, b0 + (b1 - b0) * u
            t = [(F + np.array([k * (gap / 2 + FINGER[0] / 2), y, 0]), np.array([k * (g1 - g0) / 2 / T, (y1 - y0) / T, 0])) for k in (-1, 1)]
            s.step(t + [(B + np.array([0, by, 0]), np.array([0, (b1 - b0) / T, 0]))])
        snaps.append(s.h.copy())
    run(.5, .08, .08, .03, -.025, -.003, -.003); run(1.2, .08, .017, -.025, -.025, -.003, -.003); run(1.5, .017, .017, -.025, .1, -.003, .122)
    run(.5, .017, .017, .1, .1, .122, .122)
    print(f"pickup of a bar: volume error {s.volume_error():+.4f} cm3, dent left {-s.h.min() * 1e3:.0f} mm deep, rim {s.h.max() * 1e3:.0f} mm high")
    return snaps


def pictures(path, rows):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    f, a = plt.subplots(len(rows), 3, figsize=(12, 3.2 * len(rows)))
    for j, (name, snaps) in enumerate(rows):
        for k, h in enumerate(snaps[:2] + snaps[-1:]):
            im = a[j, k].imshow(h.T * 1e3, origin='lower', cmap='terrain', vmin=-50, vmax=50); a[j, k].set_title(name + [': in', ': moved', ': lifted out'][k]); f.colorbar(im, ax=a[j, k])
    f.tight_layout(); f.savefig(path, dpi=70)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--pics'); o = ap.parse_args()
    print(f"{'finger dragged 20 cm, 5 cm deep':34s} {'vol cm3':>8s} {'compact':>7s} {'push N':>7s} {'heap mm':>8s} {'drag N':>7s} {'sd':>5s} {'jump':>6s} {'dent mm':>7s} {'top':>5s} {'passes':>6s}")
    a = case_drag('sand, 1 cm cells (High)', SAND)
    case_drag('sand, 5 mm cells (Ultra)', SAND, cell=.005, lat=.002); case_drag('sand, 1.5 cm cells (Medium)', SAND, cell=.015, sub=3); case_drag('sand, 2.5 cm cells (Low)', SAND, cell=.025, sub=4)
    case_drag('sand, 0.3 m/s', SAND, speed=.3); case_drag('sand, 2 cm deep', SAND, depth=.02); case_drag('sand, finger leaning 25 deg', SAND, tilt=25); case_drag('sand, turned 30 deg', SAND, yaw=30)
    case_drag('bentonite, 2.5 cm deep', CLAY, depth=.025)
    case_drag('hardpack, 8 mm deep', HARD, depth=.008)
    case_pair('sand, both fingers closed', SAND)
    b = case_pickup(SAND)
    if o.pics: import os; os.makedirs(o.pics, exist_ok=True); pictures(os.path.join(o.pics, 'arm_soil_proto.png'), [('drag', a), ('pickup', b)])
