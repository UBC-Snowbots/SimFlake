#!/usr/bin/env python3
"""Rock pick hammer (RockPickHammer.cs): mass properties and vibration modes from its shape.

The shape tables below are copies of the ones in rover_sim/Assets/Scripts/Props/Hammer/RockPickHammer.cs
(mm; superellipse sections |u/a|^n + |v/b|^n = 1). If you change the shape there, change it here, rerun, and paste
the printed mode table into RockPickHammer.DefaultModes.

Model: the hammer is a T of beams (the handle along y, the head along x through the eye), Euler-Bernoulli elements with the
section properties of each superellipse section, steel throughout, the TPR grip as extra mass (no stiffness):
  - in-plane modes (in the x-y plane that holds the handle and the head): planar frame elements (axial + bending);
  - out-of-plane modes (along z, the hammer's thickness): grillage elements (bending + Saint-Venant torsion).
Free-free (a hammer lying loose). Decay per mode from loss factors (estimates, below). For each mode it prints the
displacement where the hammer gets hit (head, steel shank, grip), normalised so the largest is 1, and the radiation
efficiency of a thin bar of the head's size at that frequency (small bars radiate low frequencies poorly).

  python3 tools/props/hammer_modes.py
"""
import math
import numpy as np
from scipy.linalg import eigh

STEEL_E, STEEL_G, STEEL_RHO = 205e9, 80e9, 7850.0
GRIP_RHO = 1150.0   # TPR / rubber over-mould, kg/m^3

# ---- shape (mm), keep in sync with RockPickHammer.cs ---------------------------------------------------------------
# head along x through the eye: (x, half-height h (along y), half-thickness t (along z), centre y, exponent n)
HEAD = [(-55.0, 11.0, 10.0, 286.0, 5.0), (-53.5, 12.5, 11.5, 286.0, 5.0), (-30.0, 12.5, 11.5, 286.0, 5.0),
        (-12.0, 13.5, 11.5, 286.0, 5.0), (12.0, 13.5, 11.5, 286.0, 5.0), (25.0, 12.5, 10.5, 285.5, 4.5),
        (50.0, 10.0, 8.5, 284.0, 4.0), (75.0, 7.5, 6.0, 282.0, 3.5), (100.0, 4.2, 3.4, 279.5, 3.0),
        (112.0, 1.6, 1.3, 278.0, 2.5), (115.0, 0.25, 0.25, 277.5, 2.0)]
# steel inside the grip (tang) and the exposed shank + neck flaring into the head: (y, half-width a (x), half-depth b (z), n)
TANG = [(0.0, 6.5, 3.5, 3.0), (135.0, 6.5, 3.5, 3.0)]
SHANK = [(135.0, 8.5, 5.0, 2.6), (200.0, 8.5, 5.0, 2.6), (235.0, 9.5, 6.0, 2.8), (255.0, 12.0, 8.0, 3.0),
         (266.0, 15.5, 10.0, 3.5), (272.5, 18.0, 11.5, 4.0)]
GRIP = [(0.0, 14.5, 10.5, 2.2), (2.5, 17.0, 12.5, 2.2), (10.0, 16.5, 12.0, 2.2), (28.0, 15.0, 11.0, 2.2),
        (70.0, 16.0, 11.5, 2.2), (108.0, 14.5, 10.5, 2.2), (126.0, 12.5, 9.0, 2.2), (135.0, 10.5, 7.5, 2.2)]

# ---- loss factors (estimates) ------------------------------------------------------------------------------------------
ETA_STEEL = 2e-4      # one-piece forged steel (no joints)
ETA_CONTACT = 4e-3    # lying on / bouncing off the ground: energy leaks into what it touches
ETA_GRIP = 0.06       # TPR over-mould: x the share of the mode's kinetic energy in the grip region


def interp(table, s):
    """Section at s (linear between rows), returns the row's remaining fields."""
    for i in range(len(table) - 1):
        s0, s1 = table[i][0], table[i + 1][0]
        if s0 <= s <= s1:
            f = 0 if s1 == s0 else (s - s0) / (s1 - s0)
            return tuple(table[i][k] + f * (table[i + 1][k] - table[i][k]) for k in range(1, len(table[i])))
    raise ValueError(s)


def section(a, b, n, m=200):
    """Superellipse |u/a|^n + |v/b|^n <= 1 (m): area, int u^2 dA, int v^2 dA."""
    u = (np.arange(m) + 0.5) / m * 2 - 1
    U, V = np.meshgrid(u * a, u * b, indexing="ij")
    inside = (np.abs(U / a) ** n + np.abs(V / b) ** n) <= 1
    dA = (2 * a / m) * (2 * b / m)
    return inside.sum() * dA, (U ** 2 * inside).sum() * dA, (V ** 2 * inside).sum() * dA


def torsion_J(A, Iu, Iv):
    """Saint-Venant torsion constant of a compact section: A^4 / (4 pi^2 Ip) (exact for an ellipse)."""
    return A ** 4 / (4 * math.pi ** 2 * (Iu + Iv))


def mass_properties():
    """Rigid-body mass, centre of mass (mm) by slicing each solid."""
    m = 0.0; mx = np.zeros(3)
    def solid(table, axis, rho, ds=0.25, minus=None):
        nonlocal m, mx
        s = table[0][0]
        while s < table[-1][0]:
            sm = s + ds / 2
            row = interp(table, sm)
            if axis == "y":
                a, b, n = row
                A = section(a * 1e-3, b * 1e-3, n, 60)[0]
                if minus is not None:
                    ta, tb, tn = interp(minus, sm); A -= section(ta * 1e-3, tb * 1e-3, tn, 60)[0]
                c = np.array([0, sm, 0])
            else:
                h, t, yc, n = row
                A = section(h * 1e-3, t * 1e-3, n, 60)[0]
                c = np.array([sm, yc, 0])
            dm = rho * A * ds * 1e-3
            m += dm; mx += dm * c
            s += ds
    solid(HEAD, "x", STEEL_RHO); solid(TANG, "y", STEEL_RHO); solid(SHANK, "y", STEEL_RHO)
    solid(GRIP, "y", GRIP_RHO, minus=TANG)
    return m, mx / m


# ---- finite elements ---------------------------------------------------------------------------------------------------
def build():
    nodes, elems = [], []   # nodes (x, y) mm; elems (i, j, props)
    def node(p):
        for k, q in enumerate(nodes):
            if abs(q[0] - p[0]) < 1e-6 and abs(q[1] - p[1]) < 1e-6: return k
        nodes.append(p); return len(nodes) - 1

    def handle_props(y):
        if y < 135.0:
            a, b, n = interp(TANG, y); ga, gb, gn = interp(GRIP, y)
            A, Ix, Iz = section(a * 1e-3, b * 1e-3, n)
            gA, gIx, gIz = section(ga * 1e-3, gb * 1e-3, gn)
            extra_m, extra_Ip = GRIP_RHO * (gA - A), GRIP_RHO * (gIx + gIz - Ix - Iz)
            grip = True
        else:
            a, b, n = interp(SHANK, y)
            A, Ix, Iz = section(a * 1e-3, b * 1e-3, n)
            extra_m = extra_Ip = 0.0; grip = False
        # handle along y: in-plane bending moves along x (int x^2), out of plane along z (int z^2)
        return dict(A=A, I_in=Ix, I_out=Iz, J=torsion_J(A, Ix, Iz), Ip=Ix + Iz, mA=STEEL_RHO * A + extra_m,
                    mIp=STEEL_RHO * (Ix + Iz) + extra_Ip, grip=grip, region="grip" if grip else "shank")

    def head_props(x):
        h, t, yc, n = interp(HEAD, x)
        A, Iy, Iz = section(h * 1e-3, t * 1e-3, n)
        return dict(A=A, I_in=Iy, I_out=Iz, J=torsion_J(A, Iy, Iz), Ip=Iy + Iz, mA=STEEL_RHO * A, mIp=STEEL_RHO * (Iy + Iz),
                    grip=False, region="head")

    ys = np.linspace(0, 272.5, 46)
    for y0, y1 in zip(ys[:-1], ys[1:]):
        elems.append((node((0.0, y0)), node((0.0, y1)), handle_props(0.5 * (y0 + y1))))
    # inside the head, from the neck to the head's centre line: stiff, its mass is already in the head
    eye = head_props(0.0); eye = dict(eye, mA=1e-6, mIp=1e-12, region="head")
    elems.append((node((0.0, 272.5)), node((0.0, 286.0)), eye))
    xs = sorted(set(list(np.linspace(-55, 0, 12)) + list(np.linspace(0, 115, 24))))
    for x0, x1 in zip(xs[:-1], xs[1:]):
        p0 = (x0, interp(HEAD, x0)[2]); p1 = (x1, interp(HEAD, x1)[2])
        if abs(x0) < 1e-9: p0 = (0.0, 286.0)
        if abs(x1) < 1e-9: p1 = (0.0, 286.0)
        elems.append((node(p0), node(p1), head_props(0.5 * (x0 + x1))))
    return np.array(nodes), elems


def assemble(nodes, elems, plane):
    nd = len(nodes); K = np.zeros((3 * nd, 3 * nd)); M = np.zeros_like(K)
    for i, j, p in elems:
        d = (nodes[j] - nodes[i]) * 1e-3; L = float(np.hypot(*d)); c, s = d / L
        mA = p["mA"]
        if plane == "in":
            # local dofs u1 v1 r1 u2 v2 r2 (axial, transverse, rotation about z)
            EA, EI = STEEL_E * p["A"], STEEL_E * p["I_in"]
            k = np.zeros((6, 6)); m = np.zeros((6, 6))
            for a_, b_, v in [(0, 0, 1), (0, 3, -1), (3, 3, 1)]:
                k[a_, b_] = k[b_, a_] = v * EA / L
                m[a_, b_] = m[b_, a_] = (2 if a_ == b_ else 1) * mA * L / 6
            kb = EI / L ** 3 * np.array([[12, 6 * L, -12, 6 * L], [6 * L, 4 * L * L, -6 * L, 2 * L * L], [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L * L, -6 * L, 4 * L * L]])
            mb = mA * L / 420 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L * L, 13 * L, -3 * L * L], [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L * L, -22 * L, 4 * L * L]])
            idx = [1, 2, 4, 5]
            for a_ in range(4):
                for b_ in range(4):
                    k[idx[a_], idx[b_]] += kb[a_, b_]; m[idx[a_], idx[b_]] += mb[a_, b_]
            R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
        else:
            # local dofs w1 t1 s1 w2 t2 s2 (out-of-plane deflection, twist about the element, slope dw/dx')
            EI, GJ = STEEL_E * p["I_out"], STEEL_G * p["J"]
            k = np.zeros((6, 6)); m = np.zeros((6, 6))
            kb = EI / L ** 3 * np.array([[12, 6 * L, -12, 6 * L], [6 * L, 4 * L * L, -6 * L, 2 * L * L], [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L * L, -6 * L, 4 * L * L]])
            mb = mA * L / 420 * np.array([[156, 22 * L, 54, -13 * L], [22 * L, 4 * L * L, 13 * L, -3 * L * L], [54, 13 * L, 156, -22 * L], [-13 * L, -3 * L * L, -22 * L, 4 * L * L]])
            idx = [0, 2, 3, 5]
            for a_ in range(4):
                for b_ in range(4):
                    k[idx[a_], idx[b_]] += kb[a_, b_]; m[idx[a_], idx[b_]] += mb[a_, b_]
            for a_, b_, v in [(1, 1, 1), (1, 4, -1), (4, 4, 1)]:
                k[a_, b_] = k[b_, a_] = v * GJ / L
                m[a_, b_] = m[b_, a_] = (2 if a_ == b_ else 1) * p["mIp"] * L / 6
            # global dofs per node: w, rx, ry. twist = R.e, slope = -R.y' = rx sin - ry cos
            R = np.array([[1, 0, 0], [0, c, s], [0, s, -c]])
        T = np.zeros((6, 6)); T[:3, :3] = R; T[3:, 3:] = R
        kg = T.T @ k @ T; mg = T.T @ m @ T
        dofs = [3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2]
        for a_ in range(6):
            for b_ in range(6):
                K[dofs[a_], dofs[b_]] += kg[a_, b_]; M[dofs[a_], dofs[b_]] += mg[a_, b_]
    return K, M


def radiation_efficiency(f, a=0.012):
    """Thin bar of radius ~a (m): sigma ~ (ka)^2 / (1 + (ka)^2) (dipole-like below ka = 1)."""
    ka = 2 * math.pi * f / 343.0 * a
    return ka * ka / (1 + ka * ka)


def main():
    m, cm = mass_properties()
    print(f"mass {m:.4f} kg, centre of mass x {cm[0]:.1f} y {cm[1]:.1f} mm (butt = y 0, head top = y 299.5)")
    nodes, elems = build()
    region_nodes = {"head": set(), "shank": set(), "grip": set()}
    for i, j, p in elems:
        region_nodes[p["region"]].update([i, j])
    # lumped node masses (half of each adjoining element) and the nodes of the grip
    node_mass = np.zeros(len(nodes))
    for i, j, p in elems:
        L = float(np.hypot(*((nodes[j] - nodes[i]) * 1e-3)))
        node_mass[i] += p["mA"] * L / 2; node_mass[j] += p["mA"] * L / 2
    grip_idx = sorted(region_nodes["grip"] - region_nodes["shank"])
    rows = []
    for plane in ("in", "out"):
        K, M = assemble(nodes, elems, plane)
        w2, V = eigh(K, M)
        for k in range(len(w2)):
            if w2[k] <= 0 or math.sqrt(w2[k]) / (2 * math.pi) < 50: continue   # rigid-body modes
            f = math.sqrt(w2[k]) / (2 * math.pi)
            if f > 16000: break
            v = V[:, k]
            # translational displacement magnitude per node (mass-normalised mode)
            if plane == "in": disp = np.hypot(v[0::3], v[1::3])
            else: disp = np.abs(v[0::3])
            amp = {r: float(np.sqrt(np.mean(disp[list(ns)] ** 2))) for r, ns in region_nodes.items()}
            # kinetic energy share of the grip region, from lumped translational node masses
            share = float((node_mass * disp ** 2)[grip_idx].sum() / (node_mass * disp ** 2).sum())
            eta = ETA_STEEL + ETA_CONTACT + ETA_GRIP * share
            tau = 2 / (2 * math.pi * f * eta)
            rows.append((f, plane, amp, share, tau))
    rows.sort()
    print(f"{'Hz':>7} {'plane':>5} {'decay ms':>8} {'grip KE':>7} {'head':>6} {'shank':>6} {'grip':>6} {'sigma':>6}")
    out = []
    for f, plane, amp, share, tau in rows[:10]:
        mx = max(amp.values())
        a = {r: v / mx for r, v in amp.items()}
        out.append((f, tau, a))
        print(f"{f:7.0f} {plane:>5} {tau * 1e3:8.1f} {share:7.2f} {a['head']:6.2f} {a['shank']:6.2f} {a['grip']:6.2f} {radiation_efficiency(f):6.3f}")
    print("\n// RockPickHammer.DefaultModes (hz, decay ms, head, shank, grip): tools/props/hammer_modes.py")
    for f, tau, a in out:
        print(f"new Mode({f:.0f}f, {tau * 1e3:.1f}f, {a['head']:.2f}f, {a['shank']:.2f}f, {a['grip']:.2f}f),")


if __name__ == "__main__":
    main()
