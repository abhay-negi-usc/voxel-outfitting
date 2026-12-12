"""Platform layouts: Super Mega Bot base + deck + 2 Sunrise cabinets + marine battery + inverter +
2 OAK-D + 2 iiwa 14 mounts, as parametric families.

World frame: origin on the floor under the base centre, +X forward, +Y left, +Z up. Metres, kg.
Geometry is concept-level (envelopes), mass figures are approximate.

Sources / assumptions (approximate):
  Super Mega Bot (Inspector Bots): 33 x 33 x 16 in overall (838 x 838 x 406 mm), 17 in wheelbase,
    16 in tyres, 5.5 in ground clearance, 240 lb with four batteries (109 kg), 250 lb payload (113 kg).
    Track (wheel centre to centre) assumed 26.5 in (673 mm) from the 33 in width and ~6.5 in tyres.
  KUKA Sunrise Cabinet: 500 (D) x 483 (W) x 190 (H) mm, 23 kg, AC 110-230 V, 2 x 16 A slow fuse.
  Marine deep-cycle battery: Group 31 AGM 12 V ~105 Ah, ~330 x 173 x 240 mm, ~28 kg.
  Inverter: 12 V DC -> 120 V AC pure sine, 2-3 kW class, ~420 x 220 x 110 mm, ~6 kg.
  OAK-D (Pro): ~97 x 30 x 23 mm.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import kin

# ---- base
BASE_L = BASE_W = 0.838
BASE_H = 0.406
WHEELBASE, TRACK = 0.432, 0.673
TYRE_R, TYRE_W = 0.203, 0.165
CHASSIS_W = 0.46
DECK_Z0, DECK_Z = 0.420, 0.440          # adapter deck underside / top
SUPPORT_X, SUPPORT_Y = WHEELBASE / 2, TRACK / 2
M_BASE = 109.0
PAYLOAD_RATING = 113.0

# ---- components (x, y, z sizes)
CAB = (0.500, 0.483, 0.190)
M_CAB = 23.0
BATT = (0.330, 0.173, 0.240)
M_BATT = 28.0
INV = (0.420, 0.110, 0.220)             # stood on its side
M_INV = 6.0
CPU = (0.300, 0.200, 0.100)             # compute + switch + E-stop relay + DC/AC distribution
M_CPU = 4.0
M_DECK = 12.0                           # 40x40 extrusion grid + 3 mm Al skin
M_MISC = 5.0                            # cabling, E-stop, fasteners
M_OAK = 0.3                             # each, with mount
EXTR = 1.6                              # kg/m, 40x40 heavy / 45x45 extrusion
EXTR2 = 2.9                             # kg/m, 80x40
PLATE = 27.0                            # kg/m^2 per 10 mm aluminium plate
M_ADAPTER = 3.0                         # arm mount adapter plate, each

C = dict(chassis="#2f3337", tyre="#171717", rim="#8a8f94", deck="#c3c8cd", extr="#a3aab0",
         cab="#d5d9dc", cabface="#3d4349", batt="#1f4e79", inv="#5d6d7e", cpu="#34495e",
         oak="#2b2b2b", plate="#7f8c8d", arm="#f1f1f1", joint="#b2b8bd", grip="#3b3d42", cam="#6d6f73",
         estop="#e3120b")


@dataclass
class Part:
    name: str
    kind: str                   # 'box' | 'cyl'
    color: str
    c: np.ndarray = None        # box centre
    R: np.ndarray = None        # box rotation (columns = box axes in world)
    h: np.ndarray = None        # box half extents
    p0: np.ndarray = None       # cylinder ends
    p1: np.ndarray = None
    r: float = 0.0
    mass: float = 0.0
    collide: bool = True
    group: str = "platform"

    def com(self):
        return self.c if self.kind == "box" else 0.5 * (self.p0 + self.p1)

    def obb(self):
        if self.kind == "box":
            return self.c, self.R, self.h
        ax = self.p1 - self.p0
        L = np.linalg.norm(ax)
        z = ax / L
        x = np.cross(z, [0, 0, 1.0]) if abs(z[2]) < 0.95 else np.cross(z, [1.0, 0, 0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return 0.5 * (self.p0 + self.p1), np.stack([x, y, z], 1), np.array([self.r, self.r, L / 2])

    def corners(self):
        c, R, h = self.obb()
        s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], float)
        return c + (s * h) @ R.T


def box(name, lo, hi, color, mass=0.0, collide=True, group="platform"):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return Part(name, "box", color, c=(lo + hi) / 2, R=np.eye(3), h=(hi - lo) / 2, mass=mass,
                collide=collide, group=group)


def obox(name, c, R, size, color, mass=0.0, collide=True, group="platform"):
    return Part(name, "box", color, c=np.asarray(c, float), R=np.asarray(R, float),
                h=np.asarray(size, float) / 2, mass=mass, collide=collide, group=group)


def cyl(name, p0, p1, r, color, mass=0.0, collide=True, group="platform"):
    return Part(name, "cyl", color, p0=np.asarray(p0, float), p1=np.asarray(p1, float), r=r,
                mass=mass, collide=collide, group=group)


def beam(name, p0, p1, w, color=C["extr"], kgm=EXTR, collide=True):
    """Extrusion between two points (square section w), mass from length."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    L = np.linalg.norm(p1 - p0)
    z = (p1 - p0) / L
    x = np.cross(z, [0, 0, 1.0]) if abs(z[2]) < 0.95 else np.cross(z, [1.0, 0, 0])
    x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z], 1)
    return obox(name, (p0 + p1) / 2, R, (w, w, L), color, mass=kgm * L, collide=collide)


def obb_overlap(a, b, tol=0.0):
    """Separating-axis test for two OBBs (c, R, h). True if they overlap by more than tol."""
    ca, Ra, ha = a
    cb, Rb, hb = b
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            c = np.cross(Ra[:, i], Rb[:, j])
            if np.linalg.norm(c) > 1e-6:
                axes.append(c / np.linalg.norm(c))
    d = cb - ca
    for ax in axes:
        ra = np.sum(ha * np.abs(Ra.T @ ax))
        rb = np.sum(hb * np.abs(Rb.T @ ax))
        if abs(d @ ax) > ra + rb - tol:
            return False
    return True


def frame_from_axis(z, hint=(1.0, 0, 0)):
    """Mount rotation: local Z = arm axis A1; local X = world 'hint' (forward) projected, so the
    A1 joint-limit gap (q1 = +-180) faces away from the work."""
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(hint, float) - np.dot(hint, z) * z
    if np.linalg.norm(x) < 1e-6:
        x = np.array([0, 0, -1.0]) - np.dot([0, 0, -1.0], z) * z
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z], 1)


@dataclass
class Design:
    key: str
    family: str
    name: str
    params: dict
    mounts: list                # [(R, t)] left, right
    parts: list = field(default_factory=list)
    notes: list = field(default_factory=list)

    # ---- derived
    def obstacles(self):
        return [p.obb() for p in self.parts if p.collide]

    def fixed_mass(self):
        """Total mass and first moment of everything except the moving arm links."""
        m = M_BASE
        mp = M_BASE * np.array([0, 0, 0.22])
        for p in self.parts:
            m += p.mass
            mp = mp + p.mass * p.com()
        for R, t in self.mounts:
            m += kin.M_FIXED
            mp = mp + kin.M_FIXED * (t + 0.18 * R[:, 2])
        return m, mp

    def payload_mass(self):
        m, _ = self.fixed_mass()
        moving = 2 * (kin.MASS - kin.M_FIXED + kin.M_TOOL)
        return m - M_BASE + moving

    def interferences(self):
        """Arm base columns vs. every part they are not bolted to (and vs. each other)."""
        bad = []
        cols = [p for p in self.parts if p.name.endswith("iiwa base")]
        attach = ("adapter plate", "pedestal", "shoulder brace", "shoulder block", "hanger", "forward beam")
        for col in cols:
            lab = col.name[0]
            for p in self.parts:
                if p is col or p.group in ("detail",) or p.name.startswith("SMB") or p.kind == "cyl" and p.name in ("tyre", "rim"):
                    continue
                if (p.name.startswith(lab + " ") and any(k in p.name for k in attach)) or p.name == "shoulder block":
                    continue
                if p.name.startswith(("L ", "R ")) and "adapter" in p.name:
                    continue
                if obb_overlap(col.obb(), p.obb(), tol=0.003):
                    bad.append((col.name, p.name))
        return bad

    def structure_mass(self):
        return sum(p.mass for p in self.parts if p.group == "structure")


# ------------------------------------------------------------------ common parts
def base_parts():
    P = []
    P.append(box("SMB chassis", (-0.419, -CHASSIS_W / 2, 0.14), (0.419, CHASSIS_W / 2, 0.38), C["chassis"],
                 collide=False, group="base"))
    for sx in (-1, 1):
        for sy in (-1, 1):
            c = np.array([sx * SUPPORT_X, sy * SUPPORT_Y, TYRE_R])
            P.append(cyl("tyre", c - [0, TYRE_W / 2, 0], c + [0, TYRE_W / 2, 0], TYRE_R, C["tyre"],
                         collide=False, group="base"))
            P.append(cyl("rim", c - [0, sy * 0.09, 0], c + [0, sy * 0.088, 0], 0.09, C["rim"],
                         collide=False, group="base"))
    # one conservative collision block for chassis + tyres + deck
    P.append(box("base envelope", (-0.42, -0.42, 0.0), (0.42, 0.42, DECK_Z), C["deck"], collide=True,
                 group="hidden"))
    P.append(box("adapter deck", (-0.419, -0.419, DECK_Z0), (0.419, 0.419, DECK_Z), C["deck"],
                 mass=M_DECK, collide=False, group="structure"))
    # OAK-D front + rear on the chassis end faces, just under the deck lip
    P.append(box("OAK-D front", (0.425, -0.049, 0.315), (0.448, 0.049, 0.345), C["oak"], mass=M_OAK,
                 collide=False, group="sensor"))
    P.append(box("OAK-D rear", (-0.448, -0.049, 0.315), (-0.425, 0.049, 0.345), C["oak"], mass=M_OAK,
                 collide=False, group="sensor"))
    P.append(box("cabling & E-stop", (-0.05, -0.05, DECK_Z), (0.05, 0.05, DECK_Z + 0.001), C["deck"],
                 mass=M_MISC, collide=False, group="hidden"))
    return P


def cabinet_stack(x0, x1, z0=DECK_Z, y0=0.0):
    """Two Sunrise cabinets stacked flat, 20 mm apart (fans front/rear stay clear)."""
    assert abs((x1 - x0) - CAB[0]) < 1e-6
    P = []
    for i in range(2):
        za = z0 + i * (CAB[2] + 0.02)
        P.append(box(f"Sunrise cabinet {i + 1}", (x0, y0 - CAB[1] / 2, za), (x1, y0 + CAB[1] / 2, za + CAB[2]),
                     C["cab"], mass=M_CAB, group="cabinet"))
        P.append(box("cabinet face", (x1, y0 - CAB[1] / 2 + 0.02, za + 0.02), (x1 + 0.004, y0 + CAB[1] / 2 - 0.02,
                     za + CAB[2] - 0.02), C["cabface"], collide=False, group="detail"))
    return P, z0 + 2 * CAB[2] + 0.02


def power_parts(batt_x=(-0.41, -0.08), inv_x=(-0.41, 0.01)):
    """Battery in the rear-left strip beside the cabinets, inverter (on its side) rear-right."""
    P = [box("marine battery", (batt_x[0], 0.418 - BATT[1], DECK_Z), (batt_x[1], 0.418, DECK_Z + BATT[2]),
             C["batt"], mass=M_BATT, group="power"),
         box("inverter", (inv_x[0], -0.418, DECK_Z), (inv_x[1], -0.418 + INV[1], DECK_Z + INV[2]),
             C["inv"], mass=M_INV, group="power")]
    return P


def arm_base_parts(R, t, label):
    """Fixed iiwa base column (mount face to just under A2) + adapter plate: obstacles for the
    other arm and for the arm's own forearm/wrist/gripper."""
    z = R[:, 2]
    return [cyl(f"{label} adapter plate", t - 0.02 * z, t, 0.13, C["plate"], mass=M_ADAPTER,
                group="structure"),
            cyl(f"{label} iiwa base", t, t + 0.27 * z, 0.095, C["arm"], collide=True, group="armbase")]


# ------------------------------------------------------------------ families
def deck_design(key, x_m=0.26, y_m=0.24, h_p=0.30, alpha=0.0, beta=0.0, name=None):
    """A / B: arms on pedestals at the front corners of the deck; A1 axis tilted forward from
    vertical by alpha (90 = pointing straight ahead), then yawed outward by beta (negative = toe-in). Cabinets stacked flat at the rear; battery/inverter beside them."""
    a, b = np.deg2rad(alpha), np.deg2rad(beta)
    parts = base_parts()
    cp, ztop = cabinet_stack(-0.419, 0.081)
    parts += cp + power_parts()
    parts.append(box("compute / network", (-0.35, -0.10, ztop), (-0.05, 0.10, ztop + CPU[2]), C["cpu"],
                     mass=M_CPU, group="power"))
    mounts = []
    for s, lab in ((1, "L"), (-1, "R")):
        z = np.array([np.sin(a) * np.cos(b), s * np.sin(a) * np.sin(b), np.cos(a)])   # tilt fwd, then yaw out
        tilt = np.arccos(np.clip(z[2], -1, 1))
        hp = max(h_p, 0.11 * np.sin(tilt) + 0.02)
        t = np.array([x_m, s * y_m, DECK_Z + hp])
        R = frame_from_axis(z)
        mounts.append((R, t))
        # pedestal: box column under the mount (+ wedge implied by the tilted adapter plate)
        if hp > 0.03:
            top = DECK_Z + hp - 0.06 * max(np.cos(a) * np.cos(b), 0.3)
            parts.append(box(f"{lab} pedestal", (x_m - 0.09, s * y_m - 0.09, DECK_Z), (x_m + 0.09, s * y_m + 0.09, top),
                             C["extr"], mass=4 * EXTR * (top - DECK_Z) + 2.0, group="structure"))
        parts += arm_base_parts(R, t, lab)
    nm = name or ("Upright deck pair" if alpha < 1 and beta < 1 else "Forward-tilted deck pair")
    return Design(key, "deck", nm, dict(x_m=x_m, y_m=y_m, h_p=h_p, alpha=alpha, beta=beta), mounts, parts)


def torso_design(key, H=1.15, elev=0.0, yaw=0.0, x_c=0.05, w_s=0.11, name=None):
    """C / D: a central torso (cabinet stack + mast) with a shoulder block at height H; each arm's
    A1 axis points out of the block at elevation `elev` (deg, + up) and yawed `yaw` deg forward."""
    e, y = np.deg2rad(elev), np.deg2rad(yaw)
    parts = base_parts()
    cp, ztop = cabinet_stack(x_c - 0.25, x_c + 0.25)
    parts += cp
    # battery/inverter in the side strips, as far back as they go
    parts += power_parts()
    blk_c = np.array([x_c, 0.0, H])
    hs = w_s
    # mast: two 80x40 uprights from the cabinet top to the shoulder block + top plate
    mast_top = H - hs * 0.9
    for sx in (-1, 1):
        parts.append(beam(f"mast {sx}", (x_c + sx * 0.06, 0, ztop), (x_c + sx * 0.06, 0, max(mast_top, ztop + 0.05)),
                          0.06, kgm=EXTR2))
    parts.append(box("compute / network", (x_c - 0.24, -0.23, ztop), (x_c - 0.10, 0.23, ztop + CPU[2]), C["cpu"],
                     mass=M_CPU, group="power"))
    parts.append(obox("shoulder block", blk_c, np.eye(3), (0.16, 2 * hs, 2 * hs * 0.9), C["plate"],
                      mass=PLATE * 0.6 * (0.16 * 2 * hs * 4) + 2.0, group="structure"))
    mounts = []
    for s, lab in ((1, "L"), (-1, "R")):
        z = np.array([np.sin(y) * np.cos(e), s * np.cos(y) * np.cos(e), np.sin(e)])
        # mount face on the surface of the shoulder block along the axis
        t = blk_c + hs * z / max(np.abs(z[1]), np.abs(z[2]), 0.5) * np.array([1, 1, 0.9])
        R = frame_from_axis(z)
        mounts.append((R, t))
        parts += arm_base_parts(R, t, lab)
        parts.append(beam(f"{lab} shoulder brace", blk_c, t - 0.02 * z, 0.06, color=C["plate"], kgm=EXTR2))
    if name is None:
        name = "V-torso (shoulders up-out)" if elev >= 25 else "Lateral torso (humanoid shoulders)"
    return Design(key, "torso", name, dict(H=H, elev=elev, yaw=yaw, x_c=x_c, w_s=w_s), mounts, parts)


def inverted_design(key, H=1.65, x_m=0.30, y_m=0.26, eps=15.0, beta=0.0, name=None):
    """E: arms hang from an overhead bridge (A1 pointing down, tilted forward by eps, splayed by beta).
    Two uprights just in front of the cabinet stack carry a cross-beam and two forward beams."""
    ee, b = np.deg2rad(eps), np.deg2rad(beta)
    parts = base_parts()
    cp, ztop = cabinet_stack(-0.419, 0.081)
    parts += cp + power_parts()
    parts.append(box("compute / network", (-0.35, -0.10, ztop), (-0.05, 0.10, ztop + CPU[2]), C["cpu"],
                     mass=M_CPU, group="power"))
    xu, yu = 0.12, 0.37
    ztb = H + 0.09
    for s in (1, -1):
        parts.append(beam("upright", (xu, s * yu, DECK_Z), (xu, s * yu, ztb + 0.04), 0.08, kgm=EXTR2))
    parts.append(beam("cross beam", (xu, -yu - 0.04, ztb), (xu, yu + 0.04, ztb), 0.08, kgm=EXTR2))
    mounts = []
    for s, lab in ((1, "L"), (-1, "R")):
        z = np.array([np.sin(ee), s * np.sin(b) * np.cos(ee), -np.cos(b) * np.cos(ee)])
        t = np.array([x_m, s * y_m, H])
        R = frame_from_axis(z)
        mounts.append((R, t))
        x_end = max(x_m + 0.1, xu + 0.05)
        parts.append(beam(f"{lab} forward beam", (xu - 0.04, s * y_m, ztb), (x_end, s * y_m, ztb), 0.08, kgm=EXTR2))
        parts.append(box(f"{lab} hanger", (x_m - 0.08, s * y_m - 0.08, H + 0.01), (x_m + 0.08, s * y_m + 0.08, ztb - 0.04),
                         C["plate"], mass=3.0, group="structure"))
        parts += arm_base_parts(R, t, lab)
    # diagonal braces upright -> deck front to stiffen the cantilever (visual + mass)
    for s in (1, -1):
        parts.append(beam("brace", (xu, s * yu, DECK_Z + 0.35), (xu - 0.30, s * yu, DECK_Z + 0.02), 0.04,
                          collide=False))
    return Design(key, "inverted", name or "Inverted overhead bridge",
                  dict(H=H, x_m=x_m, y_m=y_m, eps=eps, beta=beta), mounts, parts)


FAMILIES = {"deck": deck_design, "torso": torso_design, "inverted": inverted_design}


def make(family: str, key: str, **kw) -> Design:
    d = FAMILIES[family](key, **kw)
    # tag structure masses that were created via beam()/plates
    for p in d.parts:
        if p.group == "platform":
            p.group = "structure"
    return d
