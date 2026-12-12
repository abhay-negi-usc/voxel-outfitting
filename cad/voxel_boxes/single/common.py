"""Shared geometry, load cases and checks for the single-voxel box study (B-series).

WALL: the voxel faces form a vertical wall (voxel_panels.wall): world up = face +X, gravity along
face -X, robot in front (+Z). A box on a face is a cantilever off the wall: its weight acts in the
face plane (-X, shear into the pins/hooks) with a constant moment m·g·e (CoM e ~150 mm out from the
face) that peels the TOP (+X) fasteners while the bottom edge bears on the face. wall_check() sizes
for that (static 1 g and 3 g along gravity) plus a 1 g pull straight off the wall.

A B-series box fills one lattice site on top of one exposed voxel face (face frame of
voxel_panels.voxel: +Z out). Its floor is a panel-study skin (2 mm 5052 with the same FDM
feet), so every panel interface can be reused under it. The box is 302 x 302 mm (= panel
SIDE) and tops out at Z = 300, 8 mm below the next lattice site. Only the top (lid) is
guaranteed to be reachable in a dense lattice, so every robot feature sits in a lid recess.
"""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Pos, Shape

from voxel_panels.common import C_SHEET, C_TAG, Part, SIDE, Z_SHEET_TOP, grasp_handle, tag_decal
from voxel_panels.snapfit import frame_bar_capacity
from voxel_panels.voxel import BORES, BORE_OFFSET, DIAMOND_IN, PITCH, STRUT_IN, STRUT_OUT

BOX_TOP = 300.0                 # front (lid) outer face; the next lattice site starts at PITCH = 308.25
WALL_T = 1.5                    # 1.5 mm 5052 walls and lid
RECESS_DEPTH = 60.0
Z_RECESS_FLOOR = BOX_TOP - RECESS_DEPTH      # top of the recess floor plate = handle base z0
Z_BAY_FLOOR = 24.0                            # false floor over the base mechanism
C_BOX = "#b7c6d6"

# ---- payload bay ------------------------------------------------------------------------
# The interior is payload space (experiments): the largest clean axis-aligned rectangular cavity
# between the walls, in front of the back interface layer and behind the lid. Mechanism may only
# live in the back layer and in thin wall channels; grasp features sit OUTSIDE the front face.
X_IN = SIDE / 2 - WALL_T                 # inner wall face (|x|, |y|)
Z_LID_IN = BOX_TOP - WALL_T
SITE_L = PITCH ** 3 / 1e6               # lattice-site envelope, litres
C_BAY = "#7fd18b"


# ---- front features and stacking --------------------------------------------------------
# Every robot-grasped feature is the shared grasp key (voxel_panels.common: 31 x 31 x 12 mm, gripped by
# peg-lock fingertips: form-closed by pegs in sockets). To stack (boxes front-to-back at one lattice
# pitch, or a second lattice layer in front) the box AND its front features must stay inside the
# lattice site: front face at SITE_FRONT minus the protrusion of whatever stands on it.
from voxel_panels.common import KEY_H as _KEY_H, TAB_H as _TAB_H, TAB_Z0 as _TAB_Z0   # noqa: E402

SITE_FRONT = PITCH - 0.25
KEY_PROTRUSION = _KEY_H                                   # 12 mm grasp key
TAB_PROTRUSION = (_TAB_Z0 - Z_SHEET_TOP) + _TAB_H         # 16 mm squeeze-tab unit (key faces)


def front_top(protrusion: float) -> float:
    """Front-face Z that keeps the box plus its front features inside one lattice pitch."""
    return SITE_FRONT - protrusion


def make_bay(z0: float, channels: dict | None = None, top: float = BOX_TOP) -> dict:
    """channels: {'+x': depth, '-y': depth, ...} mm taken off that side by a wall channel/duct."""
    ch = channels or {}
    return dict(x=(-X_IN + ch.get("-x", 0.0), X_IN - ch.get("+x", 0.0)),
                y=(-X_IN + ch.get("-y", 0.0), X_IN - ch.get("+y", 0.0)),
                z=(z0, top - WALL_T), channels=ch)


def bay_shape(bay: dict, grow: float = 0.0) -> Shape:
    (x0, x1), (y0, y1), (z0, z1) = bay["x"], bay["y"], bay["z"]
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0 + 2 * grow, y1 - y0 + 2 * grow,
                                                                  z1 - z0 + 2 * grow)


def bay_metrics(bay: dict) -> dict:
    dx, dy, dz = (bay["x"][1] - bay["x"][0]), (bay["y"][1] - bay["y"][0]), (bay["z"][1] - bay["z"][0])
    L = dx * dy * dz / 1e6
    return dict(dims_mm=[round(dx, 1), round(dy, 1), round(dz, 1)], litres=round(L, 2),
                pct_site=round(100 * L / SITE_L, 1), back_layer_mm=round(bay["z"][0], 1))


def payload_rating(pct: float) -> int:
    """1-5 against the best achievable (~87 % with the front key inside the lattice site)."""
    return 5 if pct >= 86 else 4 if pct >= 82 else 3 if pct >= 77 else 2 if pct >= 70 else 1


def wall_channel(side: str, depth: float, width: float = 24.0, z0: float = Z_SHEET_TOP,
                 at: float = 0.0, top: float = BOX_TOP) -> Shape:
    """A thin duct on the inside of one wall (cables / wires / SMA wire), full depth of the box.
    side: '+x' '-x' '+y' '-y'; at: position along the wall."""
    z1 = top - WALL_T
    sgn = 1 if side[0] == "+" else -1
    c = sgn * (X_IN - depth / 2)
    if side[1] == "x":
        return Pos(c, at, (z0 + z1) / 2) * (Box(depth, width, z1 - z0) - Box(depth - 1.0, width - 2.0, z1 - z0 + 2))
    return Pos(at, c, (z0 + z1) / 2) * (Box(width, depth, z1 - z0) - Box(width - 2.0, depth - 1.0, z1 - z0 + 2))


def lid_strip(side: str, from_r: float = 30.0, width: float = 20.0, top: float = BOX_TOP) -> Shape:
    """Cable/wire cover on the OUTSIDE of the lid (3 mm), from the front key to the edge of one wall."""
    sgn = 1 if side[0] == "+" else -1
    L = X_IN - from_r
    c = sgn * (from_r + L / 2)
    if side[1] == "x":
        return Pos(c, 0, top + 1.5) * Box(L, width, 3)
    return Pos(0, c, top + 1.5) * Box(width, L, 3)


def front_rails(dz: float) -> Part:
    """Guide rails for the front squeeze tabs, at tab height (the shared C7 base keeps its own)."""
    from build123d import Rot
    from voxel_panels.common import TAB_H, TAB_Z0
    from voxel_panels.concepts.c7_squeeze_release import TAB_OUT, TRAVEL
    r = None
    for y in (-10, 10):
        c = Pos(0, y, TAB_Z0 + TAB_H / 2 + dz) * Rot(0, 90, 0) * Cylinder(1.6, 2 * (TAB_OUT - TRAVEL - 1))  # clear of the fingers
        r = c if r is None else r + c
    return Part("Tab guide rails", r, "Steel", "cots", "#9aa0a6", explode=200)


def front_metrics(parts, top: float) -> dict:
    """How far the front features stand out of the front face, and whether all fits the site."""
    zmax = max(p.shape.bounding_box().max.Z for p in parts)
    return dict(front_face_z=round(top, 1), protrusion_mm=round(zmax - top, 1), max_z=round(zmax, 1),
                fits_site=zmax <= PITCH + 1e-6, stack_pitch_mm=round(max(zmax, PITCH), 1))


DZ_FRONT = BOX_TOP - Z_SHEET_TOP          # lift a panel-study handle from the skin to the box front


def no_button_screws(parts):
    """Box floors use flush countersunk M3s, so the button heads (which would poke 2.5 mm into the bay) go."""
    return [p for p in parts if not p.name.startswith("M3 button screw")]


# ---- design load case ------------------------------------------------------------------
MASS_KG = 5.0                   # design case (range 3-8 kg)
H_CG = 150.0                    # CoM height above the voxel face (mm)
G_MULT = 3.0                    # dynamic factor (handling, base motion, any orientation)
G = 9.81

# ---- per-element capacities (rough, concept level) ------------------------------------
STRUT_SPAN = 2 * (DIAMOND_IN - (STRUT_IN + STRUT_OUT) / 2)       # ~68 mm between the diamond bars
BOSS_CAP_N = 150.0              # steel dogs on one boss end ring (PLA bearing + node bending), est.


def strut_capacity(a: float = STRUT_SPAN / 2) -> float:
    """Load (N) at distance a from a node that takes a fixed-fixed 5 x 5 PLA strut to 30 MPa."""
    r = frame_bar_capacity(load_N=1.0, span=STRUT_SPAN, a=a)
    return 1.0 / r["util"]


def peel_check(fasteners: list[tuple[float, float, float]], mass: float = MASS_KG, h: float = H_CG,
               g: float = G_MULT, feet=None, foot_r: float = 16.0) -> dict:
    """Worst fastener load for the box hanging off the face in any orientation.
    fasteners: (x, y, capacity_N). Cases: face down (pull-off m·g·G shared equally) and face
    vertical (moment m·g·G·h about any in-plane axis; rigid base pivoting on the far foot edge,
    fastener tension proportional to its lever arm). Shear goes into the noses/pins."""
    W = mass * G * g
    M = W * h                                   # N·mm
    pts = [(x, y) for x, y, _ in fasteners]
    caps = [c for *_, c in fasteners]
    feet = feet or BORES
    down = [W / len(pts) for _ in pts]
    worst, worst_ang, worst_i = 0.0, 0, 0
    for deg in range(0, 360, 3):
        n = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
        pivot = max(fx * n[0] + fy * n[1] for fx, fy in feet) + foot_r
        d = [pivot - (x * n[0] + y * n[1]) for x, y in pts]
        s2 = sum(di * di for di in d)
        for i, di in enumerate(d):
            u = (M * di / s2) / caps[i]
            if u > worst:
                worst, worst_ang, worst_i = u, deg, i
    T_peel = worst * caps[worst_i]
    util_down = max(f / c for f, c in zip(down, caps))
    util = max(worst, util_down)
    return dict(W_N=W, M_Nm=M / 1000, down_each_N=W / len(pts), peel_max_N=T_peel,
                peel_dir_deg=worst_ang, util_peel=worst, util_down=util_down, util=util,
                safety=1.0 / util if util > 0 else float("inf"), capacity_N=caps[worst_i])


def wall_check(fasteners: list[tuple[float, float, float]], mass: float = MASS_KG, e: float = H_CG,
               g: float = G_MULT, bottom_x: float | None = None, foot_r: float = 16.0) -> dict:
    """Box on a vertical wall (gravity along face -X). The base pivots on its bottom edge
    (bottom_x: lowest bearing point; default the -X foot edge) and the peel moment W·e is shared by
    the fasteners in proportion to their height above that edge (rigid-plate bolt-group model).
    Returns the top-fastener load and safety for 1 g (constant) and g (design), and the 1 g pull-off."""
    pts = [(x, y) for x, y, _ in fasteners]
    caps = [c for *_, c in fasteners]
    piv = bottom_x if bottom_x is not None else min(x for x, _ in BORES) - foot_r
    d = [max(x - piv, 0.0) for x, _ in pts]
    s2 = sum(di * di for di in d)
    W1 = mass * G
    out = {}
    for tag, gg in (("static", 1.0), ("design", g)):
        M = W1 * gg * e
        loads = [M * di / s2 for di in d]
        u = max(L / c for L, c in zip(loads, caps))
        i = max(range(len(loads)), key=lambda j: loads[j] / caps[j])
        out[tag] = dict(M_Nm=M / 1000, top_N=loads[i], util=u, safety=1 / u if u else float("inf"))
    pull = W1 / len(pts)
    return dict(W_N=W1 * g, W1_N=W1, M_Nm=out["design"]["M_Nm"], M1_Nm=out["static"]["M_Nm"],
                peel_max_N=out["design"]["top_N"], top_static_N=out["static"]["top_N"],
                safety=out["design"]["safety"], safety_static=out["static"]["safety"],
                util=out["design"]["util"], pull_each_N=pull, shear_N=W1 * g, capacity_N=max(caps),
                pivot_x=piv, down_each_N=pull)


# ---- geometry -----------------------------------------------------------------------------
def _pocket(kind: str, a: float, b: float, h: float, grow: float = 0.0) -> Shape:
    if kind == "round":
        return Cylinder(a / 2 + grow, h)
    return Box(a + 2 * grow, b + 2 * grow, h)


def shell_shape(z0: float = Z_SHEET_TOP, top: float = BOX_TOP, recesses=(("slot", 0.0, 0.0, 130.0, 52.0),)) -> Shape:
    """Folded 5052 box (4 walls + lid, open bottom: the floor is the interface skin) with
    robot recesses in the lid. recesses: (kind, cx, cy, a, b) with kind 'round' or 'slot'."""
    h = top - z0
    s = Pos(0, 0, z0 + h / 2) * Box(SIDE, SIDE, h)
    s = s - Pos(0, 0, z0 - 1 + (h - WALL_T + 1) / 2) * Box(SIDE - 2 * WALL_T, SIDE - 2 * WALL_T, h - WALL_T + 1)
    zf = top - RECESS_DEPTH
    for kind, cx, cy, a, b in recesses:
        cup = Pos(cx, cy, (zf - WALL_T + top) / 2) * _pocket(kind, a, b, RECESS_DEPTH + WALL_T, WALL_T)
        hole = Pos(cx, cy, (zf + top + 2) / 2) * _pocket(kind, a, b, top - zf + 2)
        s = (s + cup) - hole - Pos(cx, cy, zf) * Cylinder(7.0, 3 * WALL_T)     # shaft / screw hole
    return s


def box_parts(z0: float = Z_SHEET_TOP, top: float = BOX_TOP, recesses=(),
              bay_floor: float | None = None, bay_holes=(), drive_tube: bool = False) -> list[Part]:
    parts = [Part("Box shell (1.5 mm 5052, folded + riveted)", shell_shape(z0, top, recesses), "Al 5052-H32 sheet",
                  "sheet", C_BOX, explode=160)]
    if bay_floor is not None:
        fl = Pos(0, 0, bay_floor - 1) * Box(SIDE - 2 * WALL_T - 1, SIDE - 2 * WALL_T - 1, 2)
        for x, y, d in bay_holes:
            fl = fl - Pos(x, y, bay_floor + 1) * Cylinder(d / 2, 6)
        parts.append(Part("Payload bay floor (over the back layer)", fl, "Al 5052-H32 sheet", "sheet", "#9fb0c2",
                          explode=120))
    if drive_tube:
        zb = bay_floor + 2 if bay_floor is not None else z0
        zt = top - RECESS_DEPTH - WALL_T
        t = Pos(0, 0, (zb + zt) / 2) * (Cylinder(12, zt - zb) - Cylinder(9, zt - zb + 2))
        parts.append(Part("Drive tube + bearings", t, "Al 6061-T6", "machined", "#9aa0a6", explode=130))
    tag = Pos(0, 0, top - Z_SHEET_TOP) * tag_decal(cx=88.0, cy=-88.0, size=60.0)
    parts.append(Part("Fiducial decal (lid)", tag, "Vinyl decal", "cots", C_TAG, explode=165))
    return parts


def no_floor_tag(parts: list[Part]) -> list[Part]:
    """The panel-study floor carries a fiducial that is hidden under the box: drop it."""
    return [p for p in parts if not p.name.startswith("Fiducial decal")]


def wall_text(peel: dict, where: str = "top boss") -> str:
    """One sentence for calc_text: the wall load case and the resulting margins."""
    return (f"On the wall the {MASS_KG:.0f} kg box ({peel['W1_N']:.0f} N) loads the pins in shear and its CoM, {H_CG:.0f} mm "
            f"out, makes a constant {peel['M1_Nm']:.1f} N·m moment peeling the {where}: ~{peel['top_static_N']:.0f} N "
            f"static, ~{peel['peel_max_N']:.0f} N at 3 g along gravity, against ~{peel['capacity_N']:.0f} N per boss ring "
            f"(est.), a safety of ~{peel['safety_static']:.0f} static and ~{peel['safety']:.1f} at 3 g.")


def lifted(parts: list[Part], dz: float, names: tuple[str, ...]) -> list[Part]:
    """Move the named panel-study parts (e.g. a handle) up into the lid recess."""
    out = []
    for p in parts:
        if p.name.startswith(names):
            p = Part(p.name, Pos(0, 0, dz) * p.shape, p.material, p.kind, p.color, p.explode + 120,
                     p.rigid, p.intended_contact, p.qty)
        out.append(p)
    return out


AXES_EXTRA = {
    "carry": {
        "One arm, front grasp key": "The 2F-85's peg-lock fingertips close on a 31 × 31 × 12 mm key on the front face: "
                                     "two Ø4 pegs per tip in the key's sockets, form-closed, twist and tipping carried by shape (~5 kg).",
        "One arm, front squeeze tabs": "The carrying grasp on two front tabs (key faces) is also the lock actuator.",
        "One arm, hang-on (hooks take the weight)": "The bottom hooks rest on the voxel during the swing, so the arm only steers.",
    },
    "registration": {
        "Voxel-centred": "The box sits square on one voxel face and uses that voxel's four bosses.",
        "Seam-centred (2 voxels)": "Shifted half a pitch: the box straddles the joint of two voxels and locks into both.",
        "Corner-centred (4 voxels)": "Shifted half a pitch both ways: the box covers four voxel corners and ties them together.",
    },
}


# ---- registration: boxes centred on a voxel seam or a 4-voxel corner ------------------------
HALF_PITCH = PITCH / 2


def voxels_in_box_frame(dx: float, dy: float, rows=(-1, 0, 1, 2), cols=(-1, 0, 1, 2)) -> list:
    """Voxel solids around a box whose centre sits at (dx, dy) in voxel (0, 0)'s face frame, moved
    into the box frame (box centre at the origin). Row i goes up the wall (X), column j along it (Y)."""
    from voxel_panels.voxel import voxel_at
    out = []
    for i in rows:
        for j in cols:
            out += [Pos(-dx, -dy, 0) * s for s in voxel_at(i, j).solids()]
    return out


def exposed_faces(solids: list) -> list:
    """The face-frame solids of the exposed face plane (Z max ~ 0, only ~10 mm deep)."""
    return [s for s in solids if abs(s.bounding_box().max.Z) < 0.5 and s.bounding_box().min.Z > -20]


def interference_in(parts, solids, min_vol: float = 0.2) -> list[dict]:
    from voxel_panels.checks import overlap_volume
    hits = []
    for p in parts:
        for i, v in enumerate(solids):
            vol = overlap_volume(p.shape, v)
            if vol > min_vol or vol < 0:
                hits.append(dict(part=p.name, voxel_solid=i, volume_mm3=round(vol, 3),
                                 intended=p.intended_contact, rigid=p.rigid))
    return hits


def sweep_in(parts, solids, heights=(30, 24, 20, 16, 13, 10, 8, 6, 4, 2, 1, 0.3), min_vol: float = 0.2) -> dict:
    from voxel_panels.checks import overlap_volume
    rigid, compliant = [], []
    for h in heights:
        for p in parts:
            s = Pos(0, 0, h) * p.shape
            for i, v in enumerate(solids):
                vol = overlap_volume(s, v)
                if vol > min_vol or vol < 0:
                    (rigid if p.rigid else compliant).append(dict(height=h, part=p.name, voxel_solid=i,
                                                                  volume_mm3=round(vol, 3)))
    return dict(rigid=rigid, compliant=compliant)


def engagement_in(parts, prefixes, solids, vec=(0, 0, 1.0)) -> list[dict]:
    from voxel_panels.checks import overlap_volume
    out = []
    for p in parts:
        if p.name.startswith(prefixes):
            s = Pos(*vec) * p.shape
            vol = sum(max(overlap_volume(s, v), 0.0) for v in solids)
            out.append(dict(part=p.name, overlap_mm3=round(vol, 2), engaged=vol > 0.2))
    return out


# =========================================================================================
# Rev B shared hardware (failure-study redesign): metal carry key on a lid bracket, mechanical
# release override, wide arc dogs and sprung (axially floating) dog carriers.
# =========================================================================================
from dataclasses import replace as _replace          # noqa: E402

DOUBLER_T = 3.0                  # lid carry bracket (6061) under the front key
AL, C_AL, C_BRKT = "Al 6061-T6", "#c8c8cc", "#8e9aa6"
SIGMA_Y_AL = 276.0               # MPa, 6061-T6 yield


def bracket_section(width: float, t: float, flange: float) -> float:
    """Section modulus (mm^3, worst fibre) of the lid bracket: base plate + two upstanding edge flanges."""
    parts = [(width * t, t / 2, width * t ** 3 / 12)]
    if flange > 0:
        for _ in (0, 1):
            parts.append((t * flange, t + flange / 2, t * flange ** 3 / 12))
    A = sum(a for a, _, _ in parts)
    zc = sum(a * z for a, z, _ in parts) / A
    I = sum(i + a * (z - zc) ** 2 for a, z, i in parts)
    return I / max(zc, t + flange - zc)


def carry_bracket(top: float, x: float = 0.0, y: float = 0.0, width: float = 60.0, flange: float = 8.0,
                  length: float = SIDE - 4.0, holes=(), name: str = "Lid carry bracket (3 mm 6061, riveted to the top + bottom walls)") -> Part:
    """3 mm 6061 channel on the OUTSIDE of the lid, running along X (the jaw axis, = up the wall) from wall to wall:
    the front key bolts through it, so the carried box's CoM moment goes into the walls, not the thin lid."""
    t = DOUBLER_T
    s = Pos(x, y, top + t / 2) * Box(length, width, t)
    if flange > 0:
        for sy in (-1, 1):
            s = s + Pos(x, y + sy * (width / 2 - t / 2), top + t + flange / 2) * Box(length, t, flange)
    for hx, hy, d in holes:
        s = s - Pos(hx, hy, top + t) * Cylinder(d / 2, 3 * (t + flange))
    return Part(name, s, AL, "machined", C_BRKT, explode=232)


def metal(parts: list[Part], prefixes: tuple[str, ...], material: str = AL, color: str = C_AL) -> list[Part]:
    """Same part (same name), machined 6061 instead of FDM: used for every load-carrying grasp key."""
    return [_replace(p, material=material, kind="machined", color=color) if p.name.startswith(prefixes) else p
            for p in parts]


def carry_calc(mass: float = MASS_KG, e: float = H_CG, arms: int = 1, width: float = 60.0, flange: float = 8.0,
               bolt_pitch: float = 20.0) -> dict:
    """Carry case for the metal key on the lid bracket: weight per arm, moment at 1 g / 3 g, bracket stress
    (fixed-fixed beam with the key moment at mid-span: M/2 each side), bolt tension (4 x M4)."""
    W = mass * G / arms
    M1 = W * e / 1000.0
    M3 = M1 * G_MULT
    Z = bracket_section(width, DOUBLER_T, flange)
    s3 = (M3 * 1000.0 / 2) / Z
    bolt = M3 * 1000.0 / bolt_pitch / 2
    return dict(W_N=round(W), M1_Nm=round(M1, 1), M3_Nm=round(M3, 1), Z_mm3=round(Z), sigma3_MPa=round(s3),
                sf_bracket=round(SIGMA_Y_AL / s3, 1), bolt_N=round(bolt), sf_bolt=round(5600.0 / bolt, 1))


def carry_text(c: dict, what: str = "front key") -> str:
    return (f" Carry (rev B): the {what} is machined 6061, bolted (4 × M4) through a 3 mm 6061 lid bracket riveted to "
            f"the top and bottom walls, and is gripped jaw-vertical so the {c['W_N']} N weight sits on the lower "
            f"fingertip's pegs; the {c['M1_Nm']} N·m CoM moment ({c['M3_Nm']} N·m at 3 g) gives ~{c['sigma3_MPa']} MPa "
            f"in the bracket at 3 g (safety ~{c['sf_bracket']} on 6061-T6 yield) and ~{c['bolt_N']} N per M4 bolt.")


# ---- mechanical release override (robot-reachable backup for powered releases) -------------
OVR_STROKE = 12.0


def override_parts(top: float, x_ch: float, y_w: float, y_key: float = 100.0, x_key: float = 0.0,
                   yoke=(0.0, 0.0, 14.0), on_strip: bool = True) -> list[Part]:
    """Front pull key on the release-yoke cable: a standard grasp key (6061) on a detented slide in the +Y lid
    cover, inside a low guard. The robot grips it like any key and pulls it 12 mm along +Y; a steel cable runs
    over the lid edge, down the +Y wall channel and across the standoff gap to the yoke."""
    z0 = top + (3.0 if on_strip else 0.0)
    key = Pos(x_key, y_key, 0) * grasp_handle(z0=z0)
    gx0, gx1 = 30.0, 33.0
    gy0, gy1 = y_key - 20.0, y_key + OVR_STROKE + 20.0
    g_out = Pos(x_key, (gy0 + gy1) / 2, z0 + 5.0) * Box(2 * gx1, gy1 - gy0 + 6.0, 10.0)
    g_in = Pos(x_key, (gy0 + gy1) / 2, z0 + 5.0) * Box(2 * gx0, gy1 - gy0, 12.0)
    guard = g_out - g_in
    yx, yy, yr = yoke
    run = Pos(x_ch, (y_key + y_w) / 2, top + 1.5) * Box(1.2, y_w - y_key, 1.2)
    down = Pos(x_ch, y_w, (2.0 + top) / 2) * Cylinder(0.6, top - 2.0)
    L = abs(y_w - (yy + yr))
    gap = Pos(x_ch, (y_w + yy + yr) / 2, 2.6) * Box(1.2, L, 1.2) + \
        Pos((x_ch + yx) / 2, yy + yr, 2.6) * Box(abs(x_ch - yx) + 1.2, 1.2, 1.2)
    return [Part("Override pull key (6061, release yoke cable)", key, AL, "machined", "#d98c3a", explode=262),
            Part("Override guard (lid cover, detented slide)", guard, AL, "machined", C_BRKT, explode=250),
            Part("Override cable (pull key → yoke, in the +Y channel)", run + down + gap, "Steel", "cots", "#5a5a5a",
                 explode=60)]


def override_text(release: str = "the dogs") -> str:
    return (f" Backup release (rev B): a second grasp key on a detented slide in the +Y lid cover pulls the yoke cable; "
            f"gripping it and pulling 12 mm along +Y (~40 N, detent ~30 N so a bump cannot trip it) retracts {release} "
            "with no current, so a failed SMA, a broken wire or a missed contact never strands the box.")


# ---- wide arc dogs (rev B, against PLA end-ring creep) -----------------------------------------
ARC_SPAN = 90.0                   # degrees of ring per dog (two dogs: half the ring)
ARC_R = (8.5, 12.2)               # locked radial extent (ring annulus 10..12.5)
ARC_T = 4.0                       # radial retraction
ARC_DOG_Z = (-13.2, -10.6)


def arc_dogs(locked: bool, bevel: float = 1.6, z: tuple = ARC_DOG_Z, span: float = ARC_SPAN, t: float = ARC_T) -> Shape:
    """Two annular-sector dogs centred on local +/-Y, each over `span` deg of the boss ring (bevelled
    lower outer edge so the bore cams them in on a push). Retracted = shifted 4 mm inward along +/-Y."""
    from build123d import Axis, Plane, Polygon, Rot, revolve
    r0, r1 = ARC_R
    z0, z1 = z
    prof = Polygon((r0, z0), (r1 - bevel, z0), (r1, z0 + bevel), (r1, z1), (r0, z1), align=None)
    seg = Rot(0, 0, 90 - span / 2) * revolve(Plane.XZ * prof, Axis.Z, span)
    d = None
    for s in (1, -1):
        piece = Rot(0, 0, 0 if s > 0 else 180) * seg
        if not locked:
            piece = Pos(0, -s * t, 0) * piece
        d = piece if d is None else d + piece
    return d


def arc_slot(pin: Shape, z: tuple = ARC_DOG_Z, core_r: float = 4.2, r_out: float = 10.5) -> Shape:
    """Cut the disc-shaped dog pocket into a pin (a Ø8.4 core post ties the two halves)."""
    zc, h = (z[0] + z[1]) / 2, z[1] - z[0] + 0.4
    return pin - Pos(0, 0, zc) * (Cylinder(r_out, h) - Cylinder(core_r, h + 1))


def arc_dog_area(span: float = ARC_SPAN) -> float:
    """Bearing area (mm^2) of one arc dog on the PLA end ring (r 10..12.2)."""
    return span / 360 * math.pi * (ARC_R[1] ** 2 - 10.0 ** 2)


# ---- sprung dog carriers (rev B, against out-of-plane lattice steps) ----------------------------
FLOAT_TRAVEL = 2.0


def carrier_foot(x: float, y: float, r: float = 16.0, hole: float = 7.1) -> Shape:
    """Low foot shoulder of a sprung carrier (Z 0..2: it lands on its own boss face)."""
    return Pos(x, y, 1.0) * (Cylinder(r, 2.0) - Cylinder(hole, 3.0))


def float_spring(x: float, y: float, r_in: float = 9.0, r_out: float = 15.0) -> Shape:
    """Wave-spring / Belleville stack between the carrier shoulder and the skin (Z 2.2..3.8): ~2 mm travel,
    ~1 mm pre-compressed on a flat lattice, so each carrier lands on its own boss face (step ±1 mm)."""
    return Pos(x, y, 3.0) * (Cylinder(r_out, 1.6) - Cylinder(r_in, 2.0))


# ---- squeeze-tab units (rev B): tabs only actuate, the box hangs on metal ----------------------
TAB_BLOCK_HALF = 13.5            # squeezed tabs (inner face at 14) bottom on the block's hard stops


def tab_block() -> Part:
    """Machined 6061 slide block (replaces C7's PETG 'Handle base'): carries the two tab slides and is the hard
    stop the squeezed tabs bottom on, so a squeeze-carry loads fingertip -> tab (compression) -> block -> bracket."""
    from voxel_panels.common import KEY_DEPTH, TAB_H, TAB_Z0
    return Part("Handle base (fixed)", Pos(0, 0, TAB_Z0 + TAB_H / 2) * Box(2 * TAB_BLOCK_HALF, KEY_DEPTH, TAB_H), AL,
                "machined", C_AL, explode=60)


def fixed_key(top: float, x: float = -85.0, y: float = 0.0) -> Part:
    """Fixed 6061 carry key on the lid bracket (jaw along X = vertical on the wall) for transport and hand-over."""
    return Part("Fixed carry key (6061, on the lid bracket)", Pos(x, y, 0) * grasp_handle(z0=top + DOUBLER_T), AL,
                "machined", C_AL, explode=262)
