"""Simulate one install scenario in Newton (MuJoCo-Warp solver, lunar gravity) and render it with
Newton's OpenGL viewer to MP4 (headless), or open the interactive viewer.

    cd sim
    .venv/bin/python -m lunar.run panel            # -> ../out/sim/panel_C19.mp4
    .venv/bin/python -m lunar.run box1 --preview   # 960x540, quick check
    .venv/bin/python -m lunar.run box2 --window    # interactive Newton viewer
"""
from __future__ import annotations

import argparse
import json
import time

import imageio.v2 as imageio
import numpy as np
import warp as wp
from PIL import Image, ImageDraw, ImageFont

import newton
import newton.viewer

from . import plan as PL
from . import robot as RB
from . import scene as SC
from . import terrain as TR
from .paths import OUT

import newton._src.viewer.gl.shaders as _SH  # noqa: E402

for _k, _v in list(vars(_SH).items()):
    if isinstance(_v, str) and "float depthBias = 2.0e-7;" in _v:
        setattr(_SH, _k, _v.replace("float depthBias = 2.0e-7;", "float depthBias = 4.0e-5;"))

FPS = 30
SUBSTEPS = 20
SUN_ELEV, SUN_AZ = np.deg2rad(17.0), np.deg2rad(243.0)
EARTH_DIR = np.array([np.cos(np.deg2rad(24)) * np.cos(np.deg2rad(28)), np.cos(np.deg2rad(24)) * np.sin(np.deg2rad(28)),
                      np.sin(np.deg2rad(24))])
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


@wp.kernel
def set_root(q: wp.array[float], qd: wp.array[float], iq: int, iqd: int, p0: wp.vec3, p1: wp.vec3, r0: wp.quat,
             r1: wp.quat, u: float, v: wp.vec3, w: wp.vec3):
    p = p0 + (p1 - p0) * u
    r = wp.quat_slerp(r0, r1, u)
    q[iq + 0] = p[0]
    q[iq + 1] = p[1]
    q[iq + 2] = p[2]
    q[iq + 3] = r[0]
    q[iq + 4] = r[1]
    q[iq + 5] = r[2]
    q[iq + 6] = r[3]
    qd[iqd + 0] = v[0]
    qd[iqd + 1] = v[1]
    qd[iqd + 2] = v[2]
    qd[iqd + 3] = w[0]
    qd[iqd + 4] = w[1]
    qd[iqd + 5] = w[2]


def base_pose(plan, t):
    """World pose of the base frame (z, roll, pitch from the terrain under the wheels)."""
    x, y, yaw, s = plan.base(t)
    c, sn = np.cos(yaw), np.sin(yaw)
    wx, wy = 0.216, 0.336
    pts = [(x + c * dx - sn * dy, y + sn * dx + c * dy) for dx in (wx, -wx) for dy in (wy, -wy)]
    h = TR.height_at([p[0] for p in pts], [p[1] for p in pts])
    # level, z = 0 on the inner work pad (the plan assumes it); follow the terrain outside it
    dp = np.hypot(x - TR.PAD_C[0], y - TR.PAD_C[1])
    wgt = float(np.clip((dp - (TR.PAD_R - 2.5)) / 2.0, 0.0, 1.0))
    h = h * (wgt * wgt * (3 - 2 * wgt))
    z = float(h.mean())
    pitch = float(np.arctan2((h[0] + h[1]) / 2 - (h[2] + h[3]) / 2, 2 * wx))
    roll = float(np.arctan2((h[1] + h[3]) / 2 - (h[0] + h[2]) / 2, 2 * wy))
    R = PL.Rz(yaw) @ _ry(-pitch) @ _rx(roll)
    return PL.T(R, (x, y, z)), s, yaw


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def wq(M):
    q = RB.quat_from_R(M[:3, :3])
    return wp.vec3(*M[:3, 3]), q


def mat_from_bodyq(bq):
    p, (x, y, z, w) = bq[:3], bq[3:7]
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return PL.T(R, p)


def bodyq_from_mat(M):
    q = RB.quat_from_R(M[:3, :3])
    return np.array([*M[:3, 3], q[0], q[1], q[2], q[3]], np.float32)


class Runner:
    def __init__(self, name, width, height, window=False, render=True):
        t0 = time.time()
        if name.startswith("showcase:"):             # top-4 showcase: pick from the side containers (lunar.showcase)
            from . import showcase as SH
            self.plan = SH.build_plan(name.split(":", 1)[1])
        elif name.startswith("top5:"):                 # Round 2 top-5 panels (lunar.rdemo)
            from . import rdemo as RD
            self.plan = RD.build_plan(name.split(":", 1)[1])
        else:
            self.plan = PL.build_plan(name)
        print(f"plan {name}: base {np.round(self.plan.site['base'], 2)} standoff {self.plan.site['standoff']:.2f}"
              f" arms {self.plan.site['arms']} ({time.time() - t0:.1f}s)", flush=True)
        self.sc = SC.build(self.plan)
        m = self.sc.model
        self.H = self.sc.H
        self.s0, self.s1, self.ctl = m.state(), m.state(), m.control()
        self.qs = m.joint_qd_start.numpy()
        labels = list(m.joint_label)
        self.base_qd = int(self.qs[labels.index("robot/base_free")])
        self.pay_qd = {k: int(self.qs[labels.index(k + "/free")]) for k in self.sc.payload}
        self.wheel_angle = np.zeros(4)
        self._init_state()
        self.solver = newton.solvers.SolverMuJoCo(m, disable_contacts=True)
        self.viewer = None
        if render:
            self.viewer = newton.viewer.ViewerGL(width=width, height=height, headless=not window)
            self.viewer.set_model(m)
            self._style()
            self._log_environment()
        self.attached = {}
        self.fixed = {}
        self.ev_done = set()
        self.picked = set()                          # base-carried bodies the arm has taken

    # ---------------------------------------------------------------- targets
    def joint_targets(self, t, q=None):
        q = self.ctl.joint_target_q.numpy() if q is None else q
        for a in (0, 1):
            qa = RB.SIGNS * self.plan.arms[a].q(t)
            for k, idx in enumerate(self.H.arm_q[a]):
                q[idx] = qa[k]
            th = RB.driver_for_jaw(self.plan.arms[a].jaw(t))
            for nm, val in (("driver", th), ("spring_link", th), ("follower", -th)):
                for idx in self.H.grip_q[a][nm]:
                    q[idx] = val
        Bw, s, yaw = base_pose(self.plan, t)
        dyaw = yaw - 0.0
        half = 0.673 / 2
        for k, (sx, sy) in enumerate(RB.WHEELS):
            q[self.H.wheel_q[k]] = (s - sy * dyaw * half) / 0.203
        return q, Bw

    def _init_state(self):
        m = self.sc.model
        q = m.joint_q.numpy().copy()
        q, Bw = self.joint_targets(0.0, q)
        p, r = Bw[:3, 3], RB.quat_from_R(Bw[:3, :3])
        q[self.H.base_q:self.H.base_q + 7] = [*p, r[0], r[1], r[2], r[3]]
        for bk, iq in self.sc.payload_q.items():
            q[iq:iq + 7] = [0, 0, -5, 0, 0, 0, 1]
        self.ctl.joint_target_q.assign(q)
        self.s0.joint_q.assign(q)
        self.s1.joint_q.assign(q)
        newton.eval_fk(m, self.s0.joint_q, self.s0.joint_qd, self.s0)
        newton.eval_fk(m, self.s1.joint_q, self.s1.joint_qd, self.s1)
        self.prev_B = Bw

    # ---------------------------------------------------------------- look
    def _style(self):
        r = self.viewer.renderer
        r.sky_upper = (0.0, 0.0, 0.0)
        r.sky_lower = (0.012, 0.012, 0.014)
        r.ambient_sky = (0.055, 0.058, 0.07)
        r.ambient_ground = (0.035, 0.034, 0.032)
        sun = np.array([np.cos(SUN_ELEV) * np.cos(SUN_AZ), np.cos(SUN_ELEV) * np.sin(SUN_AZ), np.sin(SUN_ELEV)])
        r._sun_direction = sun / np.linalg.norm(sun)
        r._light_color = (1.0, 0.975, 0.94)
        r.shadow_extents = 9.0
        r.shadow_radius = 0.6
        r.exposure = 1.25
        r.spotlight_enabled = False
        r.draw_fps = False
        try:
            r.set_environment_map(TR.starfield_env(), intensity=0.35)
        except Exception:
            r._env_path = TR.starfield_env()
        self.viewer.show_ui = False
        self.viewer.camera.near = 0.05
        self.viewer.camera.far = 1500.0
        for attr in ("show_joints", "show_contacts", "show_com", "show_springs"):
            if hasattr(self.viewer, attr):
                setattr(self.viewer, attr, False)

    def _log_environment(self):
        v = self.viewer
        V, F, Nn, UV = TR.mesh()
        v.log_mesh("terrain", wp.array(V, dtype=wp.vec3), wp.array(F.ravel(), dtype=wp.int32),
                   normals=wp.array(Nn, dtype=wp.vec3), uvs=wp.array(UV, dtype=wp.vec2),
                   texture=TR.regolith_texture(), roughness=0.95, metallic=0.0)
        Vr, Fr, Nr = TR.rocks()
        v.log_mesh("rocks", wp.array(Vr, dtype=wp.vec3), wp.array(Fr.ravel(), dtype=wp.int32),
                   normals=wp.array(Nr, dtype=wp.vec3), color=(0.40, 0.395, 0.385), roughness=0.95, metallic=0.0)
        Ve, Fe, Ne, UVe = TR.sphere(9.0)
        Ve = Ve + (EARTH_DIR * 700.0).astype(np.float32)
        v.log_mesh("earth", wp.array(Ve, dtype=wp.vec3), wp.array(Fe.ravel(), dtype=wp.int32),
                   normals=wp.array(Ne, dtype=wp.vec3), uvs=wp.array(UVe, dtype=wp.vec2),
                   texture=TR.earth_texture(), roughness=0.6, metallic=0.0)
        for nm in ("terrain", "earth"):            # log_mesh only enables texturing for model visuals
            o = v.objects[v._qualify(nm)]
            o.color = (1.0, 1.0, 1.0)
            o._color_is_default = False
            r_, m_, c_, _ = o.material
            o.material = (r_, m_, 0.0, 1.0)
        P, rad, mag = TR.stars()
        cols = np.stack([0.75 + 0.25 * mag] * 3, 1).astype(np.float32)
        v.log_points("stars", wp.array(P, dtype=wp.vec3), wp.array(rad, dtype=wp.float32),
                     wp.array(cols, dtype=wp.vec3))

    # ---------------------------------------------------------------- payload attach/fix
    def _events(self, t, bq):
        for ev in self.plan.events:
            te, kind, bk, arm = ev
            if t >= te and ev not in self.ev_done:
                self.ev_done.add(ev)
                X7 = mat_from_bodyq(bq[self.H.link7[arm]])
                if kind == "attach":            # from where it is (fixed), else the planned carry pose
                    Bw, _, _ = base_pose(self.plan, t)
                    Xp = self.fixed[bk] if bk in self.fixed else Bw @ self.plan.site["carry_B"]
                    self.attached[bk] = (arm, np.linalg.inv(X7) @ Xp)
                    self.fixed.pop(bk, None)
                else:
                    a, off = self.attached.pop(bk)
                    self.fixed[bk] = mat_from_bodyq(bq[self.H.link7[a]]) @ off

    def _payload_poses(self, bq):
        out = {}
        for bk, (arm, off) in self.attached.items():
            out[bk] = mat_from_bodyq(bq[self.H.link7[arm]]) @ off
        out.update(self.fixed)
        return out

    def _write_payload(self, state, poses):
        if not poses:
            return
        q = state.joint_q.numpy()
        bq = state.body_q.numpy()
        for bk, M in poses.items():
            v = bodyq_from_mat(M)
            iq = self.sc.payload_q[bk]
            q[iq:iq + 7] = v
            bq[self.sc.payload[bk]] = v
        state.joint_q.assign(q)
        state.body_q.assign(bq)

    # ---------------------------------------------------------------- main loop
    def step_frame(self, f):
        t0, t1 = f / FPS, (f + 1) / FPS
        q, _ = self.joint_targets(t1)
        self.ctl.joint_target_q.assign(q)
        B0, _, _ = base_pose(self.plan, t0)
        B1, _, _ = base_pose(self.plan, t1)
        p0, r0 = wq(B0)
        p1, r1 = wq(B1)
        v = wp.vec3(*((B1[:3, 3] - B0[:3, 3]) * FPS))
        dR = B1[:3, :3] @ B0[:3, :3].T
        ang = np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))
        axis = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
        w = wp.vec3(*(axis / (np.linalg.norm(axis) + 1e-12) * ang * FPS))
        dt = 1.0 / (FPS * SUBSTEPS)
        for k in range(SUBSTEPS):
            u = (k + 1) / SUBSTEPS
            wp.launch(set_root, dim=1, inputs=[self.s0.joint_q, self.s0.joint_qd, self.H.base_q, self.base_qd,
                                                 p0, p1, r0, r1, u, v, w])
            self.s0.clear_forces()
            self.solver.step(self.s0, self.s1, self.ctl, None, dt)
            self.s0, self.s1 = self.s1, self.s0
        newton.eval_fk(self.sc.model, self.s0.joint_q, self.s0.joint_qd, self.s0)
        bq = self.s0.body_q.numpy()
        bs = self.plan.notes.get("base_scripted", {})
        if bs:                                       # bodies riding on the base (container panels, lids)
            B1w, _, _ = base_pose(self.plan, t1)
            for bk, fn in bs.items():
                if bk in self.attached:
                    self.picked.add(bk)
                if bk not in self.picked:
                    self.fixed[bk] = B1w @ fn(t1)
        self._events(t1, bq)
        poses = self._payload_poses(bq)
        for bk, fn in self.plan.notes.get("scripted", {}).items():     # e.g. squeeze tabs following the fingers
            M = fn(t1, poses)
            if M is not None:
                poses[bk] = M
        self._write_payload(self.s0, poses)
        self.poses = poses
        return t1

    def render(self, t):
        pos, tgt, fov = self.plan.camera(t)
        cam = self.viewer.camera
        cam.fov = float(fov)
        cam.pos = cam._as_vec3(pos)
        cam.look_at(tgt)
        self.viewer.begin_frame(t)
        self.viewer.log_state(self.s0)
        self.viewer.end_frame()
        return self.viewer.get_frame().numpy()


# ------------------------------------------------------------------ captions
class Captioner:
    def __init__(self, plan, W, H):
        self.plan, self.W, self.H = plan, W, H
        s = H / 1080
        self.f_t = ImageFont.truetype(FONT_B, int(34 * s))
        self.f_c = ImageFont.truetype(FONT, int(30 * s))
        self.f_s = ImageFont.truetype(FONT, int(20 * s))
        self.s = s

    def __call__(self, img, t):
        im = Image.fromarray(img)
        d = ImageDraw.Draw(im, "RGBA")
        s = self.s
        pad = int(36 * s)
        d.rectangle([0, 0, self.W, int(92 * s)], fill=(0, 0, 0, 120))
        d.text((pad, int(14 * s)), self.plan.title, font=self.f_t, fill=(255, 255, 255, 255))
        d.text((pad, int(56 * s)), f"{RB.load_spec().get('caption') or 'Layout ' + RB.load_spec().get('key', 'F')} mobile manipulator · 2 × KUKA LBR iiwa 14 + Robotiq 2F-85 · lunar surface",
               font=self.f_s, fill=(200, 205, 210, 255))
        cap = ""
        for tc, text in self.plan.captions:
            if t >= tc:
                cap = text
        if cap:
            tw = d.textlength(cap, font=self.f_c)
            y = self.H - int(110 * s)
            d.rectangle([pad - int(14 * s), y - int(12 * s), pad + tw + int(14 * s), y + int(46 * s)], fill=(0, 0, 0, 150))
            d.rectangle([pad - int(14 * s), y - int(12 * s), pad - int(8 * s), y + int(46 * s)], fill=(227, 18, 11, 255))
            d.text((pad, y), cap, font=self.f_c, fill=(255, 255, 255, 255))
        badge = f"Newton 1.8 · MuJoCo-Warp · g = 1.62 m/s² · t = {t:5.1f} s"
        bw = d.textlength(badge, font=self.f_s)
        d.text((self.W - bw - pad, self.H - int(44 * s)), badge, font=self.f_s, fill=(190, 195, 200, 230))
        return np.asarray(im)


def mech_record(r, t, rel0):
    """Per-frame mechanism state for the cutaway overlay: each moving body's rotation about the panel normal [deg]
    and shift [mm] relative to the panel (zero at its first frame), the panel pose and the camera."""
    key = r.plan.key
    P = r.poses.get(f"{key}:panel", r.poses.get(f"{key}:box"))
    rec = dict(t=t, cam=[list(map(float, x)) if np.ndim(x) else float(x) for x in r.plan.camera(t)],
               jaw=[float(r.plan.arms[a].jaw(t)) for a in (0, 1)])
    if P is None:
        return rec
    rec["panel"] = P.tolist()
    Pi = np.linalg.inv(P)
    for bk, M in r.poses.items():
        if ":" not in bk:                            # container lids etc.
            continue
        b = bk.split(":", 1)[1]
        if b == "panel":
            continue
        Rl = Pi @ M
        if b not in rel0:
            rel0[b] = Rl
        D = np.linalg.inv(rel0[b]) @ Rl
        rec[b] = dict(deg=float(np.degrees(np.arctan2(D[1, 0], D[0, 0]))),
                      mm=float(1000 * np.linalg.norm(Rl[:3, 3] - rel0[b][:3, 3])))
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", help="panel | box1 | box2 | top5:<R key>")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--window", action="store_true")
    ap.add_argument("--frames", type=int, default=None)
    ap.add_argument("--stills", type=str, default="")
    ap.add_argument("--tag", default="", help="suffix for the output names (keeps other renders of the scenario)")
    ap.add_argument("--from", dest="t_from", type=float, default=0.0,
                    help="simulate from 0 but write video frames only from this time [s]")
    ap.add_argument("--clean", action="store_true",
                    help="no text overlay; writes <name>_raw.mp4 + <name>_mech.json (mechanism state, camera, panel "
                         "pose per frame) for cad/lunar_mech_overlay.py, which adds the title and the cutaway inset")
    args = ap.parse_args()
    W, H = (960, 540) if args.preview else (1920, 1080)
    r = Runner(args.scenario, W, H, window=args.window)
    n = int(r.plan.duration * FPS) if args.frames is None else args.frames
    OUT.mkdir(parents=True, exist_ok=True)
    import os
    name = (r.plan.notes.get("name") or f"{args.scenario}_{r.plan.key}") + (f"_{args.tag}" if args.tag else "")
    name = name + ("_preview" if args.preview else "") + (
        f"_{RB.load_spec()['key']}" if os.environ.get("LUNAR_SPEC") else "")
    cap = (lambda img, t: img) if args.clean else Captioner(r.plan, W, H)
    mech, rel0 = [], {}
    vid = f"{name}_raw" if args.clean else name
    stills = {int(float(x) * FPS) for x in args.stills.split(",") if x}
    if args.window:
        f = 0
        while r.viewer.is_running():
            if not r.viewer.is_paused() and f < n:
                t = r.step_frame(f)
                f += 1
            else:
                t = f / FPS
            r.render(t)
        return
    writer = imageio.get_writer(OUT / f"{vid}.mp4", fps=FPS, codec="libx264", quality=8, macro_block_size=8,
                                ffmpeg_params=["-pix_fmt", "yuv420p", "-preset", "medium"])
    t_start = time.time()
    meta = dict(scenario=args.scenario, key=r.plan.key, title=r.plan.title, site=dict(
        row=r.plan.site["i"], col=r.plan.site["j"], base=[float(x) for x in r.plan.site["base"]],
        standoff=float(r.plan.site["standoff"]), arms=r.plan.site["arms"]), duration=r.plan.duration,
        frames=n, fps=FPS, substeps=SUBSTEPS)
    poster = None
    f0 = int(round(args.t_from * FPS))
    for f in range(n):
        t = r.step_frame(f)
        if f < f0:
            if args.clean:
                mech_record(r, t, rel0)
            continue
        img = cap(r.render(t), t)
        writer.append_data(img)
        if args.clean:
            mech.append(mech_record(r, t, rel0))
        if f in stills or (poster is None and t >= r.plan.site["t"]["act"] + 0.5):
            Image.fromarray(img).save(OUT / f"{name}_{f:04d}.jpg", quality=90)
            if poster is None and t >= r.plan.site["t"]["act"] + 0.5:
                poster = f"{name}_{f:04d}.jpg"
        if f % 60 == 0:
            el = time.time() - t_start
            print(f"frame {f}/{n}  t={t:5.1f}s  {el:6.1f}s elapsed  ({(f + 1) / max(el, 1e-6):.1f} fps)", flush=True)
    writer.close()
    q = r.s0.joint_q.numpy()
    meta["finite"] = bool(np.isfinite(q).all())
    meta["poster"] = poster
    meta["wall_time_s"] = time.time() - t_start
    (OUT / f"{name}.json").write_text(json.dumps(meta, indent=1))
    if args.clean:
        (OUT / f"{name}_mech.json").write_text(json.dumps(dict(
            key=r.plan.key, title=r.plan.title, W=W, H=H, fps=FPS, site_t=r.plan.site["t"], frame0=f0,
            arms=r.plan.site["arms"], frames=mech), default=float))
    print("wrote", OUT / f"{vid}.mp4", meta)


if __name__ == "__main__":
    main()
