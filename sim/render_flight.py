"""Phase-3A render driver. Flies the quad along a known trajectory through the textured
MuJoCo room, renders the onboard camera (30 Hz) to grayscale PNGs, and synthesizes the
IMU (200 Hz, M11) and ground-truth pose from the SAME analytic motion. The output folder
feeds folder_to_bag.py (-> ROS2 bag) and then OpenVINS (Phase-3A open-loop VIO).

    py sim/render_flight.py [--seconds 20] [--out data/phase3a]

No control loop here: MuJoCo is used purely to render; the quad/payload are mocap bodies
set to the analytic pose each frame.
"""
import os
import io
import argparse
import numpy as np
import mujoco
from PIL import Image

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of
from es_hpc_mpc.sensors import IMUModel, ADIS16448

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=20.0)
ap.add_argument("--out", default="data/phase3a")
ap.add_argument("--width", type=int, default=640)
ap.add_argument("--height", type=int, default=480)
ap.add_argument("--fovy", type=float, default=70.0)
ap.add_argument("--live-profile", action="store_true",
                help="reproduce the 3B live trajectory: 4s hover + vertical pop + yaw wiggle")
ap.add_argument("--flat", action="store_true",
                help="CONSTANT altitude (paper-faithful flight profile): relies on the 3D "
                     "scene structure alone for scale observability")
args = ap.parse_args()

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, args.out)
CAM = os.path.join(OUT, "cam0"); os.makedirs(CAM, exist_ok=True)
for _old in os.listdir(CAM):            # clear stale frames from a previous render
    if _old.endswith(".png"):
        os.remove(os.path.join(CAM, _old))
g = P.g; l = P.l

# camera intrinsics implied by MuJoCo (pinhole, square pixels, no distortion)
fy = (args.height / 2) / np.tan(np.deg2rad(args.fovy) / 2); fx = fy
cx, cy = args.width / 2, args.height / 2

# --- trajectory: hover (for init), then a LISSAJOU (figure-8) flight with altitude
#     variation, yaw following the velocity. A circular yaw-following path has constant
#     body-frame acceleration (centripetal always to the side), so the accel bias is
#     weakly observable and the VIO diverges; the Lissajou's acceleration varies in
#     magnitude AND direction (and the yaw swings), giving good observability. ---
z0, t_hover = 1.5, (4.0 if args.live_profile else 2.0)
Ax, Ay, wx, wy = 2.6, 1.9, 2 * np.pi / 20.0, 2 * 2 * np.pi / 20.0   # x:20s, y:10s -> figure-8
Az, wz = (0.0 if args.flat else 0.4), 2 * np.pi / 6.0
A_yaw, w_yaw = (0.5 if args.live_profile else 0.0), 2 * np.pi / 3.0
t_pop, A_pop, s_pop = t_hover + 0.4, (0.15 if args.live_profile else 0.0), 0.08
def _tc(t): return max(0.0, t - t_hover)
def _moving(t): return t >= t_hover
def _pop(t):
    e = np.exp(-0.5 * ((t - t_pop) / s_pop)**2)
    return A_pop * e, -A_pop * (t - t_pop) / s_pop**2 * e, \
        A_pop * (((t - t_pop)**2 / s_pop**2 - 1) / s_pop**2) * e
def _pva(t):
    tc = _tc(t)
    if not _moving(t):
        return np.array([0.0, 0.0, z0]), np.zeros(3), np.zeros(3)
    if args.live_profile:
        # time-warp: velocity ramps from 0 with finite (IMU-visible) acceleration --
        # a velocity jump at onset is camera/IMU-inconsistent and breaks the live
        # (static-init) filter. 3A keeps the original profile (validated numbers).
        Tw = 1.0; e = np.exp(-tc / Tw)
        tau = tc - Tw * (1 - e); dtau = 1 - e; ddtau = e / Tw
    else:
        tau, dtau, ddtau = tc, 1.0, 0.0
    pL = np.array([Ax * np.sin(wx * tau), Ay * np.sin(wy * tau), z0 + Az * np.sin(wz * tau)])
    vL = np.array([Ax * wx * np.cos(wx * tau), Ay * wy * np.cos(wy * tau), Az * wz * np.cos(wz * tau)])
    aL = np.array([-Ax * wx**2 * np.sin(wx * tau), -Ay * wy**2 * np.sin(wy * tau), -Az * wz**2 * np.sin(wz * tau)])
    zp, vzp, azp = _pop(t)
    p = pL + np.array([0, 0, zp])
    v = vL * dtau + np.array([0, 0, vzp])
    a = aL * dtau**2 + vL * ddtau + np.array([0, 0, azp])
    return p, v, a
true_p = lambda t: _pva(t)[0]
true_v = lambda t: _pva(t)[1]
true_a = lambda t: _pva(t)[2]
def _yaw(t):
    # live profile: CONTINUOUS yaw -- hover at pi/2, then a 1 s smoothstep blend into the
    # velocity heading (+ wiggle). A yaw jump at onset is camera/IMU-inconsistent (the
    # camera sees a rotation the gyro never reported) and breaks an already-initialized
    # (static-init) filter. 3A keeps the original jump (dynamic init starts later;
    # validated numbers).
    if not _moving(t):
        return np.pi / 2
    tc = _tc(t)
    v = _pva(t)[1]
    head = np.arctan2(v[1], v[0]) + A_yaw * np.sin(w_yaw * tc)
    if not args.live_profile:
        return head
    s = min(tc / 1.0, 1.0); s = 3 * s**2 - 2 * s**3
    d = (head - np.pi / 2 + np.pi) % (2 * np.pi) - np.pi
    return np.pi / 2 + s * d
true_q = lambda t: np.array([np.cos(_yaw(t) / 2), 0, 0, np.sin(_yaw(t) / 2)])
def omega(t):
    if not _moving(t):
        return np.zeros(3)
    if not args.live_profile:          # 3A: original analytic heading rate (validated)
        _, v, a = _pva(t)
        return np.array([0.0, 0.0, (v[0] * a[1] - v[1] * a[0]) / (v[0]**2 + v[1]**2 + 1e-6)])
    h = 1e-4
    d = (_yaw(t + h) - _yaw(t - h) + np.pi) % (2 * np.pi) - np.pi
    return np.array([0.0, 0.0, d / (2 * h)])

# non-repetitive noise texture (smooth random blobs: good KLT corners, no aliasing),
# passed to MuJoCo via the assets dict so no file is needed on disk
_tg = np.random.default_rng(7)
_base = _tg.integers(35, 225, (96, 96), dtype=np.uint8)
_tex = np.asarray(Image.fromarray(_base).resize((1024, 1024), Image.BILINEAR), dtype=np.uint8)
_buf = io.BytesIO(); Image.fromarray(np.stack([_tex] * 3, -1), "RGB").save(_buf, "PNG")
xml_path = os.path.join(os.path.dirname(__file__), "quad_payload_room.xml")
with open(xml_path) as _f:
    model = mujoco.MjModel.from_xml_string(_f.read(), {"noise.png": _buf.getvalue()})
data = mujoco.MjData(model)
renderer = mujoco.Renderer(model, args.height, args.width)
mid_quad = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quad")]
mid_load = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "payload")]

imu = IMUModel(ADIS16448, g=g, seed=0)
dt_imu = ADIS16448.dt
cam_every = int(round((1.0 / 30.0) / dt_imu))
steps = int(args.seconds / dt_imu)

f_imu = open(os.path.join(OUT, "imu0.csv"), "w"); f_imu.write("#t_ns,wx,wy,wz,ax,ay,az\n")
f_gt = open(os.path.join(OUT, "groundtruth.txt"), "w"); f_gt.write("# t(s) tx ty tz qx qy qz qw\n")
f_cam = open(os.path.join(OUT, "cam0.csv"), "w"); f_cam.write("#t_ns,filename\n")
nimg = 0
for k in range(steps):
    t = k * dt_imu; ns = int(round(t * 1e9))
    pT, qT = true_p(t), true_q(t)
    # IMU @ 200 Hz
    a_m, w_m = imu.measure(true_a(t), R_of(qT), omega(t), dt_imu)
    f_imu.write("%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n" % (ns, w_m[0], w_m[1], w_m[2], a_m[0], a_m[1], a_m[2]))
    # ground-truth pose (quad), OpenVINS/TUM order: t tx ty tz qx qy qz qw
    f_gt.write("%.9f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n"
               % (t, pT[0], pT[1], pT[2], qT[1], qT[2], qT[3], qT[0]))
    # camera @ 30 Hz
    if k % cam_every == 0:
        data.mocap_pos[mid_quad] = pT; data.mocap_quat[mid_quad] = qT
        data.mocap_pos[mid_load] = pT + np.array([0, 0, -l]); data.mocap_quat[mid_load] = [1, 0, 0, 0]
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera="onboard")
        rgb = renderer.render()
        gray = (0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]).astype(np.uint8)
        fn = "%d.png" % ns
        Image.fromarray(gray, "L").save(os.path.join(CAM, fn))
        f_cam.write("%d,%s\n" % (ns, fn)); nimg += 1
f_imu.close(); f_gt.close(); f_cam.close()

with open(os.path.join(OUT, "intrinsics.txt"), "w") as f:
    f.write("width %d\nheight %d\nfx %.4f\nfy %.4f\ncx %.1f\ncy %.1f\ndistortion radtan 0 0 0 0\n"
            % (args.width, args.height, fx, fy, cx, cy))
print("[3A] rendered %d images @30Hz, %d IMU @200Hz over %.0fs" % (nimg, steps, args.seconds))
print("[3A] camera (pinhole, no distortion): fx=fy=%.2f cx=%.1f cy=%.1f  %dx%d  fovy=%.0f"
      % (fx, cx, cy, args.width, args.height, args.fovy))
print("[3A] output -> %s  (cam0/, imu0.csv, groundtruth.txt, intrinsics.txt)" % OUT)
