"""Phase-3C.1 - validate the payload-in-image bearing (open loop). Sweeps the payload
swing angle x azimuth x quad attitude over the rendered scene, detects the payload in
each RGB frame, backprojects the centroid to a world bearing (using the TRUE attitude
here; in the loop it will be the estimated one) and compares with the true direction.

Reports detection rate and bearing error [deg] vs swing angle (the FoV edge appears as
detection loss -- the physical content of the perception constraint). Image-level M7/M12.

    py sim/m3c1_payload_bearing.py
"""
import os
import io
import numpy as np
import mujoco
from PIL import Image as PILImage
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of, qmul
from payload_detector import detect_payload, bearing_world

W, H, FOVY = 640, 480, 70.0
l = P.l
fy = (H / 2) / np.tan(np.deg2rad(FOVY) / 2); fx = fy
cx, cy = W / 2, H / 2
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# scene with the in-memory noise texture (same as render_flight / the live node)
tg = np.random.default_rng(7)
base = tg.integers(35, 225, (96, 96), dtype=np.uint8)
tex = np.asarray(PILImage.fromarray(base).resize((1024, 1024), PILImage.BILINEAR), dtype=np.uint8)
buf = io.BytesIO(); PILImage.fromarray(np.stack([tex] * 3, -1), "RGB").save(buf, "PNG")
with open(os.path.join(os.path.dirname(__file__), "quad_payload_room.xml")) as f:
    model = mujoco.MjModel.from_xml_string(f.read(), {"noise.png": buf.getvalue()})
data = mujoco.MjData(model)
renderer = mujoco.Renderer(model, H, W)
mid_q = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quad")]
mid_l = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "payload")]


def quat_rpy(roll, pitch, yaw):
    qr = np.array([np.cos(roll / 2), np.sin(roll / 2), 0, 0])
    qp = np.array([np.cos(pitch / 2), 0, np.sin(pitch / 2), 0])
    qy = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    return qmul(qy, qmul(qp, qr))


attitudes = [("level", quat_rpy(0, 0, np.pi / 2)),
             ("roll10", quat_rpy(np.deg2rad(10), 0, np.pi / 2)),
             ("pitch-10", quat_rpy(0, np.deg2rad(-10), np.pi / 2)),
             ("yaw45", quat_rpy(0, 0, np.deg2rad(45)))]
thetas = np.deg2rad(np.arange(0, 52, 4))
phis = np.deg2rad(np.arange(0, 360, 45))
pQ = np.array([0.0, 0.0, 1.5])
cam_off = np.array([0.0, 0.0, -0.03])

rows = []
for name, qQ in attitudes:
    R_wb = R_of(qQ)
    for th in thetas:
        for ph in phis:
            d = np.array([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), -np.cos(th)])
            pL = pQ + l * d
            data.mocap_pos[mid_q] = pQ; data.mocap_quat[mid_q] = qQ
            data.mocap_pos[mid_l] = pL; data.mocap_quat[mid_l] = [1, 0, 0, 0]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera="onboard")
            rgb = renderer.render()
            det = detect_payload(rgb)
            if det is None:
                rows.append((name, np.degrees(th), np.degrees(ph), np.nan))
                continue
            u, v, npx = det
            n_det = bearing_world(u, v, fx, fy, cx, cy, R_wb)
            p_cam = pQ + R_wb @ cam_off
            n_true = (pL - p_cam); n_true /= np.linalg.norm(n_true)
            err = np.degrees(np.arccos(np.clip(n_det @ n_true, -1, 1)))
            rows.append((name, np.degrees(th), np.degrees(ph), err))

errs = np.array([r[3] for r in rows])
det_ok = ~np.isnan(errs)
print("[3C.1] %d poses | detection rate %.1f%% | bearing error: mean %.3f deg, p95 %.3f deg, max %.3f deg"
      % (len(rows), 100 * det_ok.mean(), np.nanmean(errs), np.nanpercentile(errs, 95), np.nanmax(errs)))

# per swing angle
th_deg = np.array([r[1] for r in rows])
print("   swing   det-rate   mean-err [deg]")
for th in np.unique(th_deg):
    m = th_deg == th
    rate = det_ok[m].mean()
    print("   %4.0f     %5.1f%%      %s" % (th, 100 * rate,
          ("%.3f" % np.nanmean(errs[m])) if det_ok[m].any() else "  --"))

fig, ax = plt.subplots(1, 2, figsize=(10.5, 4))
for name, _ in attitudes:
    m = np.array([r[0] == name for r in rows])
    ax[0].plot(th_deg[m] + np.random.uniform(-.5, .5, m.sum()), errs[m], ".", ms=4, alpha=.6, label=name)
ax[0].set_xlabel("swing angle [deg]"); ax[0].set_ylabel("bearing error [deg]")
ax[0].set_title("Detected-bearing error"); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
ths = np.unique(th_deg); rates = [100 * det_ok[th_deg == th].mean() for th in ths]
ax[1].plot(ths, rates, "o-", color="#C0492F")
ax[1].set_xlabel("swing angle [deg]"); ax[1].set_ylabel("detection rate [%]")
ax[1].set_title("Detection vs FoV edge"); ax[1].grid(alpha=.3); ax[1].set_ylim(-5, 105)
fig.tight_layout()
out = os.path.join(ROOT, "figures", "m3c1_payload_bearing.png")
os.makedirs(os.path.dirname(out), exist_ok=True)
fig.savefig(out, dpi=130)
print("saved figures/m3c1_payload_bearing.png")
