"""Phase-3B co-simulation node: the image-level M14. Runs inside esvio:phase3b
alongside ov_msckf (one container, shared DDS graph).

  MuJoCo render (nadir cam) + synthetic IMU  ->  /cam0/image_raw + /imu0
  OpenVINS (separate process)                ->  /odomimu   (NOTE: no namespace)
  this node: NMPC on the OpenVINS estimate   ->  true 16-state taut plant -> render

Two phases:
  1. BOOTSTRAP (t < handoff): kinematic excitation flight (hover -> time-warped Lissajou,
     smooth yaw blend; all camera/IMU-consistent -- a yaw or velocity jump at onset breaks
     the live filter). OpenVINS static-inits during the 4 s hover (+ a sharp vertical pop).
  2. CLOSED LOOP (t >= handoff): align the OpenVINS frame to the world (4-DOF yaw+trans,
     once -- yaw is unobservable so OV's frame is arbitrary), hand the 16-state taut plant
     the analytic state, and run the M14 NMPC on the ESTIMATE: quad from OpenVINS odometry;
     payload from the bearing+taut KF whose bearing is DETECTED IN THE RENDERED IMAGE
     (Phase 3C: colour centroid -> pixel -> camera -> body -> world via the ESTIMATED
     attitude; no detection => no KF update, honest measurement loss). The plant is stepped
     by the NMPC control and the camera renders the PLANT -- control affects rendering
     affects estimation affects control.

Single-threaded SIM-TIME loop with large RELIABLE queues (the ~100 ms OSMesa render makes
the loop slower than real time; OpenVINS just sees a complete, correctly-timestamped
stream, as from a bag).

    MUJOCO_GL=osmesa python3 /src/sim/closed_loop_node.py [--seconds 34] [--handoff 14]
"""
import io
import os
import time
import argparse
import numpy as np
import casadi as ca
import mujoco
from PIL import Image as PILImage
from PIL import ImageDraw

import rclpy
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data

import sys
sys.path.insert(0, "/pkg")
from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of, qmul, yaw_of
from es_hpc_mpc.integrators import rk4_io
from es_hpc_mpc.dynamics.spatial import dynamics_omega, rhs as plant_rhs, step as plant_step
from es_hpc_mpc.sensors import IMUModel, ADIS16448
from es_hpc_mpc.estimation import QuadStateUKF, CableDirEKF
from es_hpc_mpc.perception import h_fov_ellipse_3d
from es_hpc_mpc.control.esclf import clf_terms_3d
from payload_detector import detect_payload, bearing_world   # sim/ is the script dir
from cosim_traj import make_traj
from nmpc_ipopt import build_nmpc, build_nmpc_slack

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=34.0)
ap.add_argument("--handoff", type=float, default=14.0)
ap.add_argument("--xml", default="/src/sim/quad_payload_room.xml")
ap.add_argument("--width", type=int, default=640)
ap.add_argument("--height", type=int, default=480)
ap.add_argument("--rate", type=float, default=1.0)
ap.add_argument("--kick", type=float, default=0.0, help="payload velocity kick [m/s] at --t-kick")
ap.add_argument("--t-kick", type=float, default=24.0)
ap.add_argument("--plant", choices=("taut16", "hybrid19"), default="taut16",
                help="true plant: taut16 = the 16-state control model (Phase-3 attribution: "
                     "plant = prediction model); hybrid19 = the 19-state taut/slack hybrid with "
                     "torque-level attitude + a body-rate inner loop (paper-faithful)")
ap.add_argument("--kw", type=float, default=100.0,
                help="body-rate inner-loop P gain [1/s] (hybrid19). The [f,omega] "
                     "abstraction assumes a FAST rate loop: 25 (40 ms lag) is stable on "
                     "truth feedback but marginal under live estimation noise; 100 (10 ms) is not.")
ap.add_argument("--kick-up", type=float, default=0.0,
                help="UPWARD payload-velocity kick [m/s] at --t-kick (slackens the cable; "
                     "exercises the hybrid guard/reset + the mode-scheduled NMPC; hybrid19)")
ap.add_argument("--step-force", type=float, default=0.0,
                help="external step force on the payload [N] (paper VI-B protocol: 0.5-0.7 N, "
                     "Fig. 4 uses 0.6 N). Sustained force, not an impulse -- mirrors clf_bench.py; "
                     "the analytic plant enters it as F/mL each tick over --step-dur")
ap.add_argument("--step-dur", type=float, default=0.5, help="step-force duration [s] (paper: 0.5 s)")
ap.add_argument("--step-dir", choices=("x", "z"), default="z",
                help="step-force direction (z = vertical, can slacken the cable -> hybrid transition; "
                     "x = lateral, the hardest direction for the FoV CBF)")
ap.add_argument("--t-step", type=float, default=24.0, help="step-force onset time [s]")
ap.add_argument("--cbf", action="store_true", help="FoV CBF in the NMPC (on the estimated payload)")
ap.add_argument("--hard-cbf", action="store_true",
                help="enforce the FoV CBF as a HARD constraint (paper form; no slack)")
ap.add_argument("--log", default="", help="CSV time-series log path (paper-style results)")
ap.add_argument("--hover", type=float, default=4.0,
                help="bootstrap hover length [s] (2.5 is enough with a calib-fixed config)")
ap.add_argument("--flat", action="store_true",
                help="constant-altitude flight (paper-faithful; needs the 3D-structured scene)")
ap.add_argument("--outdir", default="",
                help="self-contained run dir: writes log.csv + meta.json + run.md there")
ap.add_argument("--preview", type=float, default=0.0,
                help="write preview_cam/room.jpg into --outdir at this rate [Hz] (live previews)")
ap.add_argument("--solver", choices=("ipopt", "acados"), default="ipopt",
                help="NMPC backend: ipopt (paper baseline) or acados (SQP+HPIPM, ~10x faster)")
ap.add_argument("--no-clf", action="store_true",
                help="disable the ES-CLF constraint (the legacy 3C controller)")
ap.add_argument("--swing-damp", type=float, default=0.0,
                help="legacy swing-damping cost weight (3C.3 used 6.0; superseded by the ES-CLF)")
ap.add_argument("--gamma", type=float, default=0.8, help="ES-CLF decay rate")
ap.add_argument("--rho", type=float, default=2e3, help="ES-CLF slack penalty")
ap.add_argument("--record", action="store_true",
                help="write video.mp4 into --outdir (cam | observer side by side, at the --preview rate)")
ap.add_argument("--quad-filter", choices=("odom", "ukf"), default="odom",
                help="quad state to the NMPC: odom = the held OpenVINS odometry (ZOH, legacy); "
                     "ukf = the paper's UKF (Sec. V.1) fusing the aligned odometry with the IMU @200 Hz")
ap.add_argument("--payload-filter", choices=("kf", "xi"), default="kf",
                help="payload estimator: kf = the camera-anchored CV KF (legacy); xi = the paper's "
                     "cable-direction EKF (eq. 32-34), taut dynamics driven by (f, q-hat), slack-gated "
                     "to the CV KF")
ap.add_argument("--detector", choices=("blob", "paper"), default="blob",
                help="taut/slack detector (hybrid19): blob = the coarse blob-size band (0.75/0.85 l, "
                     "0.2 s dwell); paper = the eq.-35 distance detector on the blob-range cable "
                     "length (eps=0.05, LPF tau=0.03 s, hysteresis band 0.02 m, no dwell)")
args = ap.parse_args()

# one disturbance-window anchor shared by kick / kick-up / step-force (step-force
# takes precedence when combined, matching clf_bench.py); the recovery metrics below
# (peak track error, detection misses) key off T_DIST .. T_DIST+3 s
DISTURBED = bool(args.kick or args.kick_up or args.step_force)
T_DIST = args.t_step if args.step_force else args.t_kick

W, H = args.width, args.height
FY = (H / 2) / np.tan(np.deg2rad(70.0) / 2); FX = FY      # render pinhole (fovy 70)
CX, CY = W / 2, H / 2
CAM_OFF = np.array([0.0, 0.0, -0.03])   # nadir camera in the body frame (quad_payload_room.xml)
TU_CAM, TV_CAM = (W / 2) / FX, (H / 2) / FY               # true FoV ellipse half-tangents
g, l = P.g, P.l
f_hover = P.f_hover; f_max = 2 * f_hover; wmax = 3.0
DT = ADIS16448.dt                       # 1/200 s
CAM_EVERY = int(round((1.0 / 30.0) / DT))
CTRL_EVERY = int(round(0.05 / DT))      # NMPC @ 20 Hz
e3 = np.array([0.0, 0.0, 1.0])

# ---------------- bootstrap excitation (camera/IMU-consistent) ----------------
# shared with the standalone bench: ONE definition in cosim_traj.py
_traj = make_traj(hover=args.hover, flat=args.flat)
pva, yaw_ref = _traj["pva"], _traj["yaw_ref"]
quat_ref, omega_ref = _traj["quat_ref"], _traj["omega_ref"]
Ax, Ay, Az = _traj["Ax"], _traj["Ay"], _traj["Az"]


def main():
    rclpy.init()
    node = rclpy.create_node("cosim")
    qos_imu = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=6000)
    qos_img = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=400)
    pub_img = node.create_publisher(Image, "/cam0/image_raw", qos_img)
    pub_imu = node.create_publisher(Imu, "/imu0", qos_imu)
    odom = {"p": None, "q": None, "vb": None, "t": None, "n": 0}

    def odom_cb(msg):
        odom["p"] = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
        qq = msg.pose.pose.orientation
        odom["q"] = np.array([qq.w, qq.x, qq.y, qq.z])
        tw = msg.twist.twist.linear
        odom["vb"] = np.array([tw.x, tw.y, tw.z])      # twist is in the child (IMU) frame
        odom["t"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        odom["n"] += 1
    node.create_subscription(Odometry, "/odomimu", odom_cb, qos_profile_sensor_data)

    tg = np.random.default_rng(7)
    base = tg.integers(35, 225, (96, 96), dtype=np.uint8)
    tex = np.asarray(PILImage.fromarray(base).resize((1024, 1024), PILImage.BILINEAR), dtype=np.uint8)
    buf = io.BytesIO(); PILImage.fromarray(np.stack([tex] * 3, -1), "RGB").save(buf, "PNG")
    with open(args.xml) as f:
        model = mujoco.MjModel.from_xml_string(f.read(), {"noise.png": buf.getvalue()})
    data = mujoco.MjData(model); renderer = mujoco.Renderer(model, H, W)
    mid_q = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quad")]
    mid_l = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "payload")]
    mid_c = model.body_mocapid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cable")]
    imu = IMUModel(ADIS16448, g=g, seed=0)

    # preallocated messages, mutated per step: rclpy message construction (header,
    # vectors, 3x9 covariances) costs more than filling the fields at 200 Hz; the
    # published bytes are identical (publish() serialises synchronously, reuse is safe)
    im_msg = Imu(); im_msg.header.frame_id = "imu0"
    im_msg.orientation.w = 1.0; im_msg.orientation_covariance[0] = -1.0
    im_st = im_msg.header.stamp
    im_av = im_msg.angular_velocity; im_la = im_msg.linear_acceleration
    img_msg = Image(); img_msg.header.frame_id = "cam0"
    img_msg.height = H; img_msg.width = W; img_msg.encoding = "mono8"
    img_msg.is_bigendian = 0; img_msg.step = W
    img_st = img_msg.header.stamp
    # the rosidl uint8[] SETTER validates element-wise (~16 ms per 640x480 frame!);
    # assign the buffer once and write frames in place through a numpy view instead
    img_msg.data = bytes(H * W)
    img_buf = np.frombuffer(img_msg.data, dtype=np.uint8)

    # Live previews: every 1/--preview s write preview_cam.jpg (the onboard render +
    # detection overlay) and preview_room.jpg (a fixed observer camera; geom group 3
    # enables the visual-only cable, which the onboard/VIO render never sees).
    prev_every = max(1, int(round(30.0 / args.preview))) * CAM_EVERY \
        if (args.preview > 0 and args.outdir) else 0
    if prev_every:
        renderer_obs = mujoco.Renderer(model, 300, 400)
        opt_obs = mujoco.MjvOption(); opt_obs.geomgroup[3] = 1

        def write_preview(name, im):
            tmp = os.path.join(args.outdir, name + ".tmp")
            im.save(tmp, "JPEG", quality=82)
            os.replace(tmp, os.path.join(args.outdir, name))   # atomic for UNC readers

    rec = None
    if args.record and prev_every:
        import imageio
        rec = imageio.get_writer(os.path.join(args.outdir, "video.mp4"),
                                 fps=max(1, int(round(args.preview))), codec="libx264",
                                 quality=8, macro_block_size=1)
    elif args.record:
        print("[cosim] --record ignored (needs --preview > 0 and --outdir)", flush=True)

    anm = None; anm_slk = None
    if args.solver == "acados":
        from nmpc_acados import AcadosNMPC          # sim/ is the script dir
        anm = AcadosNMPC(use_cbf=args.cbf, use_clf=not args.no_clf, swing_w=args.swing_damp,
                         gamma=args.gamma, rho=args.rho, hard_cbf=args.hard_cbf)
        if args.plant == "hybrid19":
            anm_slk = AcadosNMPC(mode="slack", use_clf=not args.no_clf,
                                 gamma=args.gamma, rho=args.rho)
        f_dyn = dynamics_omega(P)
        rk4 = lambda x, u, dt: rk4_io(f_dyn, x, u, dt)
        N, dtc = anm.N, anm.dt
    else:
        nmpc = build_nmpc(use_cbf=args.cbf, use_clf=not args.no_clf,
                          swing_w=args.swing_damp, gamma=args.gamma, rho=args.rho,
                          hard_cbf=args.hard_cbf)
        f_dyn = nmpc["f_dyn"]; rk4 = nmpc["rk4"]; N = nmpc["N"]; dtc = nmpc["dt"]
    clf_log = clf_terms_3d(f_dyn)       # V(t) on the TRUE state, logged for every controller
    # mode-scheduled hybrid controller (M15/paper): a slack-mode NMPC (payload ballistic,
    # quad regulated to the catch point, V_qa CLF) the loop switches to on the ESTIMATED
    # mode -- on both backends (ipopt: build_nmpc_slack; acados: mode="slack" solver).
    nmpc_slk = None
    if args.plant == "hybrid19" and anm is None:
        nmpc_slk = build_nmpc_slack(use_clf=not args.no_clf, gamma=args.gamma, rho=args.rho)

    # closed-loop state (set at handoff)
    x = None                      # 16-state mirror of the true plant [pQ, vQ, q, pL, vL]
    y19 = None; s_true = 1        # hybrid19 plant: 19-state [pQ, vQ, q, w, pL, vL] + mode
    tau_cur = np.zeros(3)         # inner-loop torque (hybrid19)
    u0 = np.array([f_hover, 0, 0, 0])
    align = None                  # dict(Rz, pz, qz): OV frame -> world (4-DOF)
    r_hat = -l * e3; rd_hat = np.zeros(3)
    Pr = np.diag([1e-3] * 3 + [1e-2] * 3)
    # paper-faithful estimators (Sec. V), instantiated at handoff when requested:
    # quad UKF on the aligned odometry + IMU; cable-direction EKF on (f, q-hat).
    # The CV KF above ALWAYS runs: it is the slack fallback of the xi-EKF and the
    # reference twin in the logs.
    ukf = None; cekf = None
    odom_seen = 0                 # last odometry message consumed by the UKF
    ylq_prev = None               # previous x_L^Q measurement (finite-diff velocity)
    s_hat_sw = 0                  # detected-mode switches (chatter metric)
    Xg = None; Ug = None
    nmpc_fail = 0; nmpc_tot = 0
    det_n = 0; det_miss = 0
    kick_maxerr = [0.0]; kick_miss = [0]
    track_err = []; est_err = []
    # image-level taut/slack detection (M8 LPF+hysteresis on the blob-size range):
    # the blob pixel count gives a camera range d = c/sqrt(n_px); c self-calibrates
    # against the taut-prior range over the first taut second of the closed loop.
    # The blob-area range is shading-noisy (~+-25% peaks while swinging), so the
    # detector is deliberately coarse: LPF 0.1 s, slack < 0.75 l / taut > 0.85 l,
    # 0.2 s dwell -- the true slack signal (kick-up) is ~0.5 l, far outside the band
    s_hat = 1; blob_c = None; blob_cal = []; d_filt = l; s_hat_t = -1e9
    mode_sw = 0; slack_ticks = 0; ctl_mode = 1

    log_path = args.log
    if args.outdir:
        os.makedirs(args.outdir, exist_ok=True)
        log_path = os.path.join(args.outdir, "log.csv")
    flog = None
    if log_path:
        if os.path.dirname(log_path):
            os.makedirs(os.path.dirname(log_path), exist_ok=True)
        flog = open(log_path, "w")
        flog.write("# t,phase,track_err,est_err,h_fov,det,u,v,V,mode\n")
    handoff_info = {"t": None, "dpsi_deg": None}
    wall_start = time.time()

    steps = int(args.seconds / DT)
    t0 = time.time()
    for k in range(steps):
        t = k * DT

        # ---- world state for sensing/rendering: kinematic (phase 1) or plant (phase 2)
        if x is None:
            pQ, vQ, aQ = pva(t)
            qQ = quat_ref(t); omg = omega_ref(t)
            pL = pQ - l * e3
        else:
            pQ = x[0:3]; vQ = x[3:6]; qQ = x[6:10]; pL = x[10:13]
            if y19 is None:
                xdot = np.array(f_dyn(x, ca.DM(u0))).flatten()
                aQ = xdot[3:6]; omg = u0[1:4]
            else:
                # body-rate inner loop (the [f, omega] abstraction made explicit):
                # feedback-linearising P loop on the TRUE rate, torque-level attitude
                omg = y19[10:13]
                tau_cur = P.J @ (args.kw * (u0[1:4] - omg)) + np.cross(omg, P.J @ omg)
                aQ = plant_rhs(y19, u0[0], tau_cur, s_true, P)[3:6]

        # ---- IMU @ 200 Hz (from the true motion, phase-agnostic)
        a_m, w_m = imu.measure(aQ, R_of(qQ), omg, DT)
        im_st.sec = int(t); im_st.nanosec = int(round((t - int(t)) * 1e9))
        im_av.x = float(w_m[0]); im_av.y = float(w_m[1]); im_av.z = float(w_m[2])
        im_la.x = float(a_m[0]); im_la.y = float(a_m[1]); im_la.z = float(a_m[2])
        pub_imu.publish(im_msg)

        # ---- camera @ 30 Hz (renders the CURRENT true state)
        det_uv = None
        if k % CAM_EVERY == 0:
            data.mocap_pos[mid_q] = pQ; data.mocap_quat[mid_q] = qQ
            data.mocap_pos[mid_l] = pL; data.mocap_quat[mid_l] = [1, 0, 0, 0]
            if prev_every:                  # pose the observer-only cable along quad->payload
                dvec = pQ - pL; dz = dvec / max(np.linalg.norm(dvec), 1e-9)
                axc = np.cross(e3, dz); sc = np.linalg.norm(axc)
                qc = np.array([1.0, 0, 0, 0])
                if sc > 1e-8:
                    ang = np.arctan2(sc, float(dz[2])); axc = axc / sc
                    qc = np.concatenate([[np.cos(ang / 2)], axc * np.sin(ang / 2)])
                data.mocap_pos[mid_c] = (pQ + pL) / 2; data.mocap_quat[mid_c] = qc
            mujoco.mj_forward(model, data); renderer.update_scene(data, camera="onboard")
            rgb = renderer.render()
            det_uv = detect_payload(rgb)            # Phase 3C: payload detection on the RGB
            gray = (0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]).astype(np.uint8)
            img_st.sec = int(t); img_st.nanosec = int(round((t - int(t)) * 1e9))
            img_buf[:] = gray.reshape(-1)
            pub_img.publish(img_msg)
            if prev_every and k % prev_every == 0:
                im = PILImage.fromarray(rgb).resize((400, 300), PILImage.BILINEAR)
                dr = ImageDraw.Draw(im)
                dr.ellipse((0, 0, 399, 299), outline=(215, 215, 215))
                if det_uv is not None:
                    uu, vv = det_uv[0] * 400.0 / W, det_uv[1] * 300.0 / H
                    dr.line((uu - 8, vv, uu + 8, vv), fill=(255, 60, 40), width=2)
                    dr.line((uu, vv - 8, uu, vv + 8), fill=(255, 60, 40), width=2)
                write_preview("preview_cam.jpg", im)
                renderer_obs.update_scene(data, camera="observer", scene_option=opt_obs)
                im2 = PILImage.fromarray(renderer_obs.render())
                ImageDraw.Draw(im2).text((5, 4), "t=%.1f s  %s" % (t, "boot" if x is None else "closed loop"),
                                         fill=(255, 230, 60))
                write_preview("preview_room.jpg", im2)
                if rec is not None:                 # same instants -> perfectly synced
                    rec.append_data(np.hstack([np.asarray(im), np.asarray(im2)]))

        rclpy.spin_once(node, timeout_sec=0.0)

        # ---- handoff: align the OV frame and switch to the plant + NMPC
        if x is None and t >= args.handoff and odom["p"] is not None:
            dpsi = yaw_ref(t) - yaw_of(odom["q"])
            cz, sz = np.cos(dpsi), np.sin(dpsi)
            Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
            qz = np.array([np.cos(dpsi / 2), 0, 0, np.sin(dpsi / 2)])
            pz = pva(t)[0] - Rz @ odom["p"]
            align = dict(Rz=Rz, pz=pz, qz=qz)
            pQ0, vQ0, _ = pva(t)
            x = np.concatenate([pQ0, vQ0, quat_ref(t), pQ0 - l * e3, vQ0])
            if args.plant == "hybrid19":
                y19 = np.concatenate([x[0:3], x[3:6], x[6:10], omega_ref(t), x[10:13], x[13:16]])
            Xg = np.tile(x.reshape(-1, 1), N + 1); Ug = np.tile([f_hover, 0, 0, 0], (N, 1)).T
            if args.quad_filter == "ukf":   # paper Sec. V.1: UKF in the aligned world frame
                ukf = QuadStateUKF(ADIS16448, g=g, p0=pQ0, v0=vQ0, q0=quat_ref(t))
                odom_seen = odom["n"]
            if args.payload_filter == "xi":  # paper eq. 32-34 (taut at handoff by construction)
                cekf = CableDirEKF(P)
            handoff_info["t"] = t; handoff_info["dpsi_deg"] = float(np.degrees(dpsi))
            print("[cosim] t=%.1f HANDOFF: frame aligned (dpsi=%.1f deg), NMPC takes over"
                  % (t, np.degrees(dpsi)), flush=True)

        # ---- phase 2: estimate + NMPC + plant step
        if x is not None:
            # quad estimate: held OpenVINS odometry (legacy ZOH) or the paper's UKF
            # (Sec. V.1) -- strap-down sigma propagation on THIS tick's IMU sample,
            # corrected by each new aligned odometry message. The VIO output is
            # treated as a white measurement, exactly as the paper's UKF does.
            if ukf is not None:
                ukf.predict(a_m, w_m, DT)
                if odom["n"] > odom_seen:
                    odom_seen = odom["n"]
                    ukf.update(align["pz"] + align["Rz"] @ odom["p"],
                               align["Rz"] @ (R_of(odom["q"]) @ odom["vb"]),
                               qmul(align["qz"], odom["q"]))
                pQh, vQh, qh = ukf.p, ukf.v, ukf.q
            else:
                pQh = align["pz"] + align["Rz"] @ odom["p"]
                qh = qmul(align["qz"], odom["q"])
                vQh = align["Rz"] @ (R_of(odom["q"]) @ odom["vb"])
            # cable-direction EKF (paper eq. 33): taut prediction driven by the held
            # thrust command and the estimated attitude, gated off while slack
            if cekf is not None and s_hat == 1:
                cekf.predict(u0[0], qh, DT)
            # payload bearing+taut KF (M14): predict @200 Hz, update @30 Hz
            r_hat_p = r_hat + rd_hat * DT
            F = np.eye(6); F[0:3, 3:6] = np.eye(3) * DT
            Pr[:] = F @ Pr @ F.T + np.diag([0] * 3 + [4.0 * DT] * 3)
            r_hat = r_hat_p
            if k % CAM_EVERY == 0:
                if det_uv is not None:
                    # Phase 3C: bearing from PIXELS, world via the ESTIMATED attitude --
                    # no truth anywhere in the measurement chain. The bearing is anchored
                    # at the CAMERA (3 cm below the body origin): pL = pQ + c + d n with
                    # c = R cam_off; in the taut mode the prior |pL - pQ| = l fixes the
                    # camera range d; in the (detected) slack mode the prior is invalid
                    # and the range comes from the blob size instead (d = c_blob/sqrt(px)).
                    u_px, v_px, n_px = det_uv
                    n_meas = bearing_world(u_px, v_px, FX, FY, CX, CY, R_of(qh))
                    c_off = R_of(qh) @ CAM_OFF
                    b_nc = float(n_meas @ c_off)
                    d_taut = -b_nc + np.sqrt(max(b_nc**2 + l**2 - float(c_off @ c_off), 0.0))
                    d_rng, sig = d_taut, 0.01 * l
                    if y19 is not None:             # hybrid plant: image-level mode detection
                        if blob_c is None:          # self-calibrate on the first taut second
                            blob_cal.append(d_taut * np.sqrt(n_px))
                            if len(blob_cal) >= 30:
                                blob_c = float(np.median(blob_cal))
                        else:
                            d_blob = blob_c / np.sqrt(n_px)
                            d_cable = float(np.linalg.norm(c_off + d_blob * n_meas))
                            s_prev = s_hat
                            if args.detector == "paper":
                                # eq. 35 on the measured cable length: eps=0.05, the M8
                                # LPF tau=0.03 s + 0.02 m hysteresis band, no dwell
                                d_filt += ((1.0 / 30.0) / (0.03 + 1.0 / 30.0)) * (d_cable - d_filt)
                                if s_hat == 1 and d_filt < l - 0.05:
                                    s_hat = 0
                                elif s_hat == 0 and d_filt > l - 0.05 + 0.02:
                                    s_hat = 1
                            else:
                                # coarse blob-noise-robust knobs (fidelity-pass lesson:
                                # the blob range peaks +-25% while swinging)
                                d_filt += ((1.0 / 30.0) / (0.10 + 1.0 / 30.0)) * (d_cable - d_filt)
                                if t - s_hat_t >= 0.2:
                                    if s_hat == 1 and d_filt < 0.75 * l:
                                        s_hat = 0; s_hat_t = t
                                    elif s_hat == 0 and d_filt > 0.85 * l:
                                        s_hat = 1; s_hat_t = t
                            if s_hat != s_prev:     # gate the xi-EKF across the switch
                                s_hat_sw += 1
                                if cekf is not None:
                                    if s_hat == 0:
                                        cekf.inflate(); ylq_prev = None
                                    else:
                                        cekf.reinit(r_hat / max(np.linalg.norm(r_hat), 1e-9),
                                                    rd_hat / l)
                            if s_hat == 0:          # slack: bearing + blob range, coarser
                                d_rng, sig = d_blob, 0.05 * l
                    r_meas = c_off + d_rng * n_meas
                    Hm = np.zeros((3, 6)); Hm[:, 0:3] = np.eye(3)
                    Rm = np.eye(3) * sig ** 2
                    S = Hm @ Pr @ Hm.T + Rm; Kg = Pr @ Hm.T @ np.linalg.inv(S)
                    ds = Kg @ (r_meas - r_hat)
                    r_hat = r_hat + ds[0:3]; rd_hat = rd_hat + ds[3:6]
                    Pr[:] = (np.eye(6) - Kg @ Hm) @ Pr
                    # xi-EKF measurement (paper eq. 34): x_L^Q from the same detection;
                    # the velocity row by finite-differencing CONSECUTIVE body-frame
                    # measurements (d/dt(R^T r) = R^T rdot - w x R^T r, the eq.-34 form)
                    if cekf is not None and s_hat == 1:
                        ylq = R_of(qh).T @ r_meas
                        if ylq_prev is not None and (k - ylq_prev[1]) == CAM_EVERY:
                            yd = (ylq - ylq_prev[0]) / (CAM_EVERY * DT)
                            cekf.update(np.concatenate([ylq, yd]), qh, w_m=w_m)
                        else:
                            cekf.update(ylq, qh)
                        ylq_prev = (ylq, k)
                    det_n += 1
                else:                               # honest measurement loss: predict-only
                    det_miss += 1
                    ylq_prev = None
            if cekf is not None and s_hat == 1:     # paper eq. 4 on the estimated direction
                pLh, vLh = cekf.payload_state(pQh, vQh)
            else:                                   # CV KF (legacy, and the slack fallback)
                pLh, vLh = pQh + r_hat, vQh + rd_hat
            x_hat = np.concatenate([pQh, vQh, qh, pLh, vLh])

            if k % CTRL_EVERY == 0:
                tw = t + np.arange(N + 1) * dtc
                pvas = [pva(s) for s in tw]
                PRv = np.array([pp[0] - l * e3 for pp in pvas]).T
                VRv = np.array([pp[1] for pp in pvas]).T
                ARv = np.array([pp[2] for pp in pvas[:N]]).T
                nmpc_tot += 1
                # mode-scheduled controller (M15): taut NMPC in the taut basin, the
                # V_qa slack NMPC while the ESTIMATED mode is slack; on a switch the
                # other solver's rolled warm start is meaningless -> re-tile cold
                has_slk = (nmpc_slk is not None) or (anm_slk is not None)
                want = 1 if (s_hat == 1 or not has_slk) else 0
                if want != ctl_mode:
                    ctl_mode = want
                    Xg = np.tile(x_hat.reshape(-1, 1), N + 1)
                    Ug = np.tile([f_hover, 0, 0, 0], (N, 1)).T
                    print("[cosim] t=%.2f CTRL: %s NMPC takes over"
                          % (t, "taut" if ctl_mode == 1 else "slack"), flush=True)
                if anm is not None:                 # acados: warm solve + cold retry inside
                    act_a = anm if ctl_mode == 1 else anm_slk
                    Xg, Ug, ok = act_a.step(x_hat, PRv, VRv, ARv, Xg, Ug)
                    if ok:
                        u0 = Ug[:, 0]
                    else:
                        nmpc_fail += 1
                else:
                    act = nmpc if ctl_mode == 1 else nmpc_slk
                    o = act["opti"]
                    o.set_value(act["x0p"], x_hat); o.set_value(act["PR"], PRv); o.set_value(act["VR"], VRv)
                    o.set_value(act["AR"], ARv)
                    o.set_initial(act["X"], Xg); o.set_initial(act["U"], Ug)
                    try:
                        s = o.solve(); Xg = s.value(act["X"]); Ug = s.value(act["U"]); u0 = Ug[:, 0]
                    except RuntimeError:
                        # M15 lesson: after a violent transient the rolled warm start is stale
                        # -> retry once from a cold start before holding the previous input
                        try:
                            o.set_initial(act["X"], np.tile(x_hat.reshape(-1, 1), N + 1))
                            o.set_initial(act["U"], np.tile([f_hover, 0, 0, 0], (N, 1)).T)
                            s = o.solve(); Xg = s.value(act["X"]); Ug = s.value(act["U"]); u0 = Ug[:, 0]
                        except RuntimeError:
                            nmpc_fail += 1
                Xg = np.roll(Xg, -1, axis=1); Xg[:, -1] = Xg[:, -2]; Ug = np.roll(Ug, -1, axis=1)

            # step the TRUE plant under the held control
            if y19 is None:                 # taut16: plant = the prediction model
                xx = ca.DM(x)
                for _ in range(2):
                    xx = rk4(xx, ca.DM(u0), DT / 2)
                x = np.array(xx).flatten(); x[6:10] /= np.linalg.norm(x[6:10])
            else:                           # hybrid19: guard/reset inside plant_step
                omg_p = y19[10:13]          # fresh inner-loop torque from the CURRENT u0
                tau_cur = P.J @ (args.kw * (u0[1:4] - omg_p)) + np.cross(omg_p, P.J @ omg_p)
                y19, s_new = plant_step(y19, u0[0], tau_cur, s_true, DT, P, nss=2)
                if s_new != s_true:
                    mode_sw += 1
                    print("[cosim] t=%.2f MODE: %s" % (t, "taut->SLACK" if s_new == 0
                          else "slack->TAUT (impact reset)"), flush=True)
                s_true = s_new
                slack_ticks += (s_true == 0)
                x = np.concatenate([y19[0:3], y19[3:6], y19[6:10], y19[13:16], y19[16:19]])
            if args.kick and abs(t - args.t_kick) < DT / 2:
                x[13] += args.kick          # lateral payload-velocity kick (world x)
                if y19 is not None:
                    y19[16] += args.kick
                print("[cosim] t=%.1f KICK: payload vx += %.1f m/s" % (t, args.kick), flush=True)
            if args.kick_up and abs(t - args.t_kick) < DT / 2:
                x[15] += args.kick_up       # upward payload kick -> the cable goes slack
                if y19 is not None:
                    y19[18] += args.kick_up
                print("[cosim] t=%.1f KICK-UP: payload vz += %.1f m/s" % (t, args.kick_up), flush=True)
            if args.step_force and args.t_step <= t < args.t_step + args.step_dur:
                # paper VI-B step force on the payload (F/mL each tick over --step-dur);
                # the plant is analytic, so the force enters as an acceleration on vL --
                # this is the same injection as clf_bench.py, now with VIO in the loop
                dv = args.step_force / P.mL * DT
                i = 13 if args.step_dir == "x" else 15
                x[i] += dv
                if y19 is not None:
                    y19[16 + (0 if args.step_dir == "x" else 2)] += dv
                if abs(t - args.t_step) < DT / 2:
                    print("[cosim] t=%.1f STEP-FORCE: %.2f N (%s) for %.2f s" %
                          (t, args.step_force, args.step_dir, args.step_dur), flush=True)
            track_err.append(float(np.linalg.norm(x[10:13] - (pva(t)[0] - l * e3))))
            est_err.append(float(np.linalg.norm(pQh - x[0:3])))
            if DISTURBED and T_DIST <= t <= T_DIST + 3.0:
                kick_maxerr[0] = max(kick_maxerr[0], track_err[-1])
                if k % CAM_EVERY == 0 and det_uv is None:
                    kick_miss[0] += 1

        if flog is not None and k % CAM_EVERY == 0:
            # paper-style time series @30 Hz: the rendered (pre-step) state + this frame's
            # detection; h on the TRUE camera ellipse; V = the ES-CLF value on the TRUE
            # state vs the current reference (the paper's Lyapunov certificate, logged
            # for every controller so runs are comparable)
            hT = h_fov_ellipse_3d(np.concatenate([pQ, vQ, qQ, pL, np.zeros(3)]), TU_CAM, TV_CAM)
            uu, vv = (det_uv[0], det_uv[1]) if det_uv is not None else (np.nan, np.nan)
            pr_t, vr_t, ar_t = pva(t)
            xs = np.concatenate([pQ, vQ, qQ, pL, vQ if x is None else x[13:16]])
            Vt = float(clf_log(xs, u0, pr_t - l * e3, vr_t, ar_t)[0])
            flog.write("%.4f,%d,%.6f,%.6f,%.6f,%d,%.2f,%.2f,%.6f,%d\n"
                       % (t, 0 if x is None else 1,
                          track_err[-1] if (x is not None and track_err) else np.nan,
                          est_err[-1] if (x is not None and est_err) else np.nan,
                          hT, 0 if det_uv is None else 1, uu, vv, Vt, s_true))

        if k % 400 == 0:
            phase = "boot" if x is None else "CLOSED"
            extra = ""
            if x is not None and track_err:
                extra = "track=%.2fcm est=%.2fcm" % (track_err[-1] * 100, est_err[-1] * 100)
            print("[cosim] t=%.1f [%s] odom=%d %s" % (t, phase, odom["n"], extra), flush=True)

        target = t0 + (k + 1) * DT / args.rate
        dtw = target - time.time()
        if dtw > 0:
            time.sleep(dtw)

    te = np.array(track_err); ee = np.array(est_err)
    n_settle = min(len(te), int(2.0 / DT))      # skip the 2 s after handoff
    rmse_trk = float(np.sqrt(np.mean(te[n_settle:] ** 2))) if len(te) > n_settle else None
    rmse_est = float(np.sqrt(np.mean(ee[n_settle:] ** 2))) if len(te) > n_settle else None
    print("[cosim] DONE. odom=%d | NMPC fails %d/%d | payload detected %d/%d frames"
          % (odom["n"], nmpc_fail, nmpc_tot, det_n, det_n + det_miss), flush=True)
    if args.plant == "hybrid19":
        print("[cosim] HYBRID plant: %d mode switches | %.2f s slack" % (mode_sw, slack_ticks * DT), flush=True)
    if DISTURBED:
        print("[cosim] DISTURBANCE window (%.0f-%.0fs): detection misses=%d, max track err=%.3f m  [cbf=%s]"
              % (T_DIST, T_DIST + 3, kick_miss[0], kick_maxerr[0], args.cbf), flush=True)
    if rec is not None:
        rec.close(); print("[cosim] video -> %s/video.mp4" % args.outdir, flush=True)
    if flog is not None:
        flog.close(); print("[cosim] log -> %s" % log_path, flush=True)
    if rmse_trk is not None:
        print("[cosim] CLOSED LOOP (post-settle): payload tracking RMSE=%.3f m | quad est err RMSE=%.3f m"
              % (rmse_trk, rmse_est), flush=True)

    if args.outdir:                       # self-contained run record (meta.json + run.md)
        import json
        from datetime import datetime, timezone
        kicked = DISTURBED
        results = {"odom_msgs": odom["n"], "nmpc_fail": nmpc_fail, "nmpc_total": nmpc_tot,
                   "payload_detected": det_n, "payload_missed": det_miss,
                   "handoff_t_s": handoff_info["t"], "align_dpsi_deg": handoff_info["dpsi_deg"],
                   "rmse_payload_tracking_m": rmse_trk, "rmse_quad_estimation_m": rmse_est,
                   "kick_window_misses": kick_miss[0] if kicked else None,
                   "kick_window_max_err_m": kick_maxerr[0] if kicked else None,
                   "mode_switches": mode_sw if args.plant == "hybrid19" else None,
                   "slack_time_s": round(slack_ticks * DT, 3) if args.plant == "hybrid19" else None,
                   "detected_mode_switches": s_hat_sw if args.plant == "hybrid19" else None}
        meta = {"run": {"finished_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                        "wall_duration_s": round(time.time() - wall_start, 1)},
                "args": vars(args),
                "trajectory": {"type": "hover + vertical pop + time-warped Lissajou (figure-8), smooth yaw",
                               "hover_s": args.hover, "flat_altitude": bool(args.flat),
                               "Ax": Ax, "Ay": Ay, "Az": Az, "x_period_s": 20.0},
                "estimator": "OpenVINS live (mono nadir cam %dx%d@30Hz + ADIS16448 IMU @200Hz)" % (W, H)
                             + (" + quad UKF (paper Sec. V.1)" if args.quad_filter == "ukf" else " (ZOH)")
                             + (" + cable-direction EKF (paper eq. 32-34)" if args.payload_filter == "xi"
                                else " + camera-anchored CV KF")
                             + (", detector=%s" % args.detector if args.plant == "hybrid19" else ""),
                "plant": ("16-state taut control model (plant = prediction model)"
                          if args.plant == "taut16" else
                          "19-state hybrid taut/slack plant, torque attitude + body-rate "
                          "inner loop Kw=%g, mode-scheduled NMPC on detected mode" % args.kw),
                "controller": "M14 NMPC (16-state taut, [f,omega], N=12@50ms"
                              + ("" if args.no_clf else ", ES-CLF gamma=%g rho=%g" % (args.gamma, args.rho))
                              + (", swing damping %g" % args.swing_damp if args.swing_damp else "")
                              + ")"
                              + (" + elliptical FoV CBF tu=0.85 tv=0.65%s"
                                 % (" (HARD)" if args.hard_cbf else "") if args.cbf else "")
                              + " [solver=%s]" % args.solver,
                "results": results}
        with open(os.path.join(args.outdir, "meta.json"), "w") as f:
            json.dump(meta, f, indent=2)
        with open(os.path.join(args.outdir, "run.md"), "w") as f:
            f.write("# Co-simulation run\n\n")
            f.write("- finished: %s (wall %.0f s)\n" % (meta["run"]["finished_utc"], meta["run"]["wall_duration_s"]))
            f.write("- sim duration: %.0f s | hover: %.1f s | handoff: %s s | flat altitude: %s\n"
                    % (args.seconds, args.hover, handoff_info["t"], args.flat))
            dist = []
            if args.kick:
                dist.append("payload kick %.1f m/s (lateral) at t=%.0f s" % (args.kick, args.t_kick))
            if args.kick_up:
                dist.append("payload kick-up %.1f m/s (slackens the cable) at t=%.0f s"
                            % (args.kick_up, args.t_kick))
            if args.step_force:
                dist.append("payload step force %.2f N (%s) for %.2f s at t=%.0f s (paper VI-B)"
                            % (args.step_force, args.step_dir, args.step_dur, args.t_step))
            f.write("- disturbance: %s\n" % ("; ".join(dist) if dist else "none"))
            f.write("- plant: %s\n" % meta["plant"])
            f.write("- controller: %s\n" % meta["controller"])
            f.write("- estimator: %s\n\n" % meta["estimator"])
            f.write("## Results\n\n| metric | value |\n|---|---|\n")
            f.write("| payload tracking RMSE (post-settle) | %s |\n"
                    % ("%.3f m" % rmse_trk if rmse_trk is not None else "-"))
            f.write("| quad estimation RMSE | %s |\n"
                    % ("%.3f m" % rmse_est if rmse_est is not None else "-"))
            f.write("| payload detection | %d/%d frames |\n" % (det_n, det_n + det_miss))
            f.write("| NMPC failures | %d/%d |\n" % (nmpc_fail, nmpc_tot))
            f.write("| odometry messages | %d |\n" % odom["n"])
            if kicked:
                f.write("| kick window: detections lost / max err | %d / %.3f m |\n"
                        % (kick_miss[0], kick_maxerr[0]))
            if args.plant == "hybrid19":
                f.write("| hybrid plant: mode switches / slack time | %d / %.2f s |\n"
                        % (mode_sw, slack_ticks * DT))
            f.write("\nFiles: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.\n")
        print("[cosim] run dir -> %s (meta.json, run.md)" % args.outdir, flush=True)
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
