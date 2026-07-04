# Co-simulation run

- finished: 2026-06-11T03:42:22+00:00 (wall 47 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: True
- disturbance: payload kick 1.5 m/s at t=24 s
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=acados]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.074 m |
| quad estimation RMSE | 0.055 m |
| payload detection | 686/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2880 |
| kick window: detections lost / max err | 0 / 0.327 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
