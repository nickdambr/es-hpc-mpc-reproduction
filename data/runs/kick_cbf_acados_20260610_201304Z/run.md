# Co-simulation run

- finished: 2026-06-10T20:14:20+00:00 (wall 69 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s at t=24 s
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=acados]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 73.957 m |
| quad estimation RMSE | 0.909 m |
| payload detection | 524/686 frames |
| NMPC failures | 135/480 |
| odometry messages | 2881 |
| kick window: detections lost / max err | 47 / 12.582 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
