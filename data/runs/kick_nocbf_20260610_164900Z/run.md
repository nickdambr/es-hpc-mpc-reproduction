# Co-simulation run

- finished: 2026-06-10T16:49:51+00:00 (wall 45 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s at t=24 s
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping)
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.089 m |
| quad estimation RMSE | 0.068 m |
| payload detection | 684/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2880 |
| kick window: detections lost / max err | 2 / 0.356 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
