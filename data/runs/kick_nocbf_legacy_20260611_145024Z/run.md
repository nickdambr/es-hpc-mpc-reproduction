# Co-simulation run

- finished: 2026-06-11T14:51:14+00:00 (wall 43 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s at t=24 s
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping 6) [solver=ipopt]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.085 m |
| quad estimation RMSE | 0.063 m |
| payload detection | 683/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2882 |
| kick window: detections lost / max err | 3 / 0.391 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
