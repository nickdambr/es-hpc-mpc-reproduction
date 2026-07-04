# Co-simulation run

- finished: 2026-06-10T19:05:37+00:00 (wall 60 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: True
- disturbance: payload kick 2.0 m/s at t=24 s
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping)
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.100 m |
| quad estimation RMSE | 0.078 m |
| payload detection | 682/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2880 |
| kick window: detections lost / max err | 4 / 0.429 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
