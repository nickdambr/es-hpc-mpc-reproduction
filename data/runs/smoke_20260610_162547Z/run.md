# Co-simulation run

- finished: 2026-06-10T16:26:15+00:00 (wall 21 s)
- sim duration: 16 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: none
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping)
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.071 m |
| quad estimation RMSE | 0.068 m |
| payload detection | 229/229 frames |
| NMPC failures | 0/160 |
| odometry messages | 1280 |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
