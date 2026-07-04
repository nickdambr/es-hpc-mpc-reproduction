# Co-simulation run

- finished: 2026-06-11T03:50:29+00:00 (wall 32 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: none
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, swing damping) [solver=acados]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.060 m |
| quad estimation RMSE | 0.060 m |
| payload detection | 686/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2882 |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
