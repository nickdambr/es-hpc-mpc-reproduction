# Co-simulation run

- finished: 2026-06-11T15:41:15+00:00 (wall 440 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: none
- plant: 19-state hybrid taut/slack plant, torque attitude + body-rate inner loop Kw=25, mode-scheduled NMPC on detected mode
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) [solver=ipopt]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 484.458 m |
| quad estimation RMSE | 4.907 m |
| payload detection | 238/686 frames |
| NMPC failures | 384/480 |
| odometry messages | 2882 |
| hybrid plant: mode switches / slack time | 10 / 2.02 s |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
