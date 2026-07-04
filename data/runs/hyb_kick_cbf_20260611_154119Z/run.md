# Co-simulation run

- finished: 2026-06-11T15:55:33+00:00 (wall 848 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s (lateral) at t=24 s
- plant: 19-state hybrid taut/slack plant, torque attitude + body-rate inner loop Kw=25, mode-scheduled NMPC on detected mode
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=ipopt]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 859.247 m |
| quad estimation RMSE | 9.023 m |
| payload detection | 534/686 frames |
| NMPC failures | 407/480 |
| odometry messages | 2882 |
| kick window: detections lost / max err | 12 / 1137.462 m |
| hybrid plant: mode switches / slack time | 0 / 0.00 s |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
