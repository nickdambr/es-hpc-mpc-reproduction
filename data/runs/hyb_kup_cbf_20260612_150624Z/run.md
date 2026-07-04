# Co-simulation run

- finished: 2026-06-12T15:13:55+00:00 (wall 439 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick-up 2.5 m/s (slackens the cable) at t=24 s
- plant: 19-state hybrid taut/slack plant, torque attitude + body-rate inner loop Kw=100, mode-scheduled NMPC on detected mode
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=ipopt]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz) (ZOH) + camera-anchored CV KF, detector=blob

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 264.335 m |
| quad estimation RMSE | 264.728 m |
| payload detection | 639/686 frames |
| NMPC failures | 218/480 |
| odometry messages | 2804 |
| kick window: detections lost / max err | 14 / 321.252 m |
| hybrid plant: mode switches / slack time | 2 / 0.05 s |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
