# Co-simulation run

- finished: 2026-07-02T12:32:10+00:00 (wall 208 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s (lateral) at t=24 s
- plant: 19-state hybrid taut/slack plant, torque attitude + body-rate inner loop Kw=100, mode-scheduled NMPC on detected mode
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=ipopt]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz) + quad UKF (paper Sec. V.1) + cable-direction EKF (paper eq. 32-34), detector=blob

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.090 m |
| quad estimation RMSE | 0.061 m |
| payload detection | 686/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2881 |
| kick window: detections lost / max err | 0 / 0.427 m |
| hybrid plant: mode switches / slack time | 0 / 0.00 s |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
