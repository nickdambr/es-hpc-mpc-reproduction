# Co-simulation run

- finished: 2026-06-12T16:01:54+00:00 (wall 48 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: True
- disturbance: payload kick 2.0 m/s (lateral) at t=24 s; payload kick-up 1.0 m/s (slackens the cable) at t=24 s
- plant: 19-state hybrid taut/slack plant, torque attitude + body-rate inner loop Kw=100, mode-scheduled NMPC on detected mode
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) + elliptical FoV CBF tu=0.85 tv=0.65 (HARD) [solver=acados]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz) + quad UKF (paper Sec. V.1) + cable-direction EKF (paper eq. 32-34), detector=paper

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.114 m |
| quad estimation RMSE | 0.059 m |
| payload detection | 686/686 frames |
| NMPC failures | 1/480 |
| odometry messages | 2880 |
| kick window: detections lost / max err | 0 / 0.469 m |
| hybrid plant: mode switches / slack time | 2 / 0.10 s |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
