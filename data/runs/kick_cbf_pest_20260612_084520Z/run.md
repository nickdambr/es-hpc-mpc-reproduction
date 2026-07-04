# Co-simulation run

- finished: 2026-06-12T08:48:14+00:00 (wall 167 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s (lateral) at t=24 s
- plant: 16-state taut control model (plant = prediction model)
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=ipopt]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz) + quad UKF (paper Sec. V.1) + cable-direction EKF (paper eq. 32-34)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 0.090 m |
| quad estimation RMSE | 0.061 m |
| payload detection | 686/686 frames |
| NMPC failures | 0/480 |
| odometry messages | 2877 |
| kick window: detections lost / max err | 0 / 0.419 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
