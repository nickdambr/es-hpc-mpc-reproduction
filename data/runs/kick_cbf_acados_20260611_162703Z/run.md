# Co-simulation run

- finished: 2026-06-11T16:28:09+00:00 (wall 58 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: payload kick 1.8 m/s (lateral) at t=24 s
- plant: 16-state taut control model (plant = prediction model)
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) + elliptical FoV CBF tu=0.85 tv=0.65 [solver=acados]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 273.278 m |
| quad estimation RMSE | 1.735 m |
| payload detection | 549/686 frames |
| NMPC failures | 271/480 |
| odometry messages | 2877 |
| kick window: detections lost / max err | 46 / 296.161 m |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
