# Co-simulation run

- finished: 2026-06-11T16:26:50+00:00 (wall 63 s)
- sim duration: 32 s | hover: 2.5 s | handoff: 8.0 s | flat altitude: False
- disturbance: none
- plant: 16-state taut control model (plant = prediction model)
- controller: M14 NMPC (16-state taut, [f,omega], N=12@50ms, ES-CLF gamma=0.8 rho=2000) [solver=acados]
- estimator: OpenVINS live (mono nadir cam 640x480@30Hz + ADIS16448 IMU @200Hz)

## Results

| metric | value |
|---|---|
| payload tracking RMSE (post-settle) | 132.466 m |
| quad estimation RMSE | 2.528 m |
| payload detection | 528/686 frames |
| NMPC failures | 225/480 |
| odometry messages | 2751 |

Files: `log.csv` (30 Hz time series), `console.log`, `ov.log` (OpenVINS), `config/`.

## Figures

![summary](fig_summary.png)
