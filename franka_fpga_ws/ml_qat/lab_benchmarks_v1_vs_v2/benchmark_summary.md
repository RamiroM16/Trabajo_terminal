# Resumen Comparativo de Benchmarks Físicos (Franka Emika Panda, 1 kHz)

| Escenario | Duración [s] | RMSE Articular [mrad] | RMSE Efector Final [mm] | P95 EE [mm] | Máx. EE [mm] | Latencia media / P99 / máx [µs] | CRC OK [%] | Watchdog |
| :--- | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |
| **Real v1 (M*Kp)** | 1091.8 | 680.47 | **87.62** | 162.52 | 252.50 | 15.1 / 22.1 / 73.9 | 100.00 | 0 |
| **Real v2 (PD par)** | 1121.3 | 12.23 | **8.03** | 14.03 | 25.96 | 15.1 / 23.4 / 84.7 | 100.00 | 0 |
