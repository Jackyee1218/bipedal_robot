# g2t4 實機轉向遙測

從 COM3 匯出 `student_g2t4_20261223_193514` 的板上 RAM 紀錄。實機韌體為 `20261223_201616`，建置與板上狀態均確認 Xbox 及板鍵前進速度設定為 0.10 m/s、步頻 1.5 Hz、板上操控低壓門檻 5.5 V，IMU 使用外接 MPU6050。完整建置參數見 [build_info.txt](../../firmware_build/20261223_201616/build_info.txt)。

保留的最後約 100 秒共有 2500 筆，其中 1154 筆為 `WALK`，累計約 46.15 秒。最低伺服電壓 6.3 V，保留的資料皆無故障，最後一筆為 `OFF`。實際前進速度與地面位移未量測。

- [run.csv](run.csv) 是匯出的逐筆遙測。
- [summary.txt](summary.txt) 是匯出程式的每 5 秒統計。
- [status_before_log.txt](status_before_log.txt) 是匯出前讀到的韌體、扭矩與 Xbox 狀態。
