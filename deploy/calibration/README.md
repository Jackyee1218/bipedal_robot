# deploy/calibration：實機校正資料

每台實體機器人一份校正檔，`deploy/export/export_policy.py` 會把它寫進韌體的 `robot_config.h`。改了校正檔就要重新匯出、重新編譯。

## 工具：`joint_probe.py`（只讀，扭矩關閉）

```powershell
# 手扳對應：依序扳每個關節（先往指定方向約 30°、扳回、停 2 秒），自動判斷是哪個 ID、方向是否和校正檔一致
.venv_fw\Scripts\python.exe deploy\calibration\joint_probe.py [--joints left_ankle_pitch,tail_yaw]
# 靜態取樣：擺好姿勢後讀 3 秒，記錄每顆的平均值、標準差（零點姿勢、檢查姿勢）
.venv_fw\Scripts\python.exe deploy\calibration\joint_probe.py --capture pose_a_zero
```

輸出在 `outputs/robot_v2/deploy/calibration/{probe,capture}_<時間>/`。hip roll 兩邊靠得很近，往內扳會互撞，所以兩邊都先往外扳（程式中的 `FIRST_DIR`）。

## 工具：`imu_level.py`（IMU 水平校正，2026-12-23）

IMU 重新固定後，用手機水平儀校正外接 MPU6050 的安裝歪斜。程式不會開關扭矩。`v3_test.cmd` 選單的 `i` 是實機校正，`p` 是不用接機器人的練習。

```powershell
.venv_fw\Scripts\python.exe deploy\calibration\imu_level.py            # 實機
.venv_fw\Scripts\python.exe deploy\calibration\imu_level.py --check    # 只量，不改檔案
.venv_fw\Scripts\python.exe deploy\calibration\imu_level.py --practice # 練習，步驟和實機一樣，只用暫存檔（可加 shake 或 loose 看晃動、鬆脫的情況）
.venv_fw\Scripts\python.exe deploy\calibration\imu_level.py --selftest
```

- 先輸入手機量到的機身歪斜，再量 7 秒 IMU。只修正兩者的差，所以機身真的歪時不會被當成 IMU 歪。
- 誤差小於 0.5° 不修改；超過 15° 拒絕，請檢查 IMU 是否鬆脫或裝反；量測時晃動也會拒絕。
- 結果寫進 `robot_v3_mpu6050.h`，每次的新舊值記在 `robot_v3_mpu6050_history.json`。**重新編譯並燒錄後才生效**；燒錄前重複執行不會修正兩次。
- 繞垂直軸的歪斜（IMU 在平面上轉了角度）無法用這個方法量到。
- 2026-12-23：自我測試通過，並用實機紀錄重播過流程；2026-12-24 第一次在實機執行：手機 0°／0°，IMU 讀到前傾 1.5°、左邊低 1.2°，已寫入；燒錄後的複驗還沒做（`docs/backlog.md` #49）。

## `robot_v2.json`（2026-11-23 實測，`verified: true`）

| 欄位 | 意義 | 來源 |
|---|---|---|
| `joints[].id` | 伺服 ID。**右腿 1、2、7、8，左腿 5、6、3、4**（髖左右、髖前後、膝、踝），尾巴 9 = yaw、10 = pitch。重新組裝時兩隻小腿的膝、踝馬達左右對調（ID 本身沒改，`docs/decisions.md` #27） | 手扳測試 `probe_20261123_094006`、`probe_20261123_094229` |
| `joints[].sign` | 位置值增加時關節角的方向（模型慣例，見 `core/robots/custom_biped.py`）。兩個膝蓋和 v1 相反 | 手扳測試；膝蓋另以彎 90° 的姿勢確認 |
| `joints[].zero_count` | 關節角 0（雙腿伸直平行、腳底水平；尾巴水平朝後）時的位置值。膝、踝是新量的；髖、尾巴的擺臂沒拆過，沿用 v1 | `capture_20261123_095320_pose_a_zero_level`；v1：交接包 `live_mirror/*-reference.json` |
| `joints[].zero_verified` | hip roll（兩次量測都偏右約 3.3°）、尾巴（量測時沒有固定）為 false，其他 true | — |
| `imu.sensor_to_body` | IMU 感測器軸 → 機身軸（+X 前、+Y 左、+Z 上），前後、左右都已確認 | 後仰 11° 與左傾約 35° 的取樣 |
| `joint_velocity_source` | 關節速度：`finite_difference`（位置差分）；伺服速度暫存器的單位還沒確認 | — |

關節角 [rad] = `sign` × (位置值 − `zero_count`) × 2π / 4096。伺服是多圈模式，上電後回報單圈位置，韌體會把零點平移整圈對齊目前讀值。

## 還要確認的事

1. hip roll 零點：有扭矩的站姿時量兩腳間距，和模型比對，決定沿用 v1 或改用新量的值（`docs/backlog.md` #18）。
2. 尾巴零點：固定成水平朝後再量一次。
3. 陀螺儀偏置：韌體開機時自動量 2 秒（要保持靜止）。

注意：`hardware/robot_v2/reports/servo_map.json` 是建模時假設的 ID 與零點，和實機不同；實機一律以這個檔案為準。

## `robot_v3.json`（2026-12-15）

從 `robot_v2.json` 複製：robot v3 是 v2 的機身換上 v3 腳掌（往外 8 mm）和尾端配重，伺服、ID、方向、擺臂都沒變，所以 v2 的量測仍適用。換腳掌後設定 `CUSTOM_BIPED_VERSION=3`，再用上方的 `joint_probe.py` 指令確認 ID／方向，並在零點姿勢確認腳踝零點（腳底平貼）。

`robot_v3_mpu6050.h` 記錄實機外接 MPU6050 的機身軸向，機身分量為 `(-sensorX, sensorY, -sensorZ)`。建置時用 `-DMPU6050_CALIBRATION_HEADER=deploy/calibration/robot_v3_mpu6050.h` 選用。量測與驗證見 [`deploy/test_log.md`](../test_log.md)。
