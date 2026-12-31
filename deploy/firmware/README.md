# deploy/firmware：芒果磚（RP2350）板上控制程式

> 只要操控機器人，讀 [`deploy/OPERATION.md`](../OPERATION.md)。這份說明韌體的內部設計、指令與編譯。文中的 g2r＝`straight-v1`、g2t8＝`steer-v1`。

在芒果磚 X4 上以 50 Hz 跑閉迴路：讀 10 顆伺服與 IMU、估測姿態、更新狀態機（固定站姿／學生模型），再同步寫入 10 顆目標位置。IMU 預設為 BMI270，也可在建置時選用 MPU6050。
不依賴 Isaac；機器人相關的數字全部來自 `deploy/export` 產生的 `robot_config.h` 與 `policy_int8.h`。

## 和組員韌體的關係

組員交接包（`references/mango_x4_handoff_20261117/`，唯讀、不進 git）是 robot v1 的**懸空回放**韌體，沒有板上推論。這裡是重新寫的 v2 閉迴路程式，只沿用他實測過的硬體做法：

| 沿用的內容 | 來源（交接包 `mango_feetech/`） |
|---|---|
| 伺服匯流排：UART1 GPIO8/9、1 Mbps 半雙工、收到自己的回音要略過、腳位 pad 設定 `0x56` | `scan_readonly.c`、`right_leg_motion.h` |
| 暫存器位置（40 扭矩、42 目標位置帶正負號位元、56–70 回授）、同步寫入 `0x83`、寫入後讀回確認 | `right_leg_motion.h`、`stance_setup/hanging_replay_v2.h` |
| 開動前檢查：型號 10/31、ID、模式 4、扭矩關閉 | `stance_setup/servo_command.c` |
| BMI270 SPI0 初始化（CS21、TFT CS33 拉高）、Bosch 官方驅動 | `stance_setup/imu_reference.h`、`stance_setup/vendor/bmi270/`（原樣複製到 `vendor/bmi270/`，含授權與 SHA256） |
| 板子定義 | `boards/mango_x4.h`（原樣複製，SHA256 開頭 `0086e85e`） |
| 伺服 ID（TOPDOWN_V1）、方向、零點 | 起點；2026-11-23 在 robot v2 上實測後寫進 `deploy/calibration/robot_v2.json`（`verified: true`） |

## 程式結構

| 檔案 | 內容 | PC 測試 |
|---|---|---|
| `src/policy.c` | MLP 推論（int8 或 fp32），非有限值時拒絕輸出 | ✅ 和 PyTorch 比對 |
| `src/obs.c` | 學生觀測：每幀 42 維、5 幀、最新在前，順序同 `core/interface_v2.py` | ✅ 和模擬逐步比對 |
| `src/attitude.c` | Mahony 姿態濾波：陀螺儀積分＋加速度修正 roll／pitch；輸出重力方向與航向（航向會漂移，沒有磁力計） | ✅ 合成資料 |
| `src/joints.c` | 位置值 ↔ 關節角、多圈零點對齊、目標角限制在關節極限內 | ✅ |
| `src/feetech.c` | FT-SCS 封包組裝與解析（read、write、sync write、sync read），只做資料處理不碰硬體 | ✅ |
| `src/controller.c` | 狀態機：OFF → INIT（慢速到站姿）→ STAND（固定站姿，不跑模型）→ WALK（模型）；所有安全停止 | ✅ |
| `src/main_rp2350.c` | 硬體 I/O、50 Hz 迴圈、USB 指令、遙測 | 只編譯（需要實機） |

### 狀態機與安全

- **STAND**：目標固定為預設站姿（＝動作 0，`decisions.md` #24），但每個週期仍把觀測（指令 0、步頻 0、上一動作 0）推進歷史，和模擬中驗證過的交接流程（`evaluation/load_analysis/stand_handover.py`，100%／0%）一致。
- **WALK**：步態時鐘從 0 開始，目標航向＝交接當下的航向；指令範圍限制在所燒錄模型的訓練範圍（`robot_config.h` 的 `CMD_VX_MAX`、`GAIT_FREQ_MIN/MAX`，2026-11-24 起由匯出程式寫入；v2ft 0–0.15 m/s、1.2–2.0 Hz，v2slow 0–0.08 m/s、0.8–1.2 Hz），`STATUS` 的 `MODEL` 行顯示目前模型與範圍。
- **WALK → STAND**：0.5 秒平滑回到站姿（模擬中還沒測過）。
- **停止並關扭矩（機器人不再被支撐！）**：傾斜 > 40°、任一伺服電壓 < 6.5 V、溫度 ≥ 60 °C、伺服狀態錯誤、關節超出極限 10°、追隨誤差 > 25° 連續 3 週期、讀取失敗連續 3 週期、推論輸出非有限值、迴圈超時連續 5 週期、USB 斷線、STOP／ESC／Ctrl-C。
- **已知漏洞（`docs/backlog.md` #47）**：扭矩開著時燒錄或重開板子，馬達不會關，之後 `STOP` 也不會寫入馬達。燒錄前先關扭矩或拔電池。
- **校正未確認前拒絕 INIT**：`robot_v2.json` 的 `verified` 是 false 時，韌體不會開扭矩。台架測試另外用 `-DALLOW_UNVERIFIED_CALIB=ON` 編譯。

### 板上 Key 1／Key 2（獨立操控）

任一顆短按都會執行相同動作。開機後需先放開兩顆鍵，韌體會過濾接點彈跳，每次放開後才接受下一按。

1. 在 `OFF` 時短按，通過伺服 ID、模式、扭矩、對位、IMU、電壓及狀態檢查後才進入預備站姿。
2. 到達 `STAND` 後短按，倒數預設 3 秒，取得正常的 IMU 與伺服回授後才進入 `WALK`。
3. 走路時短按，平滑回站姿並保留扭矩。
4. 托穩後再短按，關閉扭矩。初始化中短按會關扭矩，倒數中短按會取消並留在站姿，之後再短按會關扭矩。故障時短按可清除故障，再按才開始新一輪檢查。

建置時以 `BUTTON_WALK_VX`、`BUTTON_WALK_FREQ` 指定指令，步頻為 0 時停用按鍵操控。`BUTTON_COUNTDOWN_S` 預設 3 秒，`BUTTON_VSTOP` 預設 5.5 V，從按鍵初始化到停止或故障全程生效。USB 測試的門檻會在該輪結束後恢復。`STATUS` 會顯示目前門檻、按鍵參數與 IMU 型號。BOOT 供燒錄使用。

### Xbox 藍牙直連（g2t2、g2t4、g2t8）

用 `v3_test.cmd` 選 g2t8（或 g2t4、g2t2），按 `b` 編譯並啟用 Xbox 直連，或建置時加 `-DXBOX_BLE=ON`。工具鏈需要 Pico SDK 2.1.1 配套的 `cyw43-driver`、`btstack`。desktop 已於 2026-12-23 下載到 `tools/fw_toolchain/pico-sdk/lib/`（`btstack` 501e6d2b、`cyw43-driver` c1075d4b，不進 git）。預設前進 0.05 m/s、1.5 Hz，沿用板上操控的 3 秒倒數及 5.5 V 停機門檻。RM2 與 BLE 在 core 1 執行，core 0 保留原本的 50 Hz 行走控制和保護。

加 `-DXBOX_TRICKS=ON`（預設關閉）會多出動作鍵（Y、RB、十字鍵左右），動作播放在 `src/tricks.c`，動作表 `src/tricks_table.h` 由 `deploy/tricks/make_tricks.py` 產生。測試選單不會自動選用這種建置，見 [`../tricks/README.md`](../tricks/README.md)。

| 操作 | 動作 |
|---|---|
| `OFF` 時短按任一板鍵後放開 | 選擇原本的板上按鍵操控。 |
| `OFF` 時長按任一板鍵約 2 秒 | 開啟 20 秒 Xbox 配對搜尋。讓手把與 Windows 斷線，再長按手把配對鍵。手把配對後不會自行開扭矩。 |
| Xbox A，左搖桿置中 | 第一次通過檢查後進預備站姿。站穩再按 A，倒數後進入走路模式。從 B 停下後也可再用 A 起步。 |
| 左搖桿前推 | 前進。從站著起步時，速度在 1 秒內由 0 加到設定值。 |
| 左搖桿左右推住 | 原地一直轉，放開就停。同時前推則邊走邊轉。 |
| 左搖桿往後推住 | 先轉身 180°（預設左轉，搖桿偏右則右轉），再往那個方向走。 |
| 放開左搖桿 | 續踏步 1 秒，再擺成左右水平的微蹲站姿，扭矩保持開。再推就重新起步。 |
| Xbox B | 取消倒數，或由走路回預備站姿並保留扭矩。 |
| Xbox X | 關扭矩。Xbox 控制期間實體板鍵也可讓走路回站姿，再按一次關扭矩。 |

手把斷線會取消倒數，走路中則回預備站姿並保留扭矩。初始化中的機器人仍會移到站姿。連線還在時，手把閒置而暫停回報，不會影響 A 鍵或取消倒數。倒數中的重複 A 不會另排一次起步。搖桿按住不動時手把不會送新訊號，機器人會繼續走（2026-12-24 起）；手把真的失聯時，由藍牙的連線逾時判斷，約 1 秒內回站姿。韌體會要求手把把這個逾時設在 1000 ms 以內；手把若不接受，就退回舊規則：前進或轉向期間 750 ms 沒有新訊號即回站姿。`STATUS` 的 `link_ms` 顯示目前的連線逾時，1–1000 代表新規則生效（**待實機確認**）。重新連線或方向輸入逾時後，先將搖桿置中並放開按鍵，再用 A 起步。完全斷線後可用板鍵關扭矩，再長按重新配對。配對資料存於 RAM，控制板重開後要重新配對。

USB 測試仍可使用。Xbox 控制期間可用 USB 讀狀態、送 `STAND` 或 `STOP`。確認扭矩關閉時也可用 `BTPAIR` 啟動相同的配對搜尋。`STATUS` 的 `XBOX` 行顯示模組、配對、連線和輸入狀態。

### USB 指令

`KEYS` 讀取芒果磚 X4 的兩顆使用者按鍵，`KEY1` 接 GPIO30，`KEY2` 接 GPIO31。以兩腳設成上拉輸入測試，左鍵按下為 `1,0`，右鍵按下為 `0,1`，兩鍵放開為 `0,0`。交接包 `pinout.xlsx` 記載按鍵另一端接地，開發此板的控制邏輯時以實測 GPIO 極性為準。此指令只在 `OFF` 且扭矩關閉時讀取腳位。

`PING`、`STATUS`、`TELEM 0|1`、`BENCH`（板上推論自我測試＋計時）、`BUSTEST <次數>`（只讀，比較 sync read 和逐顆讀取的時間）、`IMUCAL`（陀螺儀偏置，需靜止）、`SCAN [max_id]`（只讀掃描匯流排：每個有回應的 ID 的型號、模式、扭矩、位置、電壓、溫度；2026-11-23 新增）、`ALIGN`（重新對準多圈零點，關節移回範圍內後使用）、`PLAY <倍速> [次數]`（站姿下慢速播放模擬步態；`TELEM 1` 時每週期輸出 `PLT` 行：10 顆的位置、目標、電壓、溫度、負載、電流）、`VSTOP <V>`（暫時調整電壓停機門檻，懸空測試用）、`JOG <關節名稱> <角度> [速度]`（只開一顆的扭矩：±15° 內、≤ 20°/s，出去 → 停 1 s → 回來 → 停 1 s，100 Hz 回報目標與實際位置；PC 送任何字元就關扭矩）、`REGDUMP <id>`、`STEP <關節> <角度> [hold_ms]`、`SWEEP <關節> <振幅> <f0> <f1> <秒>`（單顆馬達台架測試，2026-11-24，見 [`deploy/actuator_bench`](../actuator_bench/README.md)）、`INIT`、`WALK <vx> <freq> [clearance]`、`SET <vx> <freq>`、`STAND`、`STOP`。
PC 端用 [`deploy/host/robot_cli.py`](../host/README.md) 送指令並記錄遙測（`T` 行 85 欄，表頭見程式開頭的 `HEADER`）；懸空測試用 [`deploy/field_tests/hanging_test`](../field_tests/README.md)。
`STATUS` 的 `MODEL` 行顯示模型名稱、指令範圍、`build=`（建置資料夾名稱）與 `playback=`（是否含 `playback.h`）。

可在 `WALK <vx> <freq> [clearance]` 行尾加上 `ZERO_HEADING`。該次 `WALK` 的策略航向誤差輸入固定為 0，實測航向、角速度與目標航向照常計算。下次 `WALK` 的航向修正預設開啟。進入 `WALK` 時，`WALK_HEADING` 行會記錄起步目標航向 `target_rad` 及 `zero_error=0|1`，不改變 `T` 行的欄位順序。

### 轉向指令（2026-12-22）

只有訓練過轉向的模型（匯出檔有 `HEADING_ERROR_CLIP`）才會真的轉；g2r 沒有這個定義，行為和以前相同。

| 指令 | 作用 |
|---|---|
| `HEAD <度>` | 目標方向＝這次 `WALK` 起步時的方向再加上指定角度，左轉為正 |
| `TURN <度>` | 目標方向＝目前方向再加上指定角度，左轉為正 |

方向誤差超過 20°（`turn_start_deg`）時速度指令改為 0，原地踏步轉向；誤差小於 10°（`turn_done_deg`）後恢復原來的速度。送進模型的方向誤差限制在 ±0.5 rad，和訓練相同；進入 `WALK` 的第一秒，這個上限從 0 慢慢放寬（`turn_ramp_ticks`），因為模擬中第一步就大轉會跌倒。

會轉向的模型有 g2t2、g2t4、g2t8。

**柔和起步（2026-12-24）**：會轉向的模型進入 `WALK` 後，速度指令在 1 秒內由 0 加到設定值（`vx_ramp_ticks` 50 拍），搖桿、板鍵和 USB `WALK` 都適用；踏步滿 1 秒後改變速度則直接生效。g2t8 站著直接給全速時，模擬的隨機條件下有 4.5% 往前倒，1 秒加速為 0.2%。g2r 等不會轉向的模型行為不變。

g2t8 韌體 `outputs/robot_v3/deploy/firmware_build/20261224_074458`（板鍵與 Xbox 都是 0.10 m/s、1.5 Hz，外接 MPU6050，5.5 V 停機）；目前發布的版本見 [`deploy/models/`](../models/README.md)。用 `v3_test.cmd` 走路時可按 A／D 轉 30°、S 原地踏步、W 前進。

### 走路紀錄（2026-12-22，實機已使用）

不接 USB 走路時，韌體把資料記在 RAM：25 Hz、最多 2500 筆＝最後 100 秒（`src/runlog.h`，170 KB）。內容有前傾、側傾、方向與誤差、關節角、電壓、溫度。只在扭矩開啟時記錄，停止或故障後保留到下一次 `INIT`；**關電源就消失**，所以走完要先接 USB，再執行 [`deploy/host/pull_log.py`](../host/README.md)。指令是 `LOG`，只在扭矩關閉時可用。

### IMU 以 200 Hz 取樣（`-DIMU_FIFO=ON`，預設關閉，2026-12-22，尚未上實機）

原本每 20 ms 只讀一筆 MPU6050，走路時的角速度變化比這個快，積分會少算。模擬 120 秒的結果：方向漂移 33° → 11°，前傾低估 0.7° → 0.05°（`outputs/robot_v3/control/sim2real/g2/long_walk/`）。開啟後改讀感測器 FIFO 中的全部樣本，I²C 由 100 kHz 提高到 400 kHz。

第一次使用先在扭矩關閉時看 `STATUS` 的 `IMUFIFO` 行：`samples_per_period` 約 4、`read_us` 約 1500、`resets` 不增加，才可以開扭矩。

## 建置

```bash
# PC 單元測試（MSYS2 gcc），fp32 與 int8 各跑一次；MSYS2 在 laptop 是 /c/msys64、desktop 是 /d/msys64
PATH="/c/msys64/ucrt64/bin:$PATH" bash deploy/firmware/build_host_tests.sh
# 韌體（不燒錄）：輸出 outputs/robot_v2/deploy/firmware_build/<時間>/biped_runtime.uf2
bash deploy/firmware/build_firmware.sh
bash deploy/firmware/build_firmware.sh "" -DALLOW_UNVERIFIED_CALIB=ON   # 台架用
```

使用外接 MPU6050 時，韌體用 I²C0（SDA 為 GPIO40、SCL 為 GPIO41）。沿用 v3 第 5 輪模型的建置命令如下。

```bash
CUSTOM_BIPED_VERSION=3 bash deploy/firmware/build_firmware.sh \
  outputs/robot_v3/deploy/export_student_v3swing_20261215_123828_20261215_144511 \
  -DUSE_MPU6050=ON -DMPU6050_CALIBRATION_HEADER=deploy/calibration/robot_v3_mpu6050.h \
  -DWALK_START_MAX_DEG_S=60 -DWALK_START_TICKS=25 -DWALK_RATE_RAMP_TICKS=15 -DWALK_MAX_DEG_S=300
```

燒錄後用 `STATUS` 檢查 `imu=1`、`imu_chip=MPU6050` 和 `torque=0`。指定校正標頭時，韌體使用該顆 MPU6050 的軸向對應。省略時則沿用模型匯出檔的 `IMU_SENSOR_TO_BODY`。在試動馬達前，可用 `STATUS` 核對三個姿勢的重力向量，機身水平時應約為 `(0, 0, -1)`，機頭抬高時 X 應為負，機身左側朝下時 Y 應為正。關節回放可用 `hanging_test.py run --model v3r5 --build <建置時間>` 指定這次的韌體。

上述 v3 建置在 `STAND → WALK` 前 25 拍使用 60°/s，再用 15 拍（0.3 秒）的平滑曲線提高到 300°/s。50 Hz 時，兩個限值分別相當於每拍最多 1.2° 和 6.0°。`WALK → STAND` 沿用原有過渡，低壓門檻維持 6.5 V。`last_action` 是經 `ACTION_CLIP` 裁切後、限速前的策略動作。`STATUS` 回報 `walk_start_deg_s`、`walk_start_ticks`、`walk_rate_ramp_ticks`、`walk_target_deg_s`。一般建置預設停用限速。遙測末尾的 `raw_target_<joint>` 是套用關節角度範圍後、限速前的策略角度（rad），`target_<joint>` 是限速後的目標。策略未執行時不提供原始目標。

若控制板開機時未進入同步讀取模式，`INIT` 會在開啟扭矩前重試。逐顆讀回時間達 20 ms 時會先回報錯誤。`BUSTEST` 可在扭矩關閉時比對兩種模式，接受 1–1000 次，量測結束時保留原有讀取模式。

工具：CMake／Ninja 裝在專案內的 `.venv_fw/`（不進 git）；ARM GCC 14.2、Pico SDK 2.1、picotool 放在 `tools/fw_toolchain/`（不進 git，2026-12-13 起；`build_firmware.sh` 找不到時才退回舊的 `references/mango_x4_handoff_20261117/.../.tools`）。第一次在新電腦上編譯前，從交接包 zip 只解出工具鏈（約 1.2 GB，去掉說明文件與 LTO dump 工具）：

```powershell
powershell -ExecutionPolicy Bypass -File deploy\firmware\setup_toolchain.ps1 -Zip <MANGO_X4_HANDOFF_20261117-162644.zip>
```

**只燒錄不編譯**（例如在 laptop 上測實機）不需要工具鏈：編好的 `biped_runtime.uf2` 已經進 git（`docs/architecture.md`「outputs 白名單」）。
燒錄（2026-11-23 起）：

```powershell
# 預設燒最新的 firmware_build；1200 baud 讓板子進 BOOTSEL，再複製 UF2（做法取自組員的 flash.ps1）
powershell -ExecutionPolicy Bypass -File deploy\firmware\flash_firmware.ps1 [-Uf2 <file.uf2>] [-Port COM3]
```

燒錄不會寫馬達 EEPROM，也不會開扭矩。組員韌體的備份：`outputs/robot_v2/deploy/teammate_fw_backup_20261123/mango_servo_command.uf2`（SHA256 和交接包 MANIFEST 相同），要還原時用 `-Uf2` 燒回去。

## 紀錄

### 2026-12-13：desktop 重建 v2slow 韌體（UF2 進 git）

- 在 desktop（`D:\isaaclab`）建立 `.venv_fw`（系統 Python 3.14 的 venv＋cmake 4.5.1、ninja 1.13.2、pyserial 3.5），工具鏈用 `setup_toolchain.ps1` 從交接包 zip 解到 `tools/fw_toolchain/`（9173 個檔案，GCC 14.2.Rel1）。
- 匯出 `export_student_v2slow_20261123_181749_20261213_224423` → 建置 `firmware_build/20261213_224607`：0 個警告，text 379,540 B、bss 11,880 B，UF2 759,808 B。韌體原始碼和 0.2 版（11-25）相同。
- PC 單元測試（fp32、int8）全部通過：int8 MLP 和參考差最大 0.00021，閉迴路 4 台 × 252 步觀測誤差 5.96e-08、動作誤差 0.0159。
- `field_tests/hanging_test.py` 的 v2slow 改用這個建置；v2ft 的建置（`20261125_155757`）只在舊電腦上，拿回 v2ft student 後要重建。

### 2026-11-25：0.2 版（馬達數據遙測）

- `PLAY` 在 `TELEM 1` 時每週期輸出 `PLT` 行（10 顆 × 位置、目標、電壓、溫度、負載、電流）。
- `T` 行末端加上每顆的電壓與溫度（65 → 85 欄，前 65 欄位置不變，舊的 `telemetry.csv` 仍可用原表頭讀）。
- `build_firmware.sh` 把建置資料夾名稱傳給 CMake（`FW_BUILD_ID`），`STATUS` 的 `MODEL` 行顯示 `build=`、`playback=`，讓 `field_tests/hanging_test.py` 判斷需不需要燒錄。
- 建置：v2ft `firmware_build/20261125_155757`（匯出 `20261123_103850`）、v2slow `20261125_155809`（匯出 `20261124_193736`），0 個警告；**尚未上實機**。

### 2026-11-23（傍晚）：PLAY 與第一次 WALK

- 新增 `PLAY <倍速> [次數]`：站姿下開迴路播放模擬步態（`playback.h`，由 `deploy/export/make_playback.py` 產生；沒有這個檔案時指令回報錯誤），中止條件和控制器相同。
- 主迴圈的 dt 超過 0.1 s（阻塞指令之後）改用一個週期，避免姿態濾波器誤判傾斜。
- 閉迴路 `WALK` 控制週期 13.9 ms；0.34 秒後因供電壓降停機（`deploy/test_log.md`）。
- 新增 `VSTOP <V>`（電壓停機門檻 5.5–7.0 V，只在 OFF、只存在 RAM，重開機回到 6.5 V；只用於懸空測試）。門檻 5.5 V 時懸空 WALK 走完 6 秒。

### 2026-11-23（下午）：第一次開扭矩

- `JOG` 單顆延遲 25–35 ms、靜止誤差 ≤ 0.26°；懸空與桌上的固定站姿誤差 ≤ 0.5°，電壓 7.6–7.8 V（細節見 `deploy/test_log.md`）。
- 新增：`ALIGN`、`JOG`；安全範圍 `RANGE_LOWER/UPPER`（匯出時由校正檔的 `range_check_deg` 決定，尾巴 ±170°），寫入目標時截在安全範圍 ± 10°，模型輸出在控制器截在訓練範圍；遙測加上每顆的負載與電流暫存器（表頭見 `deploy/host/robot_cli.py`，共 65 欄）。

### 2026-11-23：第一次上實機（robot v2，只讀）

- `BENCH`：板上推論結果和 PC 一致，但 int8 權重 × float activation 要 **15.5 ms**（每次乘加約 8.5 個 cycle），加上讀取會超過 20 ms。
  改成 activation 逐層動態量化成 int16（最大值對應 16383，512 項累加不會溢位 int32），用 Cortex-M33 的 `SXTB16`／`SMLAD` 一次做兩個乘加 → **6.8 ms**。
  和 Python int8 參考（float activation）最大差 2.3e-4，和 fp32 模型的動作差 0.018（改前 0.018），所以模擬閉迴路的 int8 結果仍適用。
  PC 測試的比對門檻改為 `POLICY_REF_TOL`（int8 1e-3、fp32 1e-4，`src/policy.h`），PC 端用 C 模擬這兩個指令，計算方式相同。
- `BUSTEST 100`：sync read 支援，10 顆 6.35 ms、0 失敗；逐顆讀 30.8 ms。一個控制週期預估：讀取 6.35 ＋ 推論 6.8 ＋ IMU／寫入約 0.5 ≈ **13.7 ms**（< 20 ms）。
- 新增 `SCAN` 指令與 `flash_firmware.ps1`；校正完成後重新匯出、燒錄，開機 `calib_verified=1 aligned=1`。

### 2026-11-19：離線完成（A–C）

- PC 單元測試全部通過：
  - float32 推論和 PyTorch 最大差 1.6e-6。
  - 由模擬原始讀值重建 4 台 × 252 步的觀測，最大差 6e-8。
  - int8 推論和 Python 參考實作最大差 1.2e-6；和 float32 模型的動作差最大 0.018。
  - 狀態機、封包、多圈對齊、姿態濾波的測試也全部通過。
- 韌體編譯 0 個警告；int8 權重 281 KB 在 SRAM（`.data.policy`），推論迴圈在 SRAM（`.time_critical.policy`）；RAM 共用約 300 KB／512 KB。
- 當時還沒上實機；①–④（BENCH、BUSTEST、IMU 軸向、零點與方向）已在 2026-11-23 完成，⑤懸空閉迴路待做。
