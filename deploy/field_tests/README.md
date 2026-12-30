# deploy/field_tests：實機整機測試（`deploy/README.md` 步驟 5–7）

在實體機器人上整機測試：懸吊（步驟 5）→ 安全繩上桌、平地行走（步驟 6）→ 進階測試（步驟 7）。
2026-11-25 建立，`hanging_test` 從 `deploy/host/` 移過來；`host/` 只保留通用的 USB 指令工具 `robot_cli.py`（這裡的程式會引用它的遙測欄位定義）。
測試結果寫在 [`deploy/test_log.md`](../test_log.md)，原始紀錄在 `outputs/robot_v<N>/deploy/sessions/<時間>/`。

## robot v3 測試選單 `v3_test.cmd`

**燒錄、板鍵、藍牙、停止與故障的操作步驟在 [`deploy/OPERATION.md`](../OPERATION.md)，這裡只列選單項目。**

在專案根目錄執行 `deploy\field_tests\v3_test.cmd`，或直接雙擊。需要 `.venv_fw` 與 pyserial。預設模型是 `straight-v1`，韌體自動選該模型最新的一份。

| 項目 | 作用 | 扭矩 |
|---|---|---|
| 1 | 檢查板子、韌體版本、IMU、10 顆伺服的電壓與溫度；版本不同時可燒錄 | 關 |
| 2 | 懸空走路，走完自動關扭矩 | 開 → 關 |
| 3 | 地上走路，走完停在站姿，托住後按鍵關扭矩 | 開 → 關 |
| k | 讀取 KEY1／KEY2 的電位（按下 `1`、放開 `0`）。扭矩要先關；監看期間板鍵不會操控機器人 | 關 |
| g | 測試連在電腦上的手把，不會動到機器人 | — |
| i | IMU 水平校正，需要手機水平儀（[校正說明](../calibration/README.md)） | 不變 |
| p | 練習 IMU 校正，不用接機器人 | — |
| m | 切換模型：`straight-v1` → `steer-v1` → `steer-v2`。用 `v3_test.cmd --old` 開啟時，另列出 g2t4、g2t2、g2c、v3r5 | — |
| b | 設定板鍵速度、步頻、低壓門檻、倒數、IMU 型號（`steer-v1`、`steer-v2` 另有 Xbox），跑主機測試、編譯，再問要不要燒錄。需要工具鏈 | 關 |

- `b` 的預設值：0.10 m/s、1.5 Hz、5.5 V、倒數 3 秒、外接 MPU6050。
- 第 2、3 項的低壓門檻預設 6.5 V；有安全繩時第 3 項可輸入 `5.5`，只對該次有效。第 3 項的航向修正輸入 `0` 會把策略的航向誤差設為 0。
- 命令列可用 `hanging_test.py run --mode walk --model straight-v1 --vx … --freq …`，範圍 0.05–0.10 m/s、1.5–2.0 Hz。舊代號 g2r、g2t8 仍可輸入。
- `walk_metrics.py <session 資料夾>` 從遙測計算髖、膝擺幅；加 `--distance-m <公尺>` 可算速度與指令比。
- 每次測試自動存到 `outputs/robot_v3/deploy/sessions/<時間>/`。

### 手把連電腦（`steer-v1`、`steer-v2`，和藍牙直連不同）

藍牙直連（手把 → 機器人）的操作在 [`OPERATION.md`](../OPERATION.md) 第 5 節。這裡是另一種：手把連電腦，電腦再經 USB 傳給機器人。

1. 手把進入配對模式，在 Windows「設定 → 藍牙與裝置 → 新增裝置」選它。
2. 選單按 `g` 測試手把：推左搖桿，看畫面上的方向對不對。這一步不會動到機器人。
3. 選單按 `m` 切到 `steer-v1` 或 `steer-v2`，再按 `2` 懸空走路或 `3` 地上走路。出現「找到手把。要用手把操控嗎？」時輸入 `y`。

| 操作 | 機器人 |
|---|---|
| 左搖桿往某方向推 | 先原地轉到那個方向，再前進。方向以起步時的朝向為「前」 |
| 放開搖桿 | 原地踏步，保持方向 |
| 按手把任一顆按鍵，或電腦讀不到手把 | 回站姿，扭矩保持開 |
| 電腦鍵盤 Esc 或 x | 立刻關扭矩 |

起步第一秒不接受手把指令。藍牙訊號中斷時，Windows 可能要一段時間才回報斷線，這段期間會沿用最後的搖桿位置。程式是 `gamepad.py`，使用 Windows 內建搖桿介面。已在筆電透過 USB 讀到實體 Xbox 手把。實測這台筆電的 Xbox 藍牙曾反覆掉線，經筆電操控機器人走路仍待確認。

## `hanging_test.ps1`／`hanging_test.py`：分階段懸空測試＋馬達數據表（robot v2 時期）

> ⚠️ **下面的指令是給 robot v2 的，不要用在 robot v3 上。** 沒有指定 `--model` 時預設是 v2ft；`all` 會**不經詢問**直接燒錄 v2 韌體，零點和腳掌都不同。robot v3 一律用上面的選單，或明確加上 `--model straight-v1`。`flash_firmware.ps1` 沒加 `-Uf2` 時也會選到 v2 的韌體。

取代 2026-11-23 的 `demo_hanging.ps1`（已刪除）：一樣有 `play`／`walk` 兩種流程，另外加上韌體與伺服檢查、每顆馬達的數據表。

| 模式 `--mode` | 流程 |
|---|---|
| `play`（預設） | `INIT` → 站姿下以 `--rate` 倍速開迴路播放模擬中 student 的走路軌跡（`PLAY`）→ 回站姿 → `STOP`。0.5 倍：步態 8.1 秒＋前後 1.5 秒過渡 |
| `walk` | `INIT` → 模型閉迴路 `WALK --vx --freq`（實際速度）`--seconds` 秒 → `STAND` → `STOP`；遇到 FAULT 立即結束 |

| 階段 | 做什麼 | 扭矩 |
|---|---|---|
| `check` | 板子有回應；燒錄的是哪一版韌體（`STATUS` 的 `build=`）；`SCAN` 找到 10 顆（ID、電壓、溫度） | 關 |
| `flash` | 板上不是該模型的指定版本時，用 `deploy/firmware/flash_firmware.ps1` 燒錄，再重新 `check`（`all` 會自動判斷） | 關 |
| `run` | `ALIGN` → `INIT` → 查詢 `STATUS` 直到 `STAND` → `TELEM 1` → 該模式的流程 → `STOP` | 開 → 關 |
| `report` | 從 `servo_telemetry.csv` 整理每顆馬達的追隨誤差、電壓、溫度、電流／負載暫存器，以及整機最低電壓與總電流，寫成 `report.md` | — |

```powershell
# 舊模型 v2ft 0.5 倍慢速回放（預設）
powershell -ExecutionPolicy Bypass -File deploy\field_tests\hanging_test.ps1 all
# 閉迴路 WALK：v2slow 1.0 Hz、v2ft 1.6 Hz 對照（換供電後的 B 測試）
powershell -ExecutionPolicy Bypass -File deploy\field_tests\hanging_test.ps1 all --mode walk --model v2slow
powershell -ExecutionPolicy Bypass -File deploy\field_tests\hanging_test.ps1 all --mode walk --model v2ft
# 只做單一階段
powershell -ExecutionPolicy Bypass -File deploy\field_tests\hanging_test.ps1 check
powershell -ExecutionPolicy Bypass -File deploy\field_tests\hanging_test.ps1 report [--session <資料夾>]
```

- **`--clearance`（2026-12-14 新增，預設 0 = 不送）**：`WALK` 的抬腳高度指令。使用者 2026-12-14 決定實機測試不依賴這個指令（下一版模型要自己抬腳）。現有兩個 student 訓練時這個指令是 0.01–0.035 m；模擬 v2slow 0.05 m/s、1.0 Hz：0 時兩腳掌接觸 18% 的走路幀、腳最高抬 5.9 mm，0.035 時 0%、9.6 mm（`deploy/viewer/README.md`），只作對照用。
- **`--place floor`（2026-12-15 新增）**：地上走路。INIT 後停在站姿直到按 Enter，走路中按任意鍵回站姿，走完停在站姿直到再按一次鍵才送出 `STOP`。使用低於 6.5 V 的門檻時，需加上 `--tethered-floor` 表示已裝安全繩。`--model v3` 使用 robot v3 student，預設 0.045 m/s、1.0 Hz，紀錄寫到 `outputs/robot_v3/deploy/`。
- **`--zero-heading-error`**：只在本次 `--mode walk` 將策略的航向誤差輸入設為 0。原始 `heading` 和 `raw_target` 仍照常記錄。需要支援 `WALK ... ZERO_HEADING` 的韌體。
- 其他參數：`--rate` 0.05–1、`--loops` 1–5、`--vx`（預設 0.05）、`--freq`（預設 v2ft 1.6、v2slow 1.0，實際範圍由韌體依模型檢查）、`--seconds` 1–30、`--vstop` 5.5–7.0（測試後恢復預設 6.5 V）、`--port`、`--yes`（略過「是否懸空」的確認）。
- 韌體 0.2 版（`outputs/robot_v2/deploy/firmware_build/`）：v2ft `20261125_155757`（匯出 `20261123_103850`，回放模擬中 vx 0.1 m/s、1.6 Hz 的步態）、v2slow `20261125_155809`（匯出 `20261124_193736`，回放 0.05 m/s、1.0 Hz）。
- 韌體 0.2 的改動：`TELEM 1` 時 `PLAY` 每週期輸出一行 `PLT`（10 顆的位置、目標、電壓、溫度、負載、電流）；`T` 行末端加上每顆的電壓、溫度（共 85 欄，前 65 欄不變）；`STATUS` 的 `MODEL` 行加上 `build=`、`playback=`。
- `PLAY` 期間 PC 送出任何字元都會中止並關扭矩，所以程式等到 `PLAY done` 才送 `STOP`。Ctrl-C 一樣會送 `STOP`。
- 結束時 `STOP` 會關扭矩，腿和尾巴會垂下。紀錄在 `outputs/robot_v2/deploy/sessions/<時間>/`：`console.log`、`servo_telemetry.csv`、`test.txt`、`report.md`。
- 電流換算 6.5 mA／格是 HLS 系列的數值，**HD-1910 尚未校正**（`docs/backlog.md` #21，E4 用電表校正），表中標 `A*`。

## 紀錄

- 2026-11-25：建立；`hanging_test.py`／`.ps1` 從 `deploy/host/` 移來（同日新增，取代 2026-11-23 的 `demo_hanging.ps1`）。報表已用假資料驗證，**實機尚未跑**。
