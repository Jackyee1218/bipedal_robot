# deploy/field_tests：實機整機測試（`deploy/README.md` 步驟 5–7）

在實體機器人上整機測試：懸吊（步驟 5）→ 安全繩上桌、平地行走（步驟 6）→ 進階測試（步驟 7）。
2026-11-25 建立，`hanging_test` 從 `deploy/host/` 移過來；`host/` 只保留通用的 USB 指令工具 `robot_cli.py`（這裡的程式會引用它的遙測欄位定義）。
測試結果寫在 [`deploy/test_log.md`](../test_log.md)，原始紀錄在 `outputs/robot_v2/deploy/sessions/<時間>/`。

## robot v3 測試選單 `v3_test.cmd`

按 `k` 可讀取板上使用者按鍵。須使用支援 `KEYS` 的韌體，控制器須處於 `OFF` 且扭矩關閉。等畫面印出讀值後，逐顆按住約 1 秒再放開，畫面會在電位變化時更新 `KEY1_GPIO30` 和 `KEY2_GPIO31`。監看期間暫停按鍵操控，最後一次讀取 2 秒後重新接受按鍵。這塊板實測按下為 `1`，放開為 `0`。

雙擊 `deploy\field_tests\v3_test.cmd`，或在終端機執行同一檔。需要 `.venv_fw` 與 pyserial。選單預設使用 g2r（`docs/decisions.md` #44），從建置資訊找出對應匯出的最新 UF2。按 `m` 依序切換 g2r → g2t2（會轉向）→ g2c → 第 5 輪 v3r5（韌體 `20261215_211651`）。

按 `b` 可設定目前模型（g2r 或 g2c）的板上操控速度、步頻、低壓門檻、倒數秒數和 IMU 型號。預設是 **0.05 m/s、1.5 Hz、5.5 V、倒數 3 秒、外接 MPU6050**。選單會執行主機測試、編譯並詢問是否燒錄這份 UF2。燒錄後，Key 1 或 Key 2 短按都執行相同流程。第一次進預備站姿，第二次倒數後走，第三次回站姿且保留扭矩，第四次關扭矩。詳見 [板上按鍵](../firmware/README.md)。

| # | 項目 | 怎麼操作 |
|---|---|---|
| i | IMU 水平校正 | 需要手機水平儀。照畫面回答，寫入後可直接接著編譯和燒錄。做法見[校正說明](../calibration/README.md)。 |
| p | 練習 IMU 校正 | 不用接機器人，不會改到專案檔案。 |
| 1 | 檢查 | 扭矩保持關閉，確認板子、韌體版本、IMU、同步讀取與 10 顆伺服的電壓和溫度。讀到不同的建置版本時，可以選擇燒錄選單指定的韌體。 |
| 2 | 懸空走路 | 輸入秒數，托穩機身並讓雙腳和尾巴懸空，再輸入 `yes` 啟動。走完後會關閉扭矩。 |
| 3 | 地上走路 | 輸入秒數與低壓門檻。先在懸空時輸入 `yes` 進入站姿，讓雙腳踩地後按 Enter 開始走，或按 `q` 取消。走路中按任意鍵會回站姿。結束後先托穩機身，再按任意鍵關閉扭矩。 |

USB 走路測試可輸入 **1–30 秒**，或 **0＝一直走到按鍵（最長 5 分鐘）**，直接按 Enter 使用 **1 秒**。進站姿後按 Enter，**倒數 3 秒**才開始走。倒數會略過 Enter 的重複輸入，按 Esc、x 或 q 可取消。走路中按 **空白鍵或 Enter** 回站姿並保留扭矩，按 **Esc 或 x** 立刻關扭矩。g2r、g2c 預設 **0.05 m/s、1.5 Hz**，v3r5 使用 **0.045 m/s、1.0 Hz**。USB 測試的低壓停機預設是 **6.5 V**。有安全繩做地上測試時，可在門檻提示輸入 `5.5` 供該次測試使用。停止後程式會恢復 6.5 V。在航向修正提示按 Enter 維持正常修正，輸入 `0` 會在本次走路將策略航向誤差設為 0。走路前會檢查板子與韌體，版本不同時請回第 1 項處理。需要中止時可按 Ctrl-C 送出 `STOP`。

g2c 支援閉迴路 `WALK`，可在命令列用 `--vx`、`--freq` 選擇訓練範圍內的指令（0.05–0.10 m/s、1.5–2.0 Hz）。用 `walk_metrics.py` 從 `WALK` 遙測計算左右髖俯仰、膝的 P95−P5 擺幅。若有量到整段平地 `WALK` 沿起始前向的淨位移，可加 `--distance-m <公尺>` 算速度與指令比，並與 0.67 比較。

```powershell
.venv_fw\Scripts\python.exe deploy\field_tests\walk_metrics.py outputs\robot_v3\deploy\sessions\<時間>
```

每次測試會自動儲存報表、遙測和完整紀錄到 `outputs/robot_v3/deploy/sessions/<時間>/`。校正、半速回放與鏡像仍可直接使用既有工具，詳見 [校正說明](../calibration/README.md)、下方的半速回放命令與 [鏡像說明](../viewer/README.md)。


### 轉向操控（g2t8、g2t4、g2t2）

2026-12-24 起先用 **g2t8**（選單按 `m` 切換）：走得比 g2t4 準，變向電流估計低 22%，尚未上實機。g2t4 已在實機走過；g2t2 實機變向時觸發低壓停機。

`v3_test.cmd` 的 `b` 可為這些模型編譯支援 Xbox 直連的韌體。燒錄後，在扭矩關閉時長按任一板鍵約 2 秒配對，之後可離開電腦操作。A 進預備站姿、再按倒數起步，B 回站姿，X 關扭矩。直連時左搖桿是遙控車式：前推前進、左右推住一直轉、往後推先轉身再走、放開 1 秒後站住。以下鍵盤和 `g` 測試則經電腦操作。完整的板端流程見 [Xbox 藍牙直連](../firmware/README.md#xbox-藍牙直連g2t2g2t4g2t8)。

**鍵盤**：走路中 A／D＝左轉／右轉 30°，S＝原地踏步，W＝繼續前進；Esc 或 x＝立刻關扭矩；其他鍵＝回站姿。

**手把連電腦**（操控方式和直連不同，見下表）：手把用藍牙（或 USB 線）連到電腦，電腦再經 USB 線傳指令給機器人。

1. 手把進入配對模式，在 Windows「設定 → 藍牙與裝置 → 新增裝置」選它。
2. 選單按 `g` 測試手把：推左搖桿，看畫面上的方向對不對。這一步不會動到機器人。
3. 選單按 `m` 切到 g2t8，再按 `2` 懸空走路或 `3` 地上走路。出現「找到手把。要用手把操控嗎？」時輸入 `y`。

| 操作 | 機器人 |
|---|---|
| 左搖桿往某方向推 | 先原地轉到那個方向，再前進。方向以起步時的朝向為「前」 |
| 放開搖桿 | 原地踏步，保持方向 |
| 按手把任一顆按鍵，或電腦讀不到手把 | 回站姿，扭矩保持開 |
| 電腦鍵盤 Esc 或 x | 立刻關扭矩 |

起步第一秒不接受手把指令。藍牙訊號中斷時，Windows 可能要一段時間才回報斷線，這段期間會沿用最後的搖桿位置。程式是 `gamepad.py`，使用 Windows 內建搖桿介面。已在筆電透過 USB 讀到實體 Xbox 手把。實測這台筆電的 Xbox 藍牙曾反覆掉線，經筆電操控機器人走路仍待確認。

## `hanging_test.ps1`／`hanging_test.py`：分階段懸空測試＋馬達數據表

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
