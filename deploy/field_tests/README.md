# deploy/field_tests：實機整機測試（`deploy/README.md` 步驟 5–7）

在實體機器人上整機測試：懸吊（步驟 5）→ 安全繩上桌、平地行走（步驟 6）→ 進階測試（步驟 7）。
2026-11-25 建立，`hanging_test` 從 `deploy/host/` 移過來；`host/` 只保留通用的 USB 指令工具 `robot_cli.py`（這裡的程式會引用它的遙測欄位定義）。
測試結果寫在 [`deploy/test_log.md`](../test_log.md)，原始紀錄在 `outputs/robot_v2/deploy/sessions/<時間>/`。

## robot v3 測試選單 `v3_test.cmd`（2026-12-15，不用輸入參數）

雙擊 `deploy\field_tests\v3_test.cmd`（或在終端機執行），用數字選項目；每一項的參數都固定在 `v3_menu.py` 中，底下呼叫的是同一組工具（`hanging_test.py`、`calibration/joint_probe.py`、`viewer/serve.py`），環境變數 `CUSTOM_BIPED_VERSION=3`，紀錄寫到 `outputs/robot_v3/deploy/`。只需要 `.venv_fw`（pyserial）。

| # | 項目 | 扭矩 | 做什麼、看什麼 |
|---|---|---|---|
| 1 | 檢查 | 關 | 板子有沒有透過 USB 回應、燒的是哪一版韌體、`SCAN` 能不能找到 10 顆伺服（每顆的 ID、電壓、溫度）。**只確認「接上、通訊正常、有電」，馬達不會動。** 韌體不是 v3 版時會問要不要燒錄 |
| 2 | 馬達 ID／方向 | 關 | 扭矩關 = 伺服有電、會回報位置，但不出力，可以用手扳。照畫面順序一次扳一個關節，程式從位置變化判斷動到哪顆 ID、往哪個方向，10 個做完自動印出對照表（moved id／calib id／sign／calib sign，不一致寫 `ID DIFFERS`／`SIGN DIFFERS`）。換腳掌後第一次一定要做 |
| 3 | 懸空回放 0.5 倍 | 開 | 不跑模型、不看 IMU：把模擬中 v3 模型走路的關節角度，以半速照著播一遍（4 秒的步態播 8 秒，加上前後過渡共約 11 秒）。用意：確認每顆馬達的方向、零點、範圍都對，動作和模擬一樣，而且供電撐得住；有錯會在這一步、在空中、慢慢地看出來 |
| 4 | 懸空走路 | 開 | 板上跑 v3 模型（閉迴路：每 20 ms 讀 IMU 和 10 顆位置 → 模型 → 送目標），0.045 m/s、1.0 Hz、6 秒，腳不碰地。用意：確認模型在板上會產生正常的步態、不抖、不打到極限。懸空時腳沒有受力、機身不會傾斜，所以**不代表能在地上走**，只確認程式和方向 |
| 5 | 地上走路 | 開 | 同一個模型放在地上真的走（手在旁邊接，沒有安全繩）：空中 INIT → 放到地上站好 → 按 Enter 開始 → 走路中按任何鍵停回站姿（最多 15 秒）→ 扶住後按任何鍵關扭矩。地上才有腳的反作用力、重心轉移和 IMU 的傾斜回饋，這才是真正的測試 |
| 6 | 報表 | — | 最近一次測試的 `report.md`：每顆馬達的最大／平均追隨誤差、最低／平均電壓、最高溫度、電流與負載暫存器，以及整機最低電壓、總電流（電流換算未校正，標 `A*`） |
| 7 | 鏡像 | — | 另開視窗啟動 `deploy/viewer`（瀏覽器 http://127.0.0.1:8792），下拉選單選 session 重播；勾「跟隨最新資料」可邊測邊看 |
| 8 | 切換模型 | — | 依序切換第 5 輪（預設，抬腳）→ 第 2 輪 → 第 1 輪；選單最上面顯示目前模型，換了之後按 1 燒錄 |

- 建議順序：1 → 2 → 3 → 4 → 5，每次跑完都可以按 6、7。3、4、5 都會先自動做 1 的檢查。
- 安全：3、4、5 開始前要輸入 `yes`；任何時候 Ctrl-C 都會送 `STOP`（扭矩關，腿和尾巴會軟掉）。電壓低於 6.5 V 或追隨誤差過大時韌體自己停機。地上測試結束時扭矩還開著，要先扶住再關。
- 鏡像：每次 3–5 的 session 都存在 `outputs/robot_v3/deploy/sessions/<時間>/`（`console.log`、`servo_telemetry.csv`、`report.md`），可以重播；commit、push 後 desktop 也能看。`PLAY` 沒有 IMU，機身畫成水平。laptop 上沒有 `hardware/robot_v3/viewer.html`（不進 git，要 CAD 環境才能產生），檢視器會改畫 robot v2 的模型並印出警告：關節、IMU 姿態一樣，只有腳掌位置（v3 往外 8 mm）與重心數字有差。
- 校正檔 `deploy/calibration/robot_v3.json` 是從 `robot_v2.json` 複製的（同一組伺服、ID、擺臂，只換腳掌與尾端配重）；換腳掌後用第 2 項確認，並在第 3 項看腳掌在站姿是否平貼。
- 模型（12-15 06:15 改）：預設是第 2 輪 student `v3tightvx`，韌體 `outputs/robot_v3/deploy/firmware_build/20261215_061558`（匯出 `export_student_v3tightvx_20261215_042418_20261215_061534`），在模擬加上實測伺服延遲時速度最準；選單第 8 項可以換成第 1 輪 `v3r1`（韌體 `20261215_034906`，匯出 `export_student_v3_20261215_015946_20261215_034722`），換了之後第 1 項會問要不要燒錄（3、4、5 也會自動燒錄）。選擇理由見 `control/sim2real/log_robot_v3.md`「三輪比較」。第 8 項也可以換成第 5 輪 `v3r5`（12-15 14:53，韌體 `20261215_145337`，匯出 `export_student_v3swing_20261215_123828_20261215_144511`）：模擬中平地＋實測延遲抬腳約 14 mm（第 2 輪約 2 mm）、抬腳前重心先移到支撐腳上；凹凸地面比第 2 輪差，平地測試優先試它。**12-15 15:05 起選單預設改成第 5 輪**（使用者）。三個韌體都是：指令範圍 0.03–0.055 m/s、0.9–1.1 Hz，抬腳指令上限 0（v3 不用抬腳指令）。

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
- **`--place floor`（2026-12-15 新增）**：地上走路（手接）：INIT 後停在站姿直到按 Enter，走路中按任何鍵回站姿，走完停在站姿直到再按一次鍵才 `STOP`；不能和 `--vstop` 低於 6.5 V 一起用。`--model v3`（2026-12-15）：robot v3 student，預設 0.045 m/s、1.0 Hz，紀錄寫到 `outputs/robot_v3/deploy/`。
- 其他參數：`--rate` 0.05–1、`--loops` 1–5、`--vx`（預設 0.05）、`--freq`（預設 v2ft 1.6、v2slow 1.0；實際範圍由韌體依模型檢查）、`--seconds` 1–30、`--vstop` 5.5–7.0（韌體預設 6.5；低於 6.5 只限懸空）、`--port`、`--yes`（略過「是否懸空」的確認）。
- 韌體 0.2 版（`outputs/robot_v2/deploy/firmware_build/`）：v2ft `20261125_155757`（匯出 `20261123_103850`，回放模擬中 vx 0.1 m/s、1.6 Hz 的步態）、v2slow `20261125_155809`（匯出 `20261124_193736`，回放 0.05 m/s、1.0 Hz）。
- 韌體 0.2 的改動：`TELEM 1` 時 `PLAY` 每週期輸出一行 `PLT`（10 顆的位置、目標、電壓、溫度、負載、電流）；`T` 行末端加上每顆的電壓、溫度（共 85 欄，前 65 欄不變）；`STATUS` 的 `MODEL` 行加上 `build=`、`playback=`。
- `PLAY` 期間 PC 送出任何字元都會中止並關扭矩，所以程式等到 `PLAY done` 才送 `STOP`。Ctrl-C 一樣會送 `STOP`。
- 結束時 `STOP` 會關扭矩，腿和尾巴會垂下。紀錄在 `outputs/robot_v2/deploy/sessions/<時間>/`：`console.log`、`servo_telemetry.csv`、`test.txt`、`report.md`。
- 電流換算 6.5 mA／格是 HLS 系列的數值，**HD-1910 尚未校正**（`docs/backlog.md` #21，E4 用電表校正），表中標 `A*`。

## 紀錄

- 2026-11-25：建立；`hanging_test.py`／`.ps1` 從 `deploy/host/` 移來（同日新增，取代 2026-11-23 的 `demo_hanging.ps1`）。報表已用假資料驗證，**實機尚未跑**。
