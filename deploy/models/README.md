# deploy/models：可以拿來用的模型

對外名稱、狀態與檔案位置的唯一清單，2026-12-24 建立（`docs/decisions.md` #49）。機器可讀的版本是 [`models.json`](models.json)，測試選單與 `hanging_test.py` 直接讀它。
怎麼燒錄和操控見 [`deploy/OPERATION.md`](../OPERATION.md)。

| | `straight-v1` | `steer-v1` | `steer-v2` |
|---|---|---|---|
| 舊代號 | g2r | g2t8 | g2u21mix |
| 狀態 | **已凍結，實機可直走** | **實機未通過**，由 `steer-v2` 接替 | **還沒上實機**，只在模擬中測過 |
| 能做什麼 | 直走。不轉向、不修正方向 | 前進、原地轉、邊走邊轉、放開搖桿站住 | 同 `steer-v1` |
| 操控 | 板鍵、USB | Xbox 藍牙、板鍵（只能直走）、USB | 同 `steer-v1` |
| 指令 | 0.05–0.10 m/s、1.5–2.0 Hz；預設 0.10 m/s、1.5 Hz | 同左 | 同左 |
| 實機結果 | 使用者實機直走 3 m（2026-12-22）；0.05 m/s 走滿 30 秒無故障（2026-12-18） | 約 57 秒不跌倒、無故障，但前進時會抖、左右扭（`docs/backlog.md` #46） | 沒有 |
| 固定評估集成功／跌倒（模擬，平地） | 47%／0%，沒達標的多半是方向或速度 | 100%／0% | 見下兩列 |
| 固定評估集成功／跌倒（模擬，隨機條件） | 19%／1% | 78%／0% | 見下兩列 |
| 部署門檻通過率（模擬，int8，平地／隨機條件；門檻 95%） | 100／47%（100 次） | 100／91%（1000 次） | **100／96%**（1000 次） |
| 不規則地面 ±4 mm 通過率（模擬，int8，500 次；門檻 85%） | 75% | 93% | **100%** |
| 貼近實機的條件，直走後／轉彎後跌倒（模擬） | 未測 | 6.1／10.9% | **1.4／3.9%** |

「成功」是較早的判定（走的距離），「部署門檻」是 `control/sim2real/scoring.py`（不跌倒、速度差 25% 內、方向差 10° 內），兩者不能互比。

模擬成績好不代表實機好：`steer-v1` 的模擬成績較高，實機卻比 `straight-v1` 抖。選模型以「狀態」為準。`steer-v2` 針對這一點重新訓練，但**還沒有實機證據**。

## 檔案

路徑都從專案根目錄算起，全部在 git 裡（不在 LFS）。

| 檔案 | `straight-v1` | `steer-v1` | `steer-v2` |
|---|---|---|---|
| 訓練後的模型（PyTorch） | `outputs/robot_v3/control/sim2real/g2/student_g2r_20261218_102212/student.pt` | `outputs/robot_v3/control/sim2real/g2/student_g2t8_20261224_011915/student.pt` | `outputs/robot_v3/control/sim2real/g2/student_g2u21mix_20261230_224344/student.pt` |
| 匯出（int8 C 標頭，編譯韌體用） | `outputs/robot_v3/deploy/export_student_g2r_20261218_102212_20261218_112629/` | `outputs/robot_v3/deploy/export_student_g2t8_20261224_011915_20261224_015401/` | `outputs/robot_v3/deploy/export_student_g2u21mix_20261230_224344_20261230_224351/` |
| **可直接燒錄的韌體** | `outputs/robot_v3/deploy/firmware_build/20261224_113154/biped_runtime.uf2` | `outputs/robot_v3/deploy/firmware_build/20261224_113157/biped_runtime.uf2` | `outputs/robot_v3/deploy/firmware_build/20261230_225801/biped_runtime.uf2` |
| 韌體 SHA256 開頭 | `93e931b349d71c73` | `5ec98ba46687fdf2` | `1620f1fd7ad371f2` |

- `straight-v1`、`steer-v1` 的韌體都在 2026-12-24 用同一份程式碼與新的 IMU 校正編譯，主機測試全過。**這兩個檔案本身還沒燒到機器人上**；實機用過的是相同模型、較早編譯的版本（`20261224_111952` 沒有進 git、`20261223_175702`、`20261224_095812`）。
- `steer-v2` 的韌體在 2026-12-30 編譯，韌體原始碼、IMU 校正與設定都和 `steer-v1` 相同，只換模型；主機測試與「韌體接模擬」的操控測試（`deploy/stick_sim/drive.py --selftest`）全過，**沒有燒過任何機器人**。
- 韌體內含這一台 robot v3 的伺服零點與 IMU 校正。**不能直接燒到另一台機器人**，要先重新校正、匯出、編譯。
- 模型輸入 210 維（5 幀 × 42）、輸出 10 個關節，50 Hz；定義在 `core/interface_v2.py`。

## 命名規則

- 對外名稱是 `<能力>-v<N>`：`straight` 只會直走，`steer` 會轉向。
- 模型重新訓練後用新的編號（例如 `steer-v1` → `steer-v2`），舊的保留、不覆蓋。狀態寫在 `models.json`，不寫進名稱。
- 訓練代號（g2r、g2t8…）保留在 run 資料夾、訓練紀錄、舊的測試紀錄，以及韌體回報的 `MODEL student_g2r_…`。**那些是歷史紀錄，不改名。** 看到舊代號時用上表對照。
- 其他代號（g2t2、g2t4、g2c、v3r5…）是淘汰的測試版，用 `v3_test.cmd --old` 才會出現。

## 新增或更新模型

1. 匯出：[`deploy/export/README.md`](../export/README.md)。
2. 在 `models.json` 加一筆，`code` 是訓練代號，`export` 是匯出資料夾名稱。
3. 用選單 `b` 編譯；選單會自動使用該匯出最新的韌體。更新 `released_build` 與上表。
4. 實機通過後才把 `validated_on_robot` 改成 `true`，並在 `docs/decisions.md` 記一筆。
