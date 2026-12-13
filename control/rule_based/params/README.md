# rule_based/params：步態參數檔（實驗二）

`optimize.py`（CEM）找到的 `GaitParams` 數值。評估、錄影、診斷與之後的資料收集都用 `--params <檔案>` 載入；
沒有列出的參數使用 `config.py` 的預設值（和機器人大小有關的由 robot 模組推導）。檔名開頭標示機器人版本。

| 檔案 | 來源 | 100 episode 評估 | 狀態 |
|---|---|---|---|
| `robot_v1_cem1_best.json` | 第一輪 CEM（24 參數、30 代，目標函數含速度／側向／方向誤差） | 成功率 100%、跌倒 0%、側向 0.019 m、方向 0.9° | **採用**（robot v1） |
| `robot_v3_cemq1_best.json` | robot v3、慢步態 `flat_slow_v1`（0.03–0.08 m/s、0.8–1.2 Hz），從 v1 參數出發 CEM 30 代，目標函數另加步態品質（`--w_gap 0.5 --w_flat 0.3 --w_lift 0.5 --w_cp 0.3 --w_slip 0.2`） | 200 episode：成功率 100%、跌倒 0%、側向 0.024 m、方向 1.6°；腳距 ≥ 20 mm、抬腳 20 mm、著地 roll 0.1° | 被第二版取代（使用者：側向平衡不能只靠尾巴） |
| `robot_v3_lean1_best.json` | 同上，控制器加軀幹側傾＋抬腳曲線，評分另加 `--w_fast 0.5 --w_torque 0.3`（關節接近速度上限、超過額定扭矩） | 200 episode：成功率 97.5%、跌倒 0%、推擠 98.5%；側傾 9.9°、尾巴 29.7°；接近速度上限 0%、超過額定 0% | **使用者通過（2026-12-14，`decisions.md` #39），v3 訓練的老師** |

搜尋過程與完整輸出在 `outputs/robot_v1/control/rule_based/cem1_20261001_000238/`（history.json、final.json、objective.json）；v3 在 `outputs/robot_v3/control/rule_based/cem_v3q1_20261214_020228/`。
