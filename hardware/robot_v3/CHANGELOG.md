# v3 CHANGELOG（相對於 v2）

**起因**（2026-12-14，`docs/backlog.md` #28、#29、#30）：實機走路時兩腳互踩、滑倒；模擬（student v2slow，1.0 Hz）中兩腳最近距離中位數只有 3.7 mm，
18% 的時間鞋底相碰（`deploy/viewer/README.md`）。v2 站姿時兩腳內緣只差 5 mm，兩側 hip_roll 各內收 1° 就會相碰（`robot_v2/reports/interference.md` 第 4 節）。
另外電池和板子實際比模型重（電池 115.8 g、板子約 50 g，模型是 60 g、13 g）。

**狀態：候選版，尚未凍結**（使用者確認零件、量好電池位置與泡棉厚度後才打 tag `robot-v3`）。

## 參數

| 項目 | v2 | v3 | 原因 |
|---|---|---|---|
| `legs.foot.offset_y`（新增） | 0 | **8 mm（往外）** | 腳掌中心從腳踝正下方往外移，兩腳內緣 5 → 21 mm。腳掌尺寸 90 × 55 mm 不變。10 mm 時內緣和腳踝擺臂切齊、螺絲頭凸出，再外移也沒用；8 mm 讓腳掌比螺絲頭多 0.65 mm（`design_calc.md` 第 1 節） |
| `tail.tip.mass` | 40 g | **60 g** | 補回腳掌外移損失的單腳平衡（`design_calc.md` 第 2 節）；列印座不變，鋼配重 28.5 → 48.5 g |
| `electronics.battery.mass`、`mass_center`（新增） | 60 g、殼內 | **115.8 g**（實秤）、**殼頂** | 使用者 2026-12-14：電池、板子放在機殼頂上。暫定電池平放在頂蓋、板子疊在上面（中心 x 56 mm）；`center` 仍是殼內的安裝位置，殼體不變 |
| `electronics.board.mass` | 13 g（佔位） | **50 g**（使用者估計） | 同上 |
| 站姿 | hip_pitch −3.6°、ankle −30.4° | **hip_pitch −4.0°、ankle −30.0°**（膝 34° 不變） | `check_static.py` 重算：電子部件變重把重心往前拉，尾端加重又拉回來，結果和 v2 幾乎相同 |

**需要重印的只有腳掌（`foot`）**；尾端（`tail_tip`）列印座不變，只換配重。

## 產生程式的修改（v1、v2 的輸出不變，`offset_y` 預設 0）

- `parts.py`：腳底板與 TPU 腳墊放在 `y + offset_y`，連接腳踝的擺臂位置不變。腳掌前後對稱，所以**右腳用同一個 STL，水平轉 180° 即可**。
- `build_urdf.py`：腳掌碰撞箱中心放在外移後的位置（左 +y、右 −y）。
- `check_static.py`：腳底高度與單腳支撐的「腳掌內緣」都加上外移量。
- `build_viewer.py`、`viewer_template.html`、`deploy/viewer/viewer.html`：支撐多邊形、兩腳距離改用外移後的腳掌。
- `core/robots/custom_biped.py`：新增 `FOOT_LATERAL_OFFSET`。
- 新增 `foot_variants.py`（腳掌方案比較圖）、`tail_mass_study.py`（外移 × 尾端加重的靜態計算）。

## 結果（v2 → v3）

| 項目 | v2 | v3 |
|---|---|---|
| 站姿兩腳內緣距離 | 5 mm | **21 mm** |
| 兩側 hip_roll 同時內收、腳掌開始相碰 | 1° | 3° 以內 0 重疊（估算 3.3°；6° 時重疊） |
| 干涉檢查 | 0 | 0 |
| 總重 | 670 g | **783 g** |
| 站姿 base 離地／全身重心 | 176 mm／(−23.5, 0, 143.9) mm | 176.5 mm／(−22.6, 0, **161.1**) mm |
| 單腳支撐（尾巴置中）hip_roll／hip_pitch／knee 靜態扭矩 | 53%／43%／52% 額定 | 50%／50%／61%（hip_roll 是軀幹側傾 25° 時的值，電池在殼頂側傾時重心移得較多） |
| tail_pitch 撐住尾巴的靜態扭矩 | 38% | 55% |
| 單腳支撐裕度，尾巴擺 −30°／−45° | +8.8／+13.5 mm | +3.0／+8.6 mm |
| 尾巴擺 30° 的重心側移（靜態） | 11.3 mm | 13.5 mm |
| 原地抬腳最高（腳掌水平） | 24 mm | 25 mm |
| 腳掌前後可移動範圍 | ±67 mm | ±66 mm |
| URDF 檢查／模擬站立 5 秒 | 0 warning／通過 | 0 warning／通過（base 高度不變、傾斜最大 1.3°、水平漂移 0；`outputs/robot_v3/simulation/robot_check/20261214_013646/`（電池、板子在殼頂）） |

### 代價

單腳平衡仍比 v2 差：尾巴要多擺約 15° 才有 v2 的裕度（v3 −45° 的 +8.6 mm ≈ v2 −30° 的 +8.8 mm）。
整機重 113 g（+17%），各關節靜態扭矩約增加 7–17 個百分點；走路時的實際負載要等 v3 訓練完成後用 `evaluation/load_analysis` 量。
