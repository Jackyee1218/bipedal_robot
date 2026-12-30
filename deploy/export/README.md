# deploy/export：把模型匯出給芒果磚

把 sim2real 的最終學生模型（robot v2：student v2ft）轉成 C 標頭檔，給 [`deploy/firmware`](../firmware/README.md) 編譯；同時產生「標準答案」測試資料，用來確認 C 程式和 PyTorch／模擬完全一致。
這裡的程式用 `tools\isaacpy.cmd` 執行（需要 torch；`record_golden.py` 需要 Isaac 模擬）。實機不需要這個資料夾。

## 產出（`outputs/robot_v2/deploy/export_<模型 run>_<時間>/`，不覆寫）

| 檔案 | 內容 |
|---|---|
| `robot_config.h` | 關節順序、伺服 ID／方向／零點（來自 `deploy/calibration/robot_v2.json`）、預設站姿、關節極限、動作縮放、控制週期、IMU 軸向 |
| `policy_int8.h` | **韌體預設**：int8 權重（每個輸出列一個縮放值）＋輸入正規化，約 276 KB，放進 SRAM |
| `policy_fp32.h` | float32 權重（1.09 MB，只能放 flash；比較用） |
| `golden_mlp.bin` | 256 組輸入 → PyTorch 輸出（fp32 與 int8 兩種） |
| `golden_rollout.bin` | 模擬錄下的原始讀值、學生觀測與模型輸出（站 1 秒 → 走 4 秒，4 台） |
| `student_int8.pt` | 權重換成 int8 還原值的模型，用來在模擬中確認量化後步態不變 |
| `meta.json` | 來源檔案與 SHA256、維度、量化誤差 |

`robot_config.h` 也包含模型訓練時的指令範圍（`CMD_VX_MAX`、`GAIT_FREQ_MIN/MAX`、`CLEARANCE_MAX`，從 `student.pt` 旁的 `config.yaml` 讀出）和 `POLICY_NAME`；韌體依此拒絕範圍外的 `WALK`／`SET`，`STATUS` 的 `MODEL` 行會顯示（2026-11-24 起；較早的匯出沒有，韌體沿用 v2ft 的範圍）。

**為什麼用 int8**：RP2350 只有 520 KB SRAM。float32 權重 1.09 MB 只能放 flash，每 20 ms 從 QSPI flash 讀一遍約需 30 ms，超過控制週期；int8 權重 276 KB 可以整個放進 SRAM。

## 執行

```powershell
set CUSTOM_BIPED_VERSION=2
tools\isaacpy.cmd deploy\export\export_policy.py
tools\isaacpy.cmd deploy\export\record_golden.py --export outputs\robot_v2\deploy\export_<...>
# int8 模型的模擬閉迴路檢查（和 v2ft 的評估相同，最後用 rescore.py 判定）
tools\isaacpy.cmd control\sim2real\evaluate.py --scenario flat_v1 --agent student:outputs\robot_v2\deploy\export_<...>\student_int8.pt --tag v2s1_int8
```

改了校正檔（`deploy/calibration/robot_v2.json`）就重新執行 `export_policy.py`，再重新編譯韌體。

## 紀錄（2026-11-19）

- 匯出 student v2ft：維度 210 → 512 → 256 → 128 → 10，正規化公式 `(x − mean) / (std + 0.01)`（rsl_rl `EmpiricalNormalization`）。
- int8 和 float32 的動作差：最大 0.025、平均 0.0038（標準化動作單位），換算成關節目標最多 0.36°。
- 標準答案：4 台機器人站 1 秒、以 0.10 m/s、1.6 Hz 走 4 秒，都走了 0.44–0.45 m，無跌倒。
- int8 模擬閉迴路結果見 [`docs/results.md`](../../docs/results.md)。

## `make_playback.py`（2026-11-23）

從匯出資料夾的 `golden_rollout.bin` 取一台的走路關節軌跡（去掉前 1 秒站立），寫成 `playback.h` 給韌體的 `PLAY` 指令慢速回放：

```powershell
.venv_fw\Scripts\python.exe deploy\export\make_playback.py [export 資料夾] [--env 0]
```

重新匯出（`export_policy.py`）後，新的匯出資料夾要先放 `golden_rollout.bin`（和校正無關，可從前一個匯出複製）再執行一次。

## 紀錄（2026-11-24）：student v2slow

```powershell
tools\isaacpy.cmd deploy\export\export_policy.py --student outputs/robot_v2/control/sim2real/student_v2slow_20261123_181749/student.pt
tools\isaacpy.cmd deploy\export\record_golden.py --export <匯出資料夾> --student <同上> --vx 0.05 --freq 1.0
```

- 匯出 `export_student_v2slow_20261123_181749_20261124_193736`：int8 與 fp32 動作差最大 0.019（關節目標 0.27°）；標準答案 4 台以 0.05 m/s、1.0 Hz 走 4 秒，0.24–0.25 m、無跌倒。
- int8 模擬閉迴路（`eval_<慢場景>_v2slow_int8_20261124_*`）：見 [`docs/results.md`](../../docs/results.md)「v2 慢步態模型 student v2slow」。

## 紀錄（2026-12-13）：在 desktop 重新匯出 student v2slow

student v2slow（`student.pt` SHA256 `5d8e822e…27fb9`）由組員提供，放回 `outputs/robot_v2/control/sim2real/student_v2slow_20261123_181749/`（2026-12-13 起和匯出、韌體一起進 git）。desktop 第一次使用要先 `tools\isaacpy.cmd simulation\robot_assets\convert_usd.py --version 2`（USD 不進 git）。

- 匯出 `export_student_v2slow_20261123_181749_20261213_224423`：int8 與 fp32 動作差最大 0.0185（關節目標 0.27°），和 11-24 的匯出相同。
- 標準答案（`--vx 0.05 --freq 1.0`）：4 台走 0.248／0.238／0.244／0.239 m、無跌倒，和 11-24（0.24–0.25 m）一致 → desktop 的模擬環境和原本的電腦結果相同。
- `make_playback.py`：202 幀（4.04 秒），關節擺幅 20–61°。

## 紀錄（2026-12-15）：robot v3 student

```powershell
$env:CUSTOM_BIPED_VERSION = "3"
tools\isaacpy.cmd deploy\export\export_policy.py --student outputs/robot_v3/control/sim2real/student_v3_20261215_015946/student.pt
tools\isaacpy.cmd deploy\export\record_golden.py --headless --export <匯出資料夾> --student <同上> --vx 0.045 --freq 1.0 --scenario flat_slow_v2
.venv_fw\Scripts\python.exe deploy\export\make_playback.py <匯出資料夾>
```

- 匯出 `outputs/robot_v3/deploy/export_student_v3_20261215_015946_20261215_034722`：int8 與 fp32 動作差最大 0.030（關節目標 0.43°）；v3 訓練沒有抬腳範圍 → `CLEARANCE_MAX 0`（韌體拒絕非 0 的抬腳指令）。
- `record_golden.py` 改成記錄策略實際看到的抬腳輸入（v3 是 0，env 內部的 `clearance_cmd` 是固定目標 0.02），否則韌體單元測試觀測誤差 0.02。新增 `--scenario`（v3 用 `flat_slow_v2`，含伺服速度上限）。
- 標準答案 4 台以 0.045 m/s、1.0 Hz 走 4 秒：0.195–0.203 m、無跌倒；回放 202 幀。int8 模擬閉迴路：平地 88%、中等隨機化 84%，跌倒 0%。
- **12-15 06:15 部署改用第 2 輪 student**（同樣的指令，`student_v3tightvx_20261215_042418`）：匯出 `export_student_v3tightvx_20261215_042418_20261215_061534`，int8 與 fp32 動作差最大 0.024（0.34°）；標準答案 4 台 0.200–0.212 m；回放 202 幀，關節擺幅 12–31°（腿）、78°／53°（尾巴）；韌體單元測試 ALL PASSED（int8 vs PyTorch 動作差最大 0.014），建置 `firmware_build/20261215_061558`。第 1 輪的匯出與韌體保留作備用（`hanging_test.py --model v3r1`）。
- **12-15 14:45 第 5 輪 student 也匯出**（`student_v3swing_20261215_123828`，抬腳曲線＋重心裕度獎勵，`control/sim2real/log_robot_v3.md` 第 5 輪）：匯出 `export_student_v3swing_20261215_123828_20261215_144511`，int8 與 fp32 動作差最大 0.031（0.44°）；標準答案 4 台 0.198–0.206 m；回放 202 幀，關節擺幅 18–36°（腿，比第 2 輪大，抬腳較高）、87°／41°（尾巴）；韌體單元測試 ALL PASSED（int8 vs PyTorch 動作差最大 0.0127），建置 `firmware_build/20261215_145337`（`hanging_test.py --model v3r5`，選單第 8 項）。int8 閉迴路：平地＋實測延遲 100%／0%（抬腳 13.4 mm、抬腳瞬間最差裕度 +1.2 mm）、中等隨機化 79%／0%（fp32 82%）。
- **12-18 g2r student 匯出**（`student_g2r_20261218_102212`，實測重心＋直立蹲起步＋前傾限制重新訓練，`docs/decisions.md` #44）：匯出 `outputs/robot_v3/deploy/export_student_g2r_20261218_102212_20261218_112629`，指令範圍同 g2c（0.05–0.10 m/s、1.5–2.0 Hz）。int8 與 fp32 動作差最大 0.016（0.23°）。int8 模擬閉迴路（實測重心，100 個 episode）：從預設站姿起步 52%／0% 跌倒，從直立蹲起步 55%／0%。
  - **laptop 上機前要做**：在 `deploy/field_tests/hanging_test.py` 的 `MODELS` 加 `g2r`（設定同 `g2c`、`export` 換成上面的資料夾），並讓 `v3_menu.py` 能切換到 g2r、編譯它的韌體。
  - 現在的韌體站的是預設站姿，g2r 訓練時也練過從預設站姿起步，可以直接測。韌體改站直立蹲的規格見 `control/sim2real/log_robot_v3.md` 12-18（之後再做）。
- **12-23 g2t2 student 匯出**（`student_g2t2_20261222_230836`，會轉向，`docs/decisions.md` #45）：`outputs/robot_v3/deploy/export_student_g2t2_20261222_230836_20261223_001428`。`robot_config.h` 多了 `HEADING_ERROR_CLIP 0.5`（從 student 的 `config.yaml` 讀出；舊模型沒有這行，韌體就拒絕轉向指令）。int8 與 fp32 動作差最大 0.013（0.19°），int8 模擬閉迴路 75%／0% 跌倒，轉向到位率與原模型相同。
- **12-23 g2t4 student 匯出**（`student_g2t4_20261223_193514`，變向較省力）：`outputs/robot_v3/deploy/export_student_g2t4_20261223_193514_20261223_195628`。int8 與 fp32 動作差最大 0.0145（0.21°），韌體主機測試全過。

## 紀錄（2026-12-30）：`steer-v2`（g2u21mix）

```powershell
tools\isaacpy.cmd deploy\export\export_policy.py --student outputs/robot_v3/control/sim2real/g2/student_g2u21mix_20261230_224344/student.pt
tools\isaacpy.cmd deploy\export\record_golden.py --headless --export <匯出資料夾> --student <同上> --scenario flat_turn_fast_v1 --vx 0.10 --freq 1.5
```

- 匯出 `export_student_g2u21mix_20261230_224344_20261230_224351`：int8 與 fp32 的關節目標最大差 0.14°；標準答案 4 台走 0.32–0.33 m、無跌倒；主機測試 fp32、int8 都通過。
- `record_golden.py` 改成從站姿開始（`init_pose_offset=None`）：原本從蹲姿出生、第一拍動作為 0，膝蓋會一次跳 26° 而跌倒，實機沒有這種情況。這支程式在檢查失敗時仍可能回傳 0，要看輸出有沒有 `[golden] … distance`。
