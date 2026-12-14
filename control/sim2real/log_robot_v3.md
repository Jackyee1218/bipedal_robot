# sim2real 執行紀錄：robot v3（2026-12-14 起）

robot v3 候選版（`hardware/robot_v3/`，未凍結；分支 `robot-v3`）的 sim-to-real 訓練。數字見 [`docs/results.md`](../../docs/results.md)「robot v3」，
平地訓練的過程見 [`control/flat_pipeline/log_robot_v3.md`](../flat_pipeline/log_robot_v3.md)。
所有指令先設 `CUSTOM_BIPED_VERSION=3`，產出在 `outputs/robot_v3/control/sim2real/`，背景腳本與 log 在 `outputs/robot_v3/control/sim2real/logs/`。

## 開始前的決定

| 項目 | 決定 | 出處 |
|---|---|---|
| 是否進入 sim2real | 使用者 2026-12-14：平地結果接受，開分支 `robot-v3`、進入 sim2real；v3 硬體尚未凍結（`backlog.md` #29、#30），硬體改了要重新訓練 | `decisions.md` #40 |
| 起點 | **從 v3 平地最終模型重新產生 teacher**（`iter3_distill_20261214_202609/model.pt`，第一層補 0 到 55 維），不從 v2 的 teacher 接續：v2 的模型沒有腳距、滑腳、腳掌平貼的訓練 | `backlog.md` #31 |
| actor／student 觀測 | 沿用介面 v2（teacher 55 維、student 5 × 42 = 210 維），韌體 `obs.c` 不用改；**抬腳輸入固定 0**（實機不送抬腳指令） | `decisions.md` #37、2026-10-06 |
| 指令範圍與伺服 | 0.9–1.1 Hz、0.03–0.055 m/s、伺服速度上限 5.2 rad/s（和平地訓練相同） | `decisions.md` #39 |
| 隨機化與地形 | 沿用中等隨機化（延遲 0–40 ms、kp／kd ±30%、扭矩上限 ±20%、摩擦 0.4–1.2、質量 ±15%）與 ±8 mm 凸起 curriculum、推擠 0.25 m/s | 2026-10-06 |
| 步態多樣性 | 站立、原地踏步、啟動／停止、速度變化（每 3–6 秒換指令）；**不再變化抬腳高度**（抬腳是固定 20 mm 的獎勵目標） | 2026-10-06、`decisions.md` #37 |
| 部署門檻 | 平地與中等隨機化 ≥ 95%、不規則地形 ≥ 85%、各難度跌倒 ≤ 5%（`rescore.py` 的 sim-to-real 判定） | 2026-10-06 |

## 為 v3 做的修改（2026-12-14）

- **抬腳輸入**（`simulation/env/biped_env.py` `_observations_v2`）：固定的 `clearance_target` 原本也會出現在 student 與 teacher 的 `clearance_cmd` 輸入（0.02），
  實機送 0，等於給了訓練範圍外的輸入。改成只有 `gait_var.clearance_range` 開啟時才把抬腳指令放進輸入，其他情況為 0。
  以前的 run 不受影響：v1／v2 的 sim2real 要嘛有 `clearance_range`、要嘛沒有任何抬腳目標；`clearance_target` 是 v3 平地訓練才加的，只用觀測 v1（44 維，沒有這一項）。
- **場景**（`simulation/env/scenarios.py`，新增，不改舊場景）：訓練 `dr_rough_gait_slow_train_v2`；評估 `flat_slow_v2`（平地已有）、`dr_slow_v2`、`rough_eval_slow_v2`、
  `dr_rough_eval_slow_v2`、`gait_eval_slow_v2`。和 v2slow 的 `_v1` 場景相比只改指令範圍與步態變化（`_GAIT_VAR_V2` 沒有抬腳範圍）。
- **設定**（`control/sim2real/config.py` `apply_v3_profile`，`CUSTOM_BIPED_VERSION=3` 時自動套用）：
  - teacher 從 v3 平地模型開始，1500 iterations，探索 std 0.05、學習率 3e-5（平地 PPO 的教訓，`flat_pipeline/log_robot_v3.md` 問題 10）。
  - `TeacherCfg.override_std`（新）：載入 checkpoint 後才設定 std。原本的 `init_std` 會被 checkpoint 裡存的 std 蓋掉，v1／v2 的 teacher 其實都是用起點 checkpoint 的 std。
  - 獎勵：v3 平地那一組（腳距、滑腳、3 秒低通側向速度、超過額定扭矩、固定 20 mm 抬腳）照用；
    v1 的 sim2real 覆寫只保留放寬步態時鐘（`gait_contact` 1.0）與 `sigma_heading` 0.1。
    `sigma_vx` 維持 v3 的 0.03（v1 的 0.05 是 v3 速度範圍的兩倍），`obs_lateral` 只拿掉側向位置項（v3 已有側向速度項）。

## 執行紀錄

- 回歸檢查與 teacher 試跑（1024 環境 × 60 iterations）：`logs/smoke.sh`。
- 回歸檢查：v3 平地最終模型在固定集重跑，`stats.json` 和修改前（`iter3_eval_distill_slipfix_20261214_221457`）**完全相同**（`iter3_eval_distill_regress_s2r_20261214_223655`）。
- teacher 試跑 `teacher_v3smoke_20261214_223911`（1024 環境 × 60 iterations，不使用）：補 0 後和平地模型輸出差異 0、std 0.05 生效、actor 開始更新後沒有崩潰。
  起點在訓練場景（中等隨機化＋凸起 curriculum＋推擠 0.25 m/s＋站立／啟停）下跌倒 55–65%；超過額定扭矩的扣分是最大的負項（每秒約 −2，跌倒那幾下扭矩最大）。
- **teacher `teacher_v3_20261214_224248`**（4096 環境，顯示卡 6.9／8 GB，每個 iteration 約 2.9 秒，1500 iterations 約 75 分鐘；log `logs/teacher_v3.log`）：
  暖身（前 50 次 actor 凍結）跌倒 58–68%；actor 開始更新後第 80 次 30%、第 120 次 15%、第 200 次 6%，平均 reward 從 −26 轉正到 +16，**沒有崩潰，也沒有學成提早跌倒**。
- 接續腳本 `logs/chain_after_teacher.sh`（背景等 teacher 跑完）：student 蒸餾 → 5 個評估場景（student `--tag v3`，平地模型 `--tag flat3` 當對照）→ teacher 在組合場景的參考 → `rescore.py`；進度寫在 `logs/chain.log`。
- teacher 跑完（12-14 23:49，3990 秒）：訓練場景中跌倒率第 300 次 8% → 第 400 次後 0–8%（最後 100 次平均約 3%）、平均 reward +30–35、扭矩飽和 39% → 0.4–0.6%、超過額定的扣分 −1.8 → −0.23／秒，最終 std 0.02。
- **問題：student 蒸餾在 desktop 慢了約 12 倍**（12-15 01:53 發現）：每輪約 125 秒（v2 student 在同樣 4096 環境 × 120 輪下總共 1273 秒，每輪約 11 秒）。原因是 DAgger 資料緩衝區 `buffer_steps` 4,000,000 × 210 維放在 GPU 上，約 3.4 GB，和粗糙地形環境一起把 RTX 5060 的 8 GB 用滿（`nvidia-smi` 顯示 7849 MiB），Windows 把超出的部分放到系統共享記憶體，速度大幅下降（第 1 輪緩衝區才 160 萬筆就從 7 秒變 28 秒）。
  - **解法**（使用者決定停掉重跑）：`StudentCfg.buffer_device`（預設 `"env"`，v1／v2 不變；v3 profile 設 `"cpu"`），緩衝區放在系統記憶體（pinned），每個小批次再複製到 GPU；資料量、環境數、輪數都和 v2 相同，訓練配方沒變。
  - 試跑 6 輪 `student_v3smokecpu_20261215_015754`：每輪 8–10 秒（緩衝區滿 400 萬筆時 9.9 秒，原本 60–125 秒），val_mse 與原本同輪相近（第 5 輪 0.00169 vs 0.00176）。120 輪預計約 20 分鐘。
  - 停掉的 run 改名為 `aborted_student_v3_20261214_235042`（跑到第 60 輪，log `logs/student_v3_aborted_gpubuf.log`），不使用。重跑用 `logs/chain_student_cpubuf.sh`（與 `chain_after_teacher.sh` 相同，只拿掉等 teacher 的部分）。

### student v3 結果（`student_v3_20261215_015946`，12-15 02:20，1287 秒）

- 蒸餾：val_mse 0.00501 → 0.00164（第 6 輪後 β = 0，只靠 student），每輪 4096 環境約跌倒 5 次。
- 固定集 100 episode（`rescore.py`，sim-to-real 判定：沒跌倒、速度在指令 ±25%、方向誤差 < 10°）。平地模型 `flat3`（`iter3_distill_20261214_202609`，44 維）零樣本當對照：

| 場景 | student v3 成功／跌倒 | 速度比 p10／p50／p90 | 方向最大誤差 p50／p90 | flat3 成功／跌倒 |
|---|---|---|---|---|
| `flat_slow_v2` | 92%／0% | 1.09／1.17／1.24 | 0.9°／1.1° | 100%／0% |
| `dr_slow_v2` | 83%／0% | 0.74／0.85／1.11 | 2.0°／5.1° | 9%／39% |
| `rough_eval_slow_v2` | 70%／0% | 0.71／0.93／1.08 | 5.3°／16.4° | 1%／96% |
| `dr_rough_eval_slow_v2` | 14%／0% | 0.19／0.50／0.88 | 7.9°／24.8° | 0%／94% |
| 同上，teacher v3（55 維特權） | 12%／2% | 0.19／0.49／0.95 | 9.3°／23.4° | — |

- **判讀**：強健性大幅提升（flat3 一遇到隨機化或凸起就跌 39–96%，student 全部 0%），但**沒通過部署門檻**（平地、中等隨機化 ≥ 95%，粗糙 ≥ 85%）：失敗幾乎全是速度。平地快 17%，隨機化時慢 15%，隨機化＋凸起時只走到一半。teacher 在組合場景也一樣（速度比 0.49），所以問題出在 teacher 的取捨（遇到困難就放慢、換取不跌倒），不是蒸餾造成的。`track_vx = exp(−(誤差/0.03)²)` 在指令 0.04 m/s 只走一半時仍有 0.64 分，對 v3 這麼窄的速度範圍來說太寬鬆。
- `gait_eval_slow_v2`（站立、啟停、零速指令）第一次因為網路中斷沒跑成（Isaac 要從網路載入地面 USD `default_environment.usd`），12-15 重跑（`logs/int8_gait.sh`）：student v3 100%／0%，flat3 91%／8%。
- **下一步（12-15 自行執行）**：從 teacher v3 接續 600 次，`sigma_vx` 0.03 → 0.015（`--env_preset tight_vx`，std 0.03），再蒸餾、評估（`logs/chain_tightvx.sh`）。較好就換掉部署用的模型，否則實機測試仍用這個 student（不跌倒、速度偏差在實機上可以接受）。

### 實機部署準備（12-15，給使用者 12-15 下午的實機測試）

- 校正檔 `deploy/calibration/robot_v3.json`：從 `robot_v2.json` 複製（同一組伺服、ID、擺臂，v3 只換腳掌與尾端配重），換腳掌後要確認腳踝零點。
- deploy 工具改成依 `CUSTOM_BIPED_VERSION` 選 robot 版本（預設 2，舊指令不變）：`robot_cli.py`、`joint_probe.py`、`make_playback.py`、`build_firmware.sh`、`build_host_tests.sh`；`hanging_test.py` 新增 `--model v3`、`--place floor`；`record_golden.py` 新增 `--scenario`；`export_policy.py` 在沒有抬腳範圍時寫 `CLEARANCE_MAX 0`。
- **問題**：`record_golden.py` 記錄的是 env 內部的 `clearance_cmd`（v3 固定 0.02），但策略看到的是 0（`decisions.md` #37）→ 韌體單元測試觀測誤差 0.02 而失敗。改成記錄策略實際看到的值後全部通過。
- 匯出 `outputs/robot_v3/deploy/export_student_v3_20261215_015946_20261215_034722`：int8 與 fp32 動作差最大 0.030（關節目標 0.43°）；標準答案（`flat_slow_v2`、0.045 m/s、1.0 Hz）4 台走 4 秒 0.195–0.203 m、無跌倒；回放 202 幀，關節擺幅 15–25°（腿）、72°／51°（尾巴 yaw／pitch）。
- int8 模擬閉迴路（`student_int8.pt`）：`flat_slow_v2` 88%／0%、`dr_slow_v2` 84%／0%（fp32 92%／83%），和原模型相當。
- 韌體單元測試 ALL PASSED（int8 vs PyTorch 動作差最大 0.018）；建置 `outputs/robot_v3/deploy/firmware_build/20261215_034906`。
- 測試選單 `deploy/field_tests/v3_test.cmd`（`v3_menu.py`），用假板子跑過地上流程（指令順序 ALIGN → INIT → STAND → TELEM → Enter → WALK → 按鍵 → STAND → 按鍵 → STOP）與報表。

### 第 2 輪：速度追隨收緊（`v3tightvx`，12-15 03:56–04:56）

- teacher：從 teacher v3 接續 600 次，`--env_preset tight_vx`（`sigma_vx` 0.03 → 0.015），std 0.03（`teacher_v3tightvx_20261215_035729`，訓練中跌倒 0–3%）。組合場景：成功 12 → 21%、速度比 p50 0.49 → 0.63、方向 p90 23 → 18°、跌倒 2 → 1%。
- student `student_v3tightvx_20261215_042418`（蒸餾 24 分鐘，GPU 6.1 GB，每輪 8 秒）：

| 場景 | 第 1 輪 | 第 2 輪 | 速度比 p50（1 → 2） |
|---|---|---|---|
| 平地 | 92%／0% | 52%／0% | 1.17 → 1.25 |
| 中等隨機化 | 83%／0% | 92%／0% | 0.85 → 0.97 |
| 粗糙 | 70%／0% | 75%／4% | 0.93 → 1.04 |
| 隨機化＋粗糙 | 14%／0% | 27%／3% | 0.50 → 0.58 |
| 站立／啟停 | 100%／0% | 100%／0% | — |

- **判讀**：student 量不到自己的速度（只有 IMU 與關節），只能用「平均」的步態去對應指令；teacher 永遠在隨機化下訓練，學到的是補償隨機化平均損失的步態。`flat_slow_v2` 的伺服延遲是 0 ms，是訓練範圍 0–40 ms 最輕鬆的一端，所以在那裡偏快（第 2 輪更明顯）。實測 HD-1910 的延遲是 20–35 ms（`deploy/actuator_bench` E1／E2），實機比較接近隨機化場景。→ 新增評估場景 `flat_delay_slow_v2`（平地＋延遲 20–30 ms），所有 v3 student 都評估（`logs/chain_delay.sh`）。
- 粗糙地形：訓練的地形課程只有走到指令距離 80% 才升級、跌倒才降級；v3 在凸起上只走到一半速度 → 停在起始的 0–6 級，幾乎沒練到評估的第 9 級（±8 mm）。→ 第 3 輪。

### 第 3 輪：所有凸起等級都練到（`v3rough`，12-15 04:58 起）

- 使用者 12-15：凸起也可以當作腳底墊子的不平，持續訓練看看。新場景 `dr_rough_gait_slow_train_v3`（`init_level_max` 9：一開始平均分布在 0–9 級，跌倒仍會降級），`biped_env` 新增 `Metrics/terrain_level`、`Metrics/terrain_level_top3_frac` 紀錄（只記錄；回歸檢查 `eval_flat_slow_v2_flat3_regress_*` 與原本完全相同）。
- teacher 從第 2 輪 teacher 接續 1000 次（`tight_vx`、std 0.03）→ student（同場景）→ 5 個場景＋`flat_delay_slow_v2`（`logs/chain_rough.sh`、`chain_delay.sh`）。
- teacher `teacher_v3rough_20261215_045855`（41 分鐘，GPU 6.7 GB）：訓練中跌倒約 1%，地形等級平均約 4.2、在最難 3 級的比例約 27%（所有等級都有練到）。組合場景 17%／1%（第 2 輪 21%／1%）。
- student `student_v3rough_20261215_054132`（21 分鐘）。

### 三輪比較與部署選擇（12-15 06:15）

成功／跌倒（速度比 p50）。`flat_delay_slow_v2` = 平地＋伺服延遲 20–30 ms（實測 HD-1910 的範圍），最接近實機：

| 場景 | 第 1 輪 v3 | 第 2 輪 v3tightvx | 第 3 輪 v3rough |
|---|---|---|---|
| 平地（延遲 0） | 92%／0%（1.17） | 52%／0%（1.25） | **99%／0%（1.00）** |
| **平地＋實測延遲** | 100%／0%（0.90） | **100%／0%（0.99）** | 88%／0%（0.86） |
| 中等隨機化 | 83%／0%（0.84） | **92%／0%（0.97）** | 46%／0%（0.73） |
| 粗糙（±8 mm 凸起） | 70%／0%（0.93） | 75%／4%（1.04） | **91%／2%** |
| 隨機化＋粗糙 | 14%／0%（0.50） | **27%／3%（0.58）** | 15%／1%（0.22） |
| 站立／啟停 | 100%／0% | 100%／0% | 100%／0% |

- **判讀**：三個 student 都沒通過全部門檻，差別在「平均步態」對準哪一種情況：第 1 輪介於中間；第 2 輪對準有延遲、有隨機化的情況（沒延遲時偏快）；第 3 輪對準沒延遲的平地，凸起上走得好，但一有延遲或隨機化就慢（隨機化＋粗糙只走到指令的 22%）。第 3 輪 teacher 練滿所有凸起等級後，學到的是「遇到困難就慢下來」，student 又分不出困難來自凸起還是延遲。
- **部署選第 2 輪 `v3tightvx`**：實機一定有 20–35 ms 延遲，`flat_delay_slow_v2` 與中等隨機化兩項它最準（速度比 0.99、0.97），平地＋延遲沒有跌倒。代價是 ±8 mm 凸起上跌倒 3–4%（第 1 輪 0%），實機測試場地是平地，可以接受。第 1 輪留作備用（`hanging_test.py --model v3r1`，測試選單第 8 項）。
- 第 2 輪部署（`logs/chain_deploy_tightvx.sh`，06:15–）：匯出 `outputs/robot_v3/deploy/export_student_v3tightvx_20261215_042418_20261215_061534`（int8 與 fp32 動作差最大 0.024，0.34°）；標準答案 4 台走 4 秒 0.200–0.212 m；韌體單元測試 ALL PASSED（動作差最大 0.014），建置 `firmware_build/20261215_061558`。int8 模擬閉迴路：平地＋實測延遲 100%／0%、中等隨機化 94%／0%（fp32 100%、92%）。
- 影片（每輪都留）：三個 student 各錄 `flat_delay_slow_v2` 與 `dr_rough_eval_slow_v2`，`outputs/robot_v3/control/sim2real/videos_<場景>_<tag>_*`。
- 第 3 輪的方向（地形課程讓所有等級都練到）本身有效（粗糙 70 → 91%），但要配合讓 student 看得出速度（例如加入步態相位對照的速度估計）才不會在隨機化時變慢，記在 `docs/backlog.md`。

## 中斷後怎麼接著跑

- teacher 中斷：每 200 iterations 存一次 `model_*.pt`；用 `teacher_ppo.py --init <最新 model_*.pt> --max_iterations <剩下的次數>` 開新 run 接續（舊 run 不覆寫）。
- teacher 跑完但後面中斷：看 `logs/chain.log` 跑到哪一步，照 `chain_after_teacher.sh` 的指令從那一步開始手動執行（把 `until` 那行拿掉）。
