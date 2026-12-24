# deploy/viewer：實機 session 重播與即時檢視（含 IMU、重心）

把實機測試的紀錄套到 robot v2 的 3D 模型上播放：機身姿態來自 IMU，10 個關節來自伺服回讀，另外疊一個半透明的「目標姿勢」。
2026-12-13 建立，參考組員交接包的 `live_mirror`（瀏覽器＋three.js 的即時鏡像）做法，但改成 v2 可用（`docs/decisions.md` #35）。laptop 只需要 `.venv_fw`（或任何 Python 3）和瀏覽器，不需要 Isaac、不需要網路。

## 畫面

- **視角**：斜前、正前、正後、左側、右側、上方，或**四分割**（自由視角＋正前／左側／上方三個正交視圖）；自由視角可拖曳旋轉、滾輪縮放。
- **目標姿勢**：半透明藍色，和實際姿勢的差就是追隨誤差。
- **重心與支撐面**：橘色球是整機重心，虛線垂直投影到地面；綠色框是支撐面（著地腳掌角點的凸包），重心離邊緣 < 10 mm 變橘、在外面變紅。重心可選擇用實測的電池（115.8 g）、板子（50 g）質量取代模型的佔位值（60 g、13 g）。
- **重心圖（俯視）**：兩腳掌、支撐面、重心投影，以及最近 1.5 秒的腳掌與重心軌跡（相對機身）。
- **兩腳掌距離**：兩個腳掌碰撞盒（90 × 55 × 5 mm，和 URDF 相同）的 3D 最短距離；≤ 0.5 mm 視為接觸。另外標「俯視重疊」：從上面看兩隻腳掌重疊，也就是一隻腳在另一隻腳上方，落腳時會踩到。兩者發生時腳掌變紅。
- **時間圖**：機身姿態、兩腳掌距離、重心距支撐面邊緣、腳掌前後位置、腳掌抬高、腳掌與重心的左右位置、最大追隨誤差、陀螺儀、最低伺服電壓。點圖可以跳到那個時間。
- **手機影片對照**：載入同一次測試用手機拍的影片，跟著時間軸一起播；先把影片停在看得出來的瞬間（例如起步），把時間軸移到同一個瞬間，按「對齊目前畫面」。

## 實機跑完，怎麼丟到 viewer 看

`robot_cli.py` 和 `hanging_test` 都會把板子送出的每一行寫進 `outputs/robot_v2/deploy/sessions/<時間>/console.log`，檢視器直接讀這個資料夾，**不需要另外匯出或轉檔**。

```powershell
# 1. 照常測試（會自動建立 session 資料夾；hanging_test 的 run 會自動送 TELEM 1）
powershell -ExecutionPolicy Bypass -File deploy\field_tests\hanging_test.ps1 all --mode walk --model v2slow
# 2. 另開一個終端機開檢視器（自動打開 http://127.0.0.1:8792），下拉選單選最新的 session
.venv_fw\Scripts\python.exe deploy\viewer\serve.py
# 3. 要邊測邊看：在網頁勾「跟隨最新資料」，畫面每 0.25 秒更新
# 4. 測完 commit、push session 資料夾（在 .gitignore 白名單內），desktop git pull 後用同一個檢視器看
```

- 用 `robot_cli.py` 手動測時，**要先送 `TELEM 1`** 才會有 `T` 行（機身姿態、關節、目標）。開迴路 `PLAY` 只有 `PLT` 行、沒有 IMU，機身畫成水平。
- 其他電腦或別人：`serve.py --export <檔名.html>` 產生一個 4 MB 的離線網頁，打開後把 `console.log` 拖進畫面即可。

## 怎麼知道鏡像是準的

畫面上的每個數字都由三件事決定，分開驗證：

| 環節 | 檢查方式 | 結果 |
|---|---|---|
| ① 檢視器的運動學、質量、姿態公式 | `record_sim_session.py` 在 Isaac Lab 跑模型，同時寫出實機格式的 `T` 行和模擬器的真值（`GT` 行）；檢視器只用 `T` 行計算，再和真值比，結果在「驗證」面板 | 2026-12-13，v2slow 走 9 秒（451 幀）：roll、pitch 最大誤差 0.03°、0.10°；腳踝位置最大 0.015 mm；整機重心最大 0.009 mm；著地時機身高度最大 0.04 mm。**檢視器的計算和模擬器一致** |
| ② 實機送來的數字本身 | 關節：手動把關節擺到已知角度（例如校正治具、量角器）看表格；IMU：把機身放在已知斜度上，比 roll、pitch；同一次測試用手機拍片，用「手機影片對照」逐段比 | 實機才能做，見 `deploy/test_log.md` |
| ③ 模型和實體的差 | 模型沒有的東西畫面上看不到：伺服背隙、hip roll 零點偏差（`docs/backlog.md` #18，3.3° 約 10 mm 橫移）、零件變形、腳底泡棉。手機影片和畫面的差就是這一項 | 同上 |

所以：**畫面 = 實機量到的關節角＋IMU 姿態，經過已驗證的模型計算**。它能準確反映「伺服回報的角度」，但伺服回報本身的誤差（背隙、零點）不在裡面；腳距、重心都是推算，不是量測。另外**實機沒有量機身位置**：畫面把最低的腳底放在地面，懸空測試時支撐面與重心餘裕沒有意義。

## 模擬 session（`sim_sessions/`，進 git）

| 程式 | 用途 |
|---|---|
| `record_sim_session.py` | 在 Isaac Lab 跑 student（站 1 秒 → WALK），寫 `T`＋`GT`（真值）行，用來驗證檢視器、和實機並排比較。要 Isaac（desktop） |
| `golden_to_session.py` | 把匯出時錄的 `golden_rollout.bin` 轉成同格式（沒有真值），不需要 Isaac |

```powershell
$env:CUSTOM_BIPED_VERSION = "2"
tools\isaacpy.cmd deploy\viewer\record_sim_session.py --student outputs/robot_v2/control/sim2real/student_v2slow_20261123_181749/student.pt --vx 0.05 --freq 1.0 --clearance 0.035
.venv_fw\Scripts\python.exe deploy\viewer\golden_to_session.py outputs\robot_v2\deploy\export_<...> --env 0
```

輸出在 `outputs/robot_v2/deploy/sim_sessions/<名稱>/`，下拉選單標「[模擬]」。電壓、溫度、負載不模擬。

## 檔案

| 檔案 | 內容 |
|---|---|
| `serve.py` | 本機 HTTP 伺服器（只綁 127.0.0.1，埠被佔用時直接報錯）：每次開頁面時組合網頁、列出 session、依位移量回傳 `console.log` 的新內容；`--export` 產生離線網頁 |
| `viewer.html` | 網頁樣板：解析 `T`／`PLT`／`GT`／指令行、IMU → 機身姿態、多視角、重心與支撐面、腳距、時間圖、影片對照、真值驗證 |
| `record_sim_session.py` | Isaac Lab：student 走路 → `T`＋`GT` |
| `golden_to_session.py` | `golden_rollout.bin` → `console.log` |

模型、零件與 three.js 取自 `hardware/robot_v2/viewer.html`（`--version` 選其他版本）。

## 紀錄

- 2026-12-13：建立。用 golden rollout 轉檔與一份合成的實機紀錄（PLT＋T＋指令行，測完已刪除）驗證解析、播放、跟隨模式、離線匯出。
- 2026-12-13：加入多視角、重心與支撐面、俯視重心圖、腳掌位移圖、影片對照、模擬真值驗證（結果見上表）。腳距改成碰撞盒的 3D 距離（原本是平面外框估算，腳掌側傾時不準）。
  **發現：v2slow 在模擬中就會腳碰腳**（`sim_sessions/student_v2slow_20261123_181749_flat_v1_vx0.05_f1.0_20261213_234559`，走路 400 幀）：兩腳掌接觸 73 幀（18%），俯視重疊 183 幀（46%），腳距中位數 3.7 mm，腳掌最高只抬 5.9 mm；靜止站立時腳距 2.2 mm。v2 沒有踝 roll，hip roll 會讓整片腳掌側傾，擺動腳的內緣常從支撐腳上方掠過。見 `docs/backlog.md` #28。**尚未用實機紀錄測試。**
- 2026-12-15：`--version 3`（robot v3 session 在 `outputs/robot_v3/deploy/sessions/`）。`hardware/robot_v3/viewer.html` 不進 git、laptop 沒有 CAD 環境產生它，找不到時改畫最近的舊版模型（v2）並印出警告：關節與 IMU 姿態相同，腳掌位置（v3 往外 8 mm）與重心數字有差。
