# 雙足機器人（帶主動尾巴）：設計、模擬訓練、實機部署

自行設計一台約 0.7 kg、每腿 4 DOF＋2 DOF 主動尾巴的小型雙足機器人（10 顆 Feetech HD-1910 伺服），
在 NVIDIA Isaac Lab 中訓練行走，3D 列印成實體，在真實環境中走起來。

## 給接手的 agent：從這裡開始

目前的分支是 **`robot-v3`**（`master` 是舊的）。機器人是 robot v3，已經能在實機上直走。

| 使用者想做的事 | 讀這份 |
|---|---|
| **操控機器人**：燒錄、板鍵、Xbox 藍牙、停止、故障、取紀錄 | [`deploy/OPERATION.md`](deploy/OPERATION.md)，動手前先讀完第 0 節 |
| **選模型、找模型檔案** | [`deploy/models/README.md`](deploy/models/README.md) |
| 知道做到哪、下一步 | [`docs/progress.md`](docs/progress.md) |
| 查已知問題 | [`docs/backlog.md`](docs/backlog.md) |
| 改程式、訓練、改機構 | [`AGENTS.md`](AGENTS.md)（工作規則，必讀），再讀該資料夾的 README |

三個模型：**`straight-v1`**（舊代號 g2r）已凍結、實機可直走，用板上按鍵操控；**`steer-v2`**（舊代號 g2u21mix）會轉向、可用 Xbox 藍牙，**只在模擬中測過，還沒上實機**；**`steer-v1`**（舊代號 g2t8）是它的前一版，實機前進會抖，沒有通過。
只操控機器人不需要 Isaac、GPU 或編譯工具鏈，有 Windows、Python 和 pyserial 就可以。
`AGENTS.md` 中「commit 後直接 push 到 origin」是專案擁有者給自己電腦的授權；其他人的 agent 要推送前，先問過你的使用者與專案擁有者。

## 專案架構（2026-10-15 起，依「是什麼」分層）

| 資料夾 | 虛／實 | 內容 |
|---|---|---|
| [`docs/`](docs/README.md) | — | **跨領域文件**：進度與下一步（`progress.md`）、待辦（`backlog.md`）、決策（`decisions.md`）、成果總表（`results.md`）、架構（`architecture.md`） |
| [`hardware/`](hardware/README.md) | 共用（設計源頭） | 機構設計：參數檔 → 列印零件（STEP／STL）＋ URDF；每版 `robot_v<N>/`、組裝說明、BOM |
| [`core/`](core/README.md) | 共用 | 介面契約（觀測／動作）、左右鏡像、機器人定義（關節、站姿、致動器、伺服對照）；不依賴 Isaac |
| [`simulation/`](simulation/README.md) | 虛擬 | Isaac Lab 環境、地形、場景版本、指標、評估影片、URDF → USD |
| [`control/`](control/README.md) | 虛擬 | 產生行走策略：規則式老師 → 平地訓練 → sim-to-real 強健性訓練（含訓練範圍內的驗收） |
| [`evaluation/`](evaluation/README.md) | 虛擬 | 不訓練的評估：泛化／壓力測試、馬達負載分析 |
| [`deploy/`](deploy/README.md) | 實體 | 實機：馬達台架測試、校正、板上控制程式、實地測試（進行中） |
| [`archive/`](archive/README.md) | — | 封存的實驗一（參考模型，驗證管線可行） |
| [`tools/`](tools/README.md) | — | 開發工具（`isaacpy.cmd`、URDF 檢查） |
| `references/` | — | 參考資料（唯讀）；組員的芒果磚交接包 zip 不再解壓進來，工具鏈解到 `tools/fw_toolchain/`（不進 git，`docs/decisions.md` #32） |
| `outputs/` | — | 所有產出（預設不進 git，只有小的模型、匯出、韌體與實機紀錄進 git，見 [`docs/architecture.md`](docs/architecture.md)「outputs 白名單」），結構對應上表：`outputs/robot_v<N>/{hardware, simulation, control, evaluation, deploy}/`；數字總表在 [`docs/results.md`](docs/results.md) |

## 目前狀態（2026-12-30）

- **robot v3**（目前使用）：v2 換上往外移的腳掌與較重的尾端，實機約 690 g，電池直接供電給伺服。
- **`straight-v1`**：實機直走 3 m，已凍結。不會轉向，走久會慢慢偏。
- **`steer-v2`**：針對 `steer-v1` 的抖動重新訓練，模擬中通過部署門檻，等待第一次實機測試。
- **`steer-v1`**：模擬中通過大部分項目，實機不跌倒但會抖。
- **robot v1、v2**：較早的版本，資料保留（tag `robot-v1`、`robot-v2`）。

完整的計畫、各階段狀態與重點結果見 [`docs/progress.md`](docs/progress.md)，各階段的數字見 [`docs/results.md`](docs/results.md)。

```
 hardware ──→ simulation ──→ control ──────────────→ evaluation ──→ deploy
 機構設計      模擬平台       老師 → 平地 → sim2real     壓力測試、負載    實機
    ↑                            ↑                                     │
    └──────────── 實機發現的問題回饋（新版模型、重新訓練） ─────────────────┘
```

## 執行環境

Windows、NVIDIA RTX 顯示卡（只有模擬與訓練需要）；Isaac Sim 6.0.1、Isaac Lab 3.0.0。模擬與訓練一律用 `tools\isaacpy.cmd <script>`（專案根目錄執行）；
CAD（build123d）用 `.venv_cad\Scripts\python.exe`；韌體建置（CMake、Ninja）與 PC 指令工具（pyserial）用 `.venv_fw\`，見 `deploy/firmware/README.md`。細節見 `AGENTS.md` 與 `/isaac-run` skill。
