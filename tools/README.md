# tools：開發工具（兩次實驗共用）

| 檔案 | 用途 |
|---|---|
| `isaacpy.cmd` | 用 Isaac Lab 的 Python 環境執行腳本（包裝 `isaaclab.bat -p`）。安裝位置依序找 `ISAACLAB_PATH` 環境變數、`C:\isaaclab`（laptop）、`D:\isaaclab`（desktop，2026-12-13 起）。模擬、訓練、匯出的 Python 都透過它執行。 |
| `archive_videos.py` | 依 `docs/videos/manifest.csv` 把 `outputs/` 中的重要影片壓縮（H.264 CRF 28，約原檔 1/8）複製到 `docs/videos/`（git LFS）；已存在的檔案不覆蓋。`tools\isaacpy.cmd tools\archive_videos.py [--dry_run]` |
| `urdf_inspect.py` | 檢查 URDF：關節軸與範圍、各 link 質量、總重、鏈長；對 mesh 碰撞體、預設的 effort/velocity、不合理的慣量發出警告（有警告時 exit code 為 1）。只使用標準函式庫。 |

```powershell
tools\isaacpy.cmd tools\urdf_inspect.py <file.urdf>
tools\isaacpy.cmd -c "import torch; print(torch.cuda.is_available())"
```

每次執行都會印出 `setup_conda_env.bat is missing` 的警告，這是無害的。

## 不進 git 的本機工具（每台電腦各自準備）

| 位置 | 內容 | 怎麼準備 |
|---|---|---|
| `tools/fw_toolchain/` | 韌體工具鏈：ARM GCC 14.2、Pico SDK 2.1、picotool（約 1.2 GB） | `powershell -ExecutionPolicy Bypass -File deploy\firmware\setup_toolchain.ps1 -Zip <MANGO_X4_HANDOFF_20261117-162644.zip>`；只有要**編譯**韌體的電腦需要 |
| `tools/bin/uv.exe`、`.uv/` | uv 與它下載的 Python（CAD 環境 `.venv_cad` 用） | 見根目錄 `AGENTS.md`「工作準則」 |
