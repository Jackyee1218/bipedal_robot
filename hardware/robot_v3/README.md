# 機器人模型 v3（2026-12-14，候選版）

v2 加上**腳掌往外移 8 mm**（防止兩腳互踩）、**尾端加重到 60 g**（補回單腳平衡）和**實秤的電池、板子質量**。修改與原因見 [`CHANGELOG.md`](CHANGELOG.md)。

**狀態：候選版，尚未凍結。** hardware 端檢查（零件、URDF、靜態、干涉、`urdf_inspect` 0 warning）已通過；
凍結前要確認：使用者檢查腳掌 STEP、電池與板子在機殼上的實際位置、腳底泡棉厚度、尾端實際重量（`docs/backlog.md` #29、#30）。

- 腳掌方案比較：[`foot_variants.html`](foot_variants.html)（正前方與俯視，四種方案的內緣距離、步寬、面積）。
- 外移量、尾端加重、重心的計算：[`design_calc.md`](design_calc.md)（使用者 2026-12-14 選定外移 8 mm ＋ 尾端 +20 g）。
- 互動 3D 圖：[`viewer.html`](viewer.html)（完全離線，檔案較大，用瀏覽器直接開）。

## 列印

**從 v2 改裝只需要重印腳掌、換尾端配重**：

| 檔案 | 數量 | 說明 |
|---|---|---|
| `parts/stl/foot.stl`（`parts/step/foot.step`） | 2 | 左右同一個檔案；**右腳把零件水平轉 180°** 再裝（腳掌前後對稱，轉 180° 等於鏡像）。腳底朝下平放列印 |
| `parts/stl/foot_pads.stl` | 2 組（共 8 片） | TPU，和 v2 相同；若改用止滑泡棉就不需要 |
| 尾端配重（不用印） | 1 | 尾端總重 40 → **60 g**：列印座 11.5 g 不變，鋼配重 28.5 → **48.5 g**。配重孔 Ø20 × 20 mm 塞滿實心鋼約 49 g，餘量很小：用實心鋼棒（Ø20 × 20 mm 約 49 g）或鉛／鎢泥，鋼珠塞不到這個重量。裝之前先秤現有尾端，總重做到 60 g |

腳踝擺臂的螺孔、擺臂位置與 v2 完全相同，舊的 M2 螺絲與馬達擺臂直接沿用。其他零件見 `reports/parts_bom.md`。

## 規格摘要（和 v2 不同的項目加粗）

| 項目 | 數值 |
|---|---|
| 總重 | **0.783 kg** |
| 站姿 | **hip_pitch −4.0°**、knee 34°、**ankle_pitch −30.0°**；base 離地 176.5 mm、重心高 151 mm |
| 腳掌 | 90 × 55 mm，**中心往外 8 mm**（兩腳內緣 21 mm、步寬 76 mm） |
| 尾巴 | 尾長 250 mm、**尾端 60 g** |
| 其他 | 同 v2 |

## 產生方式

```powershell
$env:PYTHONIOENCODING="utf-8"
.venv_cad\Scripts\python.exe hardware\generator\build_parts.py --version 3
.venv_cad\Scripts\python.exe hardware\generator\build_urdf.py --version 3
.venv_cad\Scripts\python.exe hardware\generator\check_static.py --version 3
.venv_cad\Scripts\python.exe hardware\generator\foot_variants.py --version 3
.venv_cad\Scripts\python.exe hardware\generator\tail_mass_study.py --version 3   # 以目前參數為基準
.venv_cad\Scripts\python.exe hardware\generator\build_viewer.py --version 3
```

模擬端：`$env:CUSTOM_BIPED_VERSION="3"` 後跑 `simulation\robot_assets\convert_usd.py --version 3`、`check_sim.py --version 3`（見 `hardware/generator/README.md`）。
