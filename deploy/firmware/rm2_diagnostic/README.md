# 芒果磚 X4 的 RM2 藍牙診斷

這份獨立韌體透過 GPIO36–39 初始化板上的 RM2，在 USB 序列埠回報 HCI 狀態、BLE 掃描結果及 Xbox 的 HID 輸入。程式沒有伺服 UART、扭矩控制或走路程式。掃描統計收到的廣播與掃描回應，另計名稱以 `Xbox` 開頭的回應。配對資料只保存在 RAM。

需要專案的 ARM 工具鏈、Pico SDK 2.1.1 及該版本指定的無線相依套件。這兩個套件放在 `tools/fw_toolchain/pico-sdk/lib/`，適用於診斷版和 g2t2 的 Xbox 直連版。

| SDK 路徑 | 上游及固定版本 |
|---|---|
| `lib/cyw43-driver` | [georgerobotics/cyw43-driver `c1075d4`](https://github.com/georgerobotics/cyw43-driver/tree/c1075d4bc440422cf2b2fd12c64a1f53f77660ee) |
| `lib/btstack` | [bluekitchen/btstack `501e6d2`](https://github.com/bluekitchen/btstack/tree/501e6d2b86e6c92bfb9c390bcf55709938e25ac1) |

在專案根目錄使用 PowerShell 建置以下獨立診斷版。

```powershell
$tools = (Resolve-Path .\tools\fw_toolchain).Path
$env:PICO_TOOLCHAIN_PATH = "$tools\bin"
$env:PATH = "$(Resolve-Path .\.venv_fw\Scripts);$tools\bin;$env:PATH"
$env:CMAKE_POLICY_VERSION_MINIMUM = '3.5'
$build = "outputs/robot_v3/deploy/rm2_diagnostic/$(Get-Date -Format yyyyMMdd_HHmmss)"
cmake -S deploy/firmware/rm2_diagnostic -B $build -G Ninja "-DPICO_SDK_PATH=$tools/pico-sdk" "-DCMAKE_POLICY_VERSION_MINIMUM=3.5"
cmake --build $build --parallel 8
& "$tools/picotool-build/Release/picotool.exe" uf2 convert "$build/mango_rm2_diagnostic.elf" "$build/mango_rm2_diagnostic.uf2" --family rp2350-arm-s --abs-block 0x101fff00
```

關閉伺服電池並保留 USB，用 `deploy/firmware/flash_firmware.ps1` 燒錄 `mango_rm2_diagnostic.uf2`。以序列終端連到控制板（115200 baud）。

| 指令 | 用途 |
|---|---|
| `?` | 查詢狀態。`driver=1 ready=1` 表示主控已收到 RM2 的 HCI 啟動回應。 |
| `s` | 掃描 10 秒。`SCAN DONE` 中的 `reports` 和 `xbox_reports` 都是回應筆數。 |
| `p` | 尋找進入配對模式的 Xbox 手把，建立連線並監聽 HID。看到 `XBOX HID READY` 後，動左搖桿並按任一鍵，觀察 `XBOX INPUT`。 |
| `x` | 中斷已建立的 Xbox 連線。 |

按 `p` 前先讓手把與 Windows 斷線，再長按手把的配對鍵，等 Xbox 燈快速閃爍。測試結束後燒回機器人原本使用的 UF2。
