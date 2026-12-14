# 自包含一鍵安裝與執行時期打包教學（`pykinectskel2`）

[English](self_contained_setup.en.md) | [繁體中文](self_contained_setup.zh-TW.md) | [简体中文](self_contained_setup.zh-CN.md)

本文件說明如何在全新的 **Linux x86_64** 或 **Windows x64** 主機上，透過單一指令完成整個 `pykinectskel2` 倉庫的編譯、環境建置與驗證，並使用單一跨平台且受 `.gitignore` 忽略的微軟專屬執行時期封存檔（`kinectv2_ms_runtime_v2.0_1409.zip`）。

---

## 1. 架構設計總覽

`pykinectskel2` 將開源程式碼與微軟專有骨架推論檔案徹底分離：

- **開源倉庫（Apache-2.0）**：C/C++17 零拷貝核心（`libkinectv2_sdk.so` / `kinectv2_sdk.dll`）、潔淨室 PE64 推論宿主（`vvtechs_worker.exe` + `k4wcll.dll`）、含白燈修復修補檔的 `libfreenect2`、Python 零拷貝套件（`pykinectskel2` / `kinectv2_sdk`）以及跨平台安裝腳本。
- **本機受 `.gitignore` 忽略的微軟執行時期壓縮檔（`dist/kinectv2_ms_runtime_v2.0_1409.zip`，壓縮後約 `28.3 MiB`）**：封裝 Microsoft Kinect for Windows SDK v2.0_1409 的 5 個必要檔案（`vvtechs.dll`、`exemplardb.xmplr`、`FernsModel.bin`、`HeadPosition.mshdf`、`LSVMGripReleaseRight.gbd`）、選用的 64 位元 VC++ 2012 CRT 動態庫（`msvcr110.dll`、`msvcp110.dll`）與完整性清單 `manifest.json`。
- `.gitignore` 已排除 `dist/` 與 `kinectv2_ms_runtime*.zip`，確保任何微軟專屬檔案都不會被提交至 Git 版本庫。
- **同一份壓縮檔可在 Linux 與 Windows 共用**，並由 `./install.sh`、`scripts/build_windows_sdk.ps1`、`KinectV2Sensor` 與 `KinectV2BodyTracker` 自動驗證與按需解壓。

---

## 2. 產生 `kinectv2_ms_runtime_v2.0_1409.zip`（僅需執行一次）

`scripts/pack_ms_runtime_zip.py` 僅依賴 Python 3.9+ 標準函式庫（無須預先安裝 `numpy` 或建立虛擬環境），支援三種來源模式：

### 方式 A：在已安裝 Kinect SDK v2.0_1409 的 Windows 主機直接打包

```powershell
python scripts\pack_ms_runtime_zip.py
```

腳本會自動偵測 `C:\Windows\System32\Kinect` 與 `C:\Windows\System32` 下的 64 位元 CRT 動態庫，驗證所有 SHA-256 雜湊值與 PE64 標頭後輸出 `dist\kinectv2_ms_runtime_v2.0_1409.zip`。

### 方式 B：直接從官方安裝檔 `KinectSDK-v2.0_1409-Setup.exe` 提取（Linux 與 Windows 皆適用，無須執行 Windows 安裝精靈）

可從 [Microsoft 官方下載頁面](https://www.microsoft.com/en-us/download/details.aspx?id=44561) 取得 `KinectSDK-v2.0_1409-Setup.exe`（大小 `289,212,808` bytes，MD5 `09a95ea4bdb9a619828e6d13ac486962`）：

```bash
# Linux 上解析微軟 Burn/MSI/CAB 封裝所需工具：
sudo apt-get install -y p7zip-full cabextract

# 從本機官方安裝檔直接提取並打包：
python3 scripts/pack_ms_runtime_zip.py --from-installer /path/to/KinectSDK-v2.0_1409-Setup.exe

# 或自動從微軟官方載點下載並一次完成提取打包：
python3 scripts/pack_ms_runtime_zip.py --download-installer
```

提取器會依據基準 SHA-256 雜湊值自動比對 MSI/CAB 內部檔案（即使內部檔名經過混淆仍可精準還原），並自動略過任何 32 位元 x86 二進位檔。

### 方式 C：從既有已整理好的 Bundle 資料夾打包

```bash
python3 scripts/pack_ms_runtime_zip.py --from-dir ./dist/kinectv2_linux_bundle
```

### 在不解壓的情況下驗證壓縮檔完整性

```bash
python3 scripts/pack_ms_runtime_zip.py --verify ./dist/kinectv2_ms_runtime_v2.0_1409.zip
# 或在安裝 Python 套件後執行：
.venv/bin/kinectv2-assets verify
```

---

## 3. 壓縮檔內容與完整性安全閘門

| 檔案名稱 | 必要 | 類型 | 基準大小（bytes） | 基準 SHA-256（前綴） |
| :--- | :---: | :---: | ---: | :--- |
| `vvtechs.dll` | 是 | x86_64 PE64 DLL | 1,935,744 / 1,937,392 | `3825b0a5264fc576...` / `76206b59c1c6d77c...` |
| `exemplardb.xmplr` | 是 | 模型資料 | 36,700,552 | `7f16906d72c98bf6...` |
| `FernsModel.bin` | 是 | 模型資料 | 932,064 | `28fa27b2ced75a01...` |
| `HeadPosition.mshdf` | 是 | 模型資料 | 262,352 | `fd86285cb779c76e...` |
| `LSVMGripReleaseRight.gbd` | 是 | 模型資料 | 7,492 | `a0c1481d2c742b7f...` |
| `msvcr110.dll` | 選用 | x86_64 PE64 DLL | 849,360 | `ae996edb9b050677...` |
| `msvcp110.dll` | 選用 | x86_64 PE64 DLL | 661,456 | `27f394ae01d12f85...` |
| `manifest.json` | 是 | Schema v1 JSON | — | 記錄所有成員的精確大小與 SHA-256 |

每次驗證與解壓均強制執行四項安全檢查：

1. 同時比對 `manifest.json` 與官方 SDK v2.0_1409 基準 SHA-256 及位元組大小。
2. 對所有 DLL 強制執行 64 位元 COFF PE64 檢查（`Machine == 0x8664`），任何來自 `SysWOW64` 的 32 位元 DLL 都會立即被拒收（即使傳入 `--allow-unverified` 亦同）。
3. 封存安全檢查：拒絕 Zip Slip 路徑穿越（`../`）、巢狀子目錄、符號連結（symlink）、未授權額外檔案與重複成員名稱。
4. 採用原子寫入後替換（temp file + `os.replace`）解壓，並完整保留目錄內既有的 `vvtechs_worker.exe` 與 `k4wcll.dll`。

---

## 4. Linux x86_64 一鍵安裝（`./install.sh`）

在全新 `git clone` 的倉庫中可直接執行 `./install.sh`：若本地已有 `dist/kinectv2_ms_runtime_v2.0_1409.zip` 會直接離線解壓；若尚未放置 `.zip`，`./install.sh` 會自動從微軟官方載點下載 `KinectSDK-v2.0_1409-Setup.exe`、校驗 MD5、產生 `dist/kinectv2_ms_runtime_v2.0_1409.zip` 並完成部署（若為無網路環境可加上 `--offline`）：

```bash
# 單指令全自動安裝（優先使用本地 zip；若無則自動向微軟官方下載提取）：
./install.sh

# 或在離線環境指定外部 zip 路徑：
./install.sh --assets-zip /path/to/kinectv2_ms_runtime_v2.0_1409.zip --offline
```

`./install.sh` 會以可重複執行（idempotent）的方式依序完成 8 個步驟：

1. 檢查並安裝缺少的系統套件（已備齊時自動跳過，亦可用 `--no-apt` 跳過），並設定 `/etc/udev/rules.d/90-kinect2.rules`（可用 `--no-udev` 跳過）。
2. 自動套用修補檔並編譯 `libfreenect2` 至 `~/.local/share/kinectv2-runtime/freenect2`（若已存在則直接複用）。
3. 自動以 `x86_64-w64-mingw32-gcc`、`zig cc` 或 `uv + ziglang` 編譯 `vvtechs_worker.exe` 與 `k4wcll.dll`（或複用已部署的 PE64 二進位檔）。
4. 驗證並解壓 `kinectv2_ms_runtime_v2.0_1409.zip` 至 `./dist/kinectv2_linux_bundle` 與 `~/.local/share/kinectv2-runtime/dist/kinectv2_linux_bundle`。
5. 初始化專用 `~/.wine-kinectv2` 前綴、停用 `wineusb`/`winebus` 服務，並安裝 DXVK x64（`d3d11.dll`、`dxgi.dll`）。
6. 透過 CMake 編譯 `lib/libkinectv2_sdk.so`、`bin/kinectv2_visualizer`、`bin/cpp_sdk_demo` 與 C++ 單元測試。
7. 建立 `.venv` 並以可編輯模式安裝 `pykinectskel2`（註冊 `kinectv2-demo` 與 `kinectv2-assets` 指令）。
8. 自動執行 `ctest`、`tests/test_python_api.py`、`tests/test_runtime_assets.py` 與 `tests/verify_linux_parity.py`。

常用選項：

- `--dry-run`：僅顯示偵測狀態與預計執行指令，不修改任何檔案。
- `--no-visualizer`：不編譯 SDL2/OpenCV 桌面視覺化工具（適用於無桌面伺服器）。
- `--runtime-root DIR` / `--wineprefix DIR` / `--venv DIR`：自訂安裝路徑。
- `--skip-verify`：略過安裝後測試。

---

## 5. Windows x64 一鍵安裝（`scripts/build_windows_sdk.ps1`）

無須安裝 Visual Studio、MSVC 或系統 CMake（透過 `uv` + `ziglang` 直接編譯 `libusb`、`libjpeg-turbo`、含修補檔的 `libfreenect2`、`vvtechs_worker.exe`、`k4wcll.dll` 與 `kinectv2_sdk.dll`）。

1. 安裝 **UsbDk（x64）**（推薦），或透過 Zadig 將 `Xbox NUI Sensor (Composite Parent)`（`VID 045E`、`PID 02C4` / `02D8`）綁定為 **libusbK** 驅動。
2. 於專案根目錄執行單一指令：

```powershell
# 自動偵測 dist\kinectv2_ms_runtime_v2.0_1409.zip 或 C:\Windows\System32\Kinect：
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1

# 或明確指定壓縮檔／下載官方安裝檔：
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1 -AssetsZip .\dist\kinectv2_ms_runtime_v2.0_1409.zip
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1 -DownloadInstaller
```

腳本會同步部署 `%LOCALAPPDATA%\kinectv2-runtime` 與倉庫 `bin/`、`dist/`，建立 `.venv` 安裝 `pykinectskel2`，並自動執行 `tests\test_python_api.py` 與 `tests\test_runtime_assets.py`。

---

## 6. 執行時期自動解壓與環境變數

建立 `KinectV2Sensor`（啟用骨架串流）或 `KinectV2BodyTracker` 時，若目標 Bundle 資料夾尚未包含微軟執行時期檔案，套件會依以下優先順序自動搜尋並驗證解壓 `kinectv2_ms_runtime_v2.0_1409.zip`：

1. 建構函式明確傳入的 `assets_zip=...`
2. 環境變數 `KINECTV2_ASSETS_ZIP`
3. `<repo_root>/dist/kinectv2_ms_runtime_v2.0_1409.zip`
4. `<repo_root>/kinectv2_ms_runtime_v2.0_1409.zip`
5. 目前工作目錄下的 `dist/kinectv2_ms_runtime_v2.0_1409.zip` 與 `kinectv2_ms_runtime_v2.0_1409.zip`
6. `<runtime_root>/kinectv2_ms_runtime_v2.0_1409.zip` 與 `<runtime_root>/dist/kinectv2_ms_runtime_v2.0_1409.zip`

相關環境變數：

- `KINECTV2_ASSETS_ZIP`：指定 `kinectv2_ms_runtime_v2.0_1409.zip` 的絕對路徑。
- `KINECTV2_RUNTIME_ROOT`：覆寫預設執行時期根目錄（Linux 預設為 `~/.local/share/kinectv2-runtime`，Windows 預設為 `%LOCALAPPDATA%\kinectv2-runtime`）。

Python API 與 CLI 範例：

```python
from pykinectskel2 import ensure_ms_runtime_assets, KinectV2Sensor, KV2_STREAM_ALL

# 可選：預先檢查並自動解壓
status = ensure_ms_runtime_assets()

# 或直接啟動 KinectV2Sensor，由建構函式自動解壓
with KinectV2Sensor(stream_flags=KV2_STREAM_ALL, assets_zip="/path/to/kinectv2_ms_runtime_v2.0_1409.zip") as sensor:
    ...
```

```bash
.venv/bin/kinectv2-assets status
.venv/bin/kinectv2-assets verify
.venv/bin/kinectv2-assets unpack --dest ./dist/kinectv2_linux_bundle
```

---

## 7. 驗證與常見問題排解

在接上實體感測器前，可執行完整離線測試：

```bash
ctest --test-dir build --output-on-failure
.venv/bin/python tests/test_python_api.py
.venv/bin/python tests/test_runtime_assets.py
.venv/bin/python tests/verify_linux_parity.py --bundle ./dist/kinectv2_linux_bundle --wineprefix "$HOME/.wine-kinectv2"
```

常見問題：

- **32 位元 PE32 DLL 被拒絕（`0x014C`）**：請確認 `vvtechs.dll`、`msvcr110.dll`、`msvcp110.dll` 取自 64 位元的 `System32`（而非 `SysWOW64`）。
- **Linux 缺少解壓工具**：使用 `--from-installer` 或 `--download-installer` 前請先安裝 `sudo apt-get install -y p7zip-full cabextract`。
- **Wine 下 Vulkan / DXVK 初始化失敗**：檢查 `vulkaninfo --summary`，並確認 `$WINEPREFIX/drive_c/windows/system32/{d3d11.dll,dxgi.dll}` 為 DXVK x64 版本。
- **Linux USB 權限不足**：安裝 `/etc/udev/rules.d/90-kinect2.rules` 後請重新插拔 Kinect v2 USB 纜線，使權限與停用自動休眠規則生效。
