# 自包含一键安装与运行时打包教程（`pykinectskel2`）

[English](self_contained_setup.en.md) | [繁體中文](self_contained_setup.zh-TW.md) | [简体中文](self_contained_setup.zh-CN.md)

本文档说明如何在全新的 **Linux x86_64** 或 **Windows x64** 机器上，通过单条命令完成整个 `pykinectskel2` 仓库的编译、环境部署与验证，并使用一份跨平台且被 `.gitignore` 忽略的微软专有运行时归档（`kinectv2_ms_runtime_v2.0_1409.zip`）。

---

## 1. 架构设计总览

`pykinectskel2` 将开源代码与微软专有骨架推理文件严格分离：

- **开源仓库（Apache-2.0）**：C/C++17 零拷贝核心（`libkinectv2_sdk.so` / `kinectv2_sdk.dll`）、洁净室 PE64 推理宿主（`vvtechs_worker.exe` + `k4wcll.dll`）、含白灯修复补丁的 `libfreenect2`、Python 零拷贝包（`pykinectskel2` / `kinectv2_sdk`）以及跨平台安装脚本。
- **本地受 `.gitignore` 忽略的微软运行时压缩包（`dist/kinectv2_ms_runtime_v2.0_1409.zip`，压缩后约 `28.3 MiB`）**：封装 Microsoft Kinect for Windows SDK v2.0_1409 的 5 个必需文件（`vvtechs.dll`、`exemplardb.xmplr`、`FernsModel.bin`、`HeadPosition.mshdf`、`LSVMGripReleaseRight.gbd`）、可选的 64 位 VC++ 2012 CRT 动态库（`msvcr110.dll`、`msvcp110.dll`）与完整性清单 `manifest.json`。
- `.gitignore` 已排除 `dist/` 与 `kinectv2_ms_runtime*.zip`，确保任何微软专有文件都不会被提交到 Git 仓库。
- **同一份压缩包可在 Linux 与 Windows 共用**，并由 `./install.sh`、`scripts/build_windows_sdk.ps1`、`KinectV2Sensor` 与 `KinectV2BodyTracker` 自动校验并按需解压。

---

## 2. 生成 `kinectv2_ms_runtime_v2.0_1409.zip`（仅需一次）

`scripts/pack_ms_runtime_zip.py` 仅依赖 Python 3.9+ 标准库（无需提前安装 `numpy` 或创建虚拟环境），支持三种来源方式：

### 方式 A：在已安装 Kinect SDK v2.0_1409 的 Windows 机器上直接打包

```powershell
python scripts\pack_ms_runtime_zip.py
```

脚本会自动检测 `C:\Windows\System32\Kinect` 与 `C:\Windows\System32` 下的 64 位 CRT 动态库，校验全部 SHA-256 哈希与 PE64 文件头后生成 `dist\kinectv2_ms_runtime_v2.0_1409.zip`。

### 方式 B：直接从官方安装包 `KinectSDK-v2.0_1409-Setup.exe` 提取（Linux 与 Windows 均适用，无需运行 Windows 安装向导）

可从 [Microsoft 官方下载页面](https://www.microsoft.com/en-us/download/details.aspx?id=44561) 获取 `KinectSDK-v2.0_1409-Setup.exe`（大小 `289,212,808` 字节，MD5 `09a95ea4bdb9a619828e6d13ac486962`）：

```bash
# Linux 上解包微软 Burn/MSI/CAB 容器所需工具：
sudo apt-get install -y p7zip-full cabextract

# 从本地官方安装包直接提取并打包：
python3 scripts/pack_ms_runtime_zip.py --from-installer /path/to/KinectSDK-v2.0_1409-Setup.exe

# 或自动从微软官方下载并一步完成提取打包：
python3 scripts/pack_ms_runtime_zip.py --download-installer
```

提取器按基准 SHA-256 哈希自动匹配 MSI/CAB 内部文件（即使内部文件名被混淆仍可精确还原），并自动跳过任何 32 位 x86 二进制文件。

### 方式 C：从已有整理好的 Bundle 目录打包

```bash
python3 scripts/pack_ms_runtime_zip.py --from-dir ./dist/kinectv2_linux_bundle
```

### 在不解压的前提下校验压缩包完整性

```bash
python3 scripts/pack_ms_runtime_zip.py --verify ./dist/kinectv2_ms_runtime_v2.0_1409.zip
# 或在安装 Python 包后执行：
.venv/bin/kinectv2-assets verify
```

---

## 3. 归档内容与完整性安全校验

| 文件名 | 必需 | 类型 | 基准大小（字节） | 基准 SHA-256（前缀） |
| :--- | :---: | :---: | ---: | :--- |
| `vvtechs.dll` | 是 | x86_64 PE64 DLL | 1,935,744 / 1,937,392 | `3825b0a5264fc576...` / `76206b59c1c6d77c...` |
| `exemplardb.xmplr` | 是 | 模型数据 | 36,700,552 | `7f16906d72c98bf6...` |
| `FernsModel.bin` | 是 | 模型数据 | 932,064 | `28fa27b2ced75a01...` |
| `HeadPosition.mshdf` | 是 | 模型数据 | 262,352 | `fd86285cb779c76e...` |
| `LSVMGripReleaseRight.gbd` | 是 | 模型数据 | 7,492 | `a0c1481d2c742b7f...` |
| `msvcr110.dll` | 可选 | x86_64 PE64 DLL | 849,360 | `ae996edb9b050677...` |
| `msvcp110.dll` | 可选 | x86_64 PE64 DLL | 661,456 | `27f394ae01d12f85...` |
| `manifest.json` | 是 | Schema v1 JSON | — | 记录全部成员的精确大小与 SHA-256 |

每次校验与解压均强制执行四项安全检查：

1. 同时比对 `manifest.json` 与官方 SDK v2.0_1409 基准 SHA-256 及字节大小。
2. 对所有 DLL 强制执行 64 位 COFF PE64 检查（`Machine == 0x8664`），任何来自 `SysWOW64` 的 32 位 DLL 均会被直接拒绝（即使传入 `--allow-unverified` 也不例外）。
3. 归档安全检查：拒绝 Zip Slip 路径穿越（`../`）、嵌套子目录、符号链接（symlink）、未授权额外文件以及重复成员名。
4. 采用原子写入后替换（临时文件 + `os.replace`）解压，完整保留目标目录中已有的 `vvtechs_worker.exe` 与 `k4wcll.dll`。

---

## 4. Linux x86_64 一键安装（`./install.sh`）

在全新 `git clone` 的仓库中可直接运行 `./install.sh`：若本地已有 `dist/kinectv2_ms_runtime_v2.0_1409.zip` 会直接离线解压；若尚未放置 `.zip`，`./install.sh` 会自动从微软官方地址下载 `KinectSDK-v2.0_1409-Setup.exe`、校验 MD5、生成 `dist/kinectv2_ms_runtime_v2.0_1409.zip` 并完成部署（无网络环境可传 `--offline`）：

```bash
# 单条命令全自动安装（优先使用本地 zip；若无则自动向微软官方下载提取）：
./install.sh

# 或在离线环境指定外部 zip 路径：
./install.sh --assets-zip /path/to/kinectv2_ms_runtime_v2.0_1409.zip --offline
```

`./install.sh` 以幂等（可重复执行）的方式自动完成 8 个步骤：

1. 检测并安装缺失的系统依赖（已齐备时自动跳过，也可用 `--no-apt` 跳过），并配置 `/etc/udev/rules.d/90-kinect2.rules`（可用 `--no-udev` 跳过）。
2. 自动打补丁并编译 `libfreenect2` 到 `~/.local/share/kinectv2-runtime/freenect2`（若已存在则直接复用）。
3. 自动通过 `x86_64-w64-mingw32-gcc`、`zig cc` 或 `uv + ziglang` 编译 `vvtechs_worker.exe` 与 `k4wcll.dll`（或复用已有 PE64 二进制）。
4. 校验并解压 `kinectv2_ms_runtime_v2.0_1409.zip` 到 `./dist/kinectv2_linux_bundle` 与 `~/.local/share/kinectv2-runtime/dist/kinectv2_linux_bundle`。
5. 初始化专用 `~/.wine-kinectv2` 前缀、禁用 `wineusb`/`winebus` 服务，并安装 DXVK x64（`d3d11.dll`、`dxgi.dll`）。
6. 通过 CMake 编译 `lib/libkinectv2_sdk.so`、`bin/kinectv2_visualizer`、`bin/cpp_sdk_demo` 与 C++ 单元测试。
7. 创建 `.venv` 并以可编辑模式安装 `pykinectskel2`（注册 `kinectv2-demo` 与 `kinectv2-assets` 命令）。
8. 自动运行 `ctest`、`tests/test_python_api.py`、`tests/test_runtime_assets.py` 与 `tests/verify_linux_parity.py`。

常用参数：

- `--dry-run`：仅输出检测结果与计划执行的命令，不修改任何文件。
- `--no-visualizer`：不编译 SDL2/OpenCV 桌面可视化工具（适合无桌面服务器）。
- `--runtime-root DIR` / `--wineprefix DIR` / `--venv DIR`：自定义路径。
- `--skip-verify`：跳过安装后验证测试。

---

## 5. Windows x64 一键安装（`scripts/build_windows_sdk.ps1`）

无需安装 Visual Studio、MSVC 或系统 CMake（通过 `uv` + `ziglang` 直接编译 `libusb`、`libjpeg-turbo`、带补丁的 `libfreenect2`、`vvtechs_worker.exe`、`k4wcll.dll` 与 `kinectv2_sdk.dll`）。

1. 安装 **UsbDk（x64）**（推荐），或使用 Zadig 将 `Xbox NUI Sensor (Composite Parent)`（`VID 045E`、`PID 02C4` / `02D8`）绑定为 **libusbK** 驱动。
2. 在项目根目录执行单条命令：

```powershell
# 自动检测 dist\kinectv2_ms_runtime_v2.0_1409.zip 或 C:\Windows\System32\Kinect：
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1

# 或显式指定压缩包／下载官方安装包：
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1 -AssetsZip .\dist\kinectv2_ms_runtime_v2.0_1409.zip
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1 -DownloadInstaller
```

脚本会同步部署 `%LOCALAPPDATA%\kinectv2-runtime` 与仓库 `bin/`、`dist/`，创建 `.venv` 安装 `pykinectskel2`，并自动运行 `tests\test_python_api.py` 与 `tests\test_runtime_assets.py`。

---

## 6. 运行时自动解压与环境变量

初始化 `KinectV2Sensor`（启用骨架流）或 `KinectV2BodyTracker` 时，若目标 Bundle 目录尚未包含微软运行时文件，包会按以下顺序自动查找并校验解压 `kinectv2_ms_runtime_v2.0_1409.zip`：

1. 构造函数显式传入的 `assets_zip=...`
2. 环境变量 `KINECTV2_ASSETS_ZIP`
3. `<repo_root>/dist/kinectv2_ms_runtime_v2.0_1409.zip`
4. `<repo_root>/kinectv2_ms_runtime_v2.0_1409.zip`
5. 当前工作目录下的 `dist/kinectv2_ms_runtime_v2.0_1409.zip` 与 `kinectv2_ms_runtime_v2.0_1409.zip`
6. `<runtime_root>/kinectv2_ms_runtime_v2.0_1409.zip` 与 `<runtime_root>/dist/kinectv2_ms_runtime_v2.0_1409.zip`

相关环境变量：

- `KINECTV2_ASSETS_ZIP`：指定 `kinectv2_ms_runtime_v2.0_1409.zip` 的绝对路径。
- `KINECTV2_RUNTIME_ROOT`：覆盖默认运行时根目录（Linux 默认为 `~/.local/share/kinectv2-runtime`，Windows 默认为 `%LOCALAPPDATA%\kinectv2-runtime`）。

Python API 与 CLI 示例：

```python
from pykinectskel2 import ensure_ms_runtime_assets, KinectV2Sensor, KV2_STREAM_ALL

# 可选：显式预检并自动解压
status = ensure_ms_runtime_assets()

# 或直接启动 KinectV2Sensor，由构造函数自动解压
with KinectV2Sensor(stream_flags=KV2_STREAM_ALL, assets_zip="/path/to/kinectv2_ms_runtime_v2.0_1409.zip") as sensor:
    ...
```

```bash
.venv/bin/kinectv2-assets status
.venv/bin/kinectv2-assets verify
.venv/bin/kinectv2-assets unpack --dest ./dist/kinectv2_linux_bundle
```

---

## 7. 验证与常见问题排查

在接入物理传感器前，可运行完整离线测试集：

```bash
ctest --test-dir build --output-on-failure
.venv/bin/python tests/test_python_api.py
.venv/bin/python tests/test_runtime_assets.py
.venv/bin/python tests/verify_linux_parity.py --bundle ./dist/kinectv2_linux_bundle --wineprefix "$HOME/.wine-kinectv2"
```

常见问题：

- **32 位 PE32 DLL 被拒绝（`0x014C`）**：请确认 `vvtechs.dll`、`msvcr110.dll`、`msvcp110.dll` 来自 64 位的 `System32`（而非 `SysWOW64`）。
- **Linux 缺少解包工具**：使用 `--from-installer` 或 `--download-installer` 前请先安装 `sudo apt-get install -y p7zip-full cabextract`。
- **Wine 下 Vulkan / DXVK 初始化失败**：运行 `vulkaninfo --summary`，并确认 `$WINEPREFIX/drive_c/windows/system32/{d3d11.dll,dxgi.dll}` 为 DXVK x64 版本。
- **Linux USB 权限不足**：写入 `/etc/udev/rules.d/90-kinect2.rules` 后请重新插拔 Kinect v2 USB 线缆，使权限与禁用自动休眠规则生效。
