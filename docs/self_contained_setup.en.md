# Self-Contained One-Command Setup Guide (`pykinectskel2`)

[English](self_contained_setup.en.md) | [繁體中文](self_contained_setup.zh-TW.md) | [简体中文](self_contained_setup.zh-CN.md)

This guide explains how to deploy `pykinectskel2` on a fresh **Linux x86_64** or **Windows x64** machine in a single command, using one portable, git-ignored proprietary Microsoft Kinect for Windows SDK v2.0_1409 runtime archive (`kinectv2_ms_runtime_v2.0_1409.zip`).

---

## 1. Architecture Overview

`pykinectskel2` strictly separates open-source code from Microsoft's proprietary skeleton tracking files:

- **Open-source repository (Apache-2.0)**: C/C++17 zero-copy runtime (`libkinectv2_sdk.so` / `kinectv2_sdk.dll`), clean-room PE64 worker (`vvtechs_worker.exe` + `k4wcll.dll`), patched `libfreenect2`, Python bindings (`pykinectskel2` / `kinectv2_sdk`), and installers.
- **Git-ignored proprietary runtime archive (`dist/kinectv2_ms_runtime_v2.0_1409.zip`, ~28.3 MiB zipped)**: Contains the 5 required Microsoft Kinect SDK v2.0_1409 runtime files (`vvtechs.dll`, `exemplardb.xmplr`, `FernsModel.bin`, `HeadPosition.mshdf`, `LSVMGripReleaseRight.gbd`), optional x64 Visual C++ 2012 CRT DLLs (`msvcr110.dll`, `msvcp110.dll`), and a signed-style integrity `manifest.json`.
- `.gitignore` excludes `dist/` and `kinectv2_ms_runtime*.zip` so proprietary files are never committed to Git.
- The **same single zip archive** works across both Linux and Windows and is automatically verified and unpacked on demand by `./install.sh`, `scripts/build_windows_sdk.ps1`, `KinectV2Sensor`, and `KinectV2BodyTracker`.

---

## 2. Generating `kinectv2_ms_runtime_v2.0_1409.zip` (One-Time)

`scripts/pack_ms_runtime_zip.py` uses only the Python 3.9+ standard library (no `numpy` or virtual environment required) and supports three source paths:

### Option A: From a Windows Machine with Kinect SDK v2.0_1409 Installed

```powershell
python scripts\pack_ms_runtime_zip.py
```

Auto-detects `C:\Windows\System32\Kinect` and x64 CRT DLLs from `C:\Windows\System32`, verifies every SHA-256 and PE64 header, and writes `dist\kinectv2_ms_runtime_v2.0_1409.zip`.

### Option B: Directly from `KinectSDK-v2.0_1409-Setup.exe` (Linux or Windows, No Windows GUI Install)

You can extract the required files directly from the official Microsoft installer (`KinectSDK-v2.0_1409-Setup.exe`, `289,212,808` bytes, MD5 `09a95ea4bdb9a619828e6d13ac486962`, available from [Microsoft Download Center](https://www.microsoft.com/en-us/download/details.aspx?id=44561)):

```bash
# Linux prerequisite for unpacking Microsoft Burn/MSI/CAB containers:
sudo apt-get install -y p7zip-full cabextract

# Extract & pack from a local installer file:
python3 scripts/pack_ms_runtime_zip.py --from-installer /path/to/KinectSDK-v2.0_1409-Setup.exe

# Or download the official installer from Microsoft and pack in one step:
python3 scripts/pack_ms_runtime_zip.py --download-installer
```

The extractor matches payloads by reference SHA-256 even when MSI/CAB internal names are mangled, and skips any 32-bit x86 binaries automatically.

### Option C: From an Existing Staged Bundle Folder

```bash
python3 scripts/pack_ms_runtime_zip.py --from-dir ./dist/kinectv2_linux_bundle
```

### Verify an Existing Zip Without Unpacking

```bash
python3 scripts/pack_ms_runtime_zip.py --verify ./dist/kinectv2_ms_runtime_v2.0_1409.zip
# Or after installing the Python package:
.venv/bin/kinectv2-assets verify
```

---

## 3. Archive Contents & Integrity Gates

| File | Required | Type | Reference Size (bytes) | Reference SHA-256 (prefix) |
| :--- | :---: | :---: | ---: | :--- |
| `vvtechs.dll` | Yes | x86_64 PE64 DLL | 1,935,744 / 1,937,392 | `3825b0a5264fc576...` / `76206b59c1c6d77c...` |
| `exemplardb.xmplr` | Yes | Model Data | 36,700,552 | `7f16906d72c98bf6...` |
| `FernsModel.bin` | Yes | Model Data | 932,064 | `28fa27b2ced75a01...` |
| `HeadPosition.mshdf` | Yes | Model Data | 262,352 | `fd86285cb779c76e...` |
| `LSVMGripReleaseRight.gbd` | Yes | Model Data | 7,492 | `a0c1481d2c742b7f...` |
| `msvcr110.dll` | Optional | x86_64 PE64 DLL | 849,360 | `ae996edb9b050677...` |
| `msvcp110.dll` | Optional | x86_64 PE64 DLL | 661,456 | `27f394ae01d12f85...` |
| `manifest.json` | Yes | Schema v1 JSON | — | Lists exact sizes and SHA-256 digests |

Every `verify` and `unpack` operation enforces:

1. Exact SHA-256 and byte-size validation against both `manifest.json` and the official SDK v2.0_1409 reference hashes.
2. Strict 64-bit COFF PE64 check (`Machine == 0x8664`) on all DLLs so 32-bit `SysWOW64` DLLs are always rejected (even with `--allow-unverified`).
3. Archive safety checks rejecting Zip Slip path traversal (`../`), subdirectories, symlinks, unrecognized extra files, and duplicate member names.
4. Atomic write-then-rename unpacking that preserves existing `vvtechs_worker.exe` and `k4wcll.dll`.

---

## 4. One-Command Linux x86_64 Installation (`./install.sh`)

Run `./install.sh` directly on a fresh clone — if `dist/kinectv2_ms_runtime_v2.0_1409.zip` is already present it is unpacked offline; otherwise `./install.sh` automatically downloads Microsoft's official `KinectSDK-v2.0_1409-Setup.exe`, verifies its MD5, generates `dist/kinectv2_ms_runtime_v2.0_1409.zip`, and stages all runtime files (pass `--offline` to disable network download):

```bash
# Zero-argument install (uses local zip if present, or auto-downloads official Microsoft SDK):
./install.sh

# Or supply an external zip path in offline mode:
./install.sh --assets-zip /path/to/kinectv2_ms_runtime_v2.0_1409.zip --offline
```

What `./install.sh` automates (idempotently):

1. Installs missing apt build/extraction dependencies (skipped automatically if already present or with `--no-apt`) and configures `/etc/udev/rules.d/90-kinect2.rules` (skip with `--no-udev`).
2. Builds and installs patched `libfreenect2` into `~/.local/share/kinectv2-runtime/freenect2` (reused if already built).
3. Compiles `vvtechs_worker.exe` and `k4wcll.dll` using `x86_64-w64-mingw32-gcc`, `zig cc`, or `uv + ziglang` (or reuses pre-staged PE64 binaries).
4. Verifies and unpacks `kinectv2_ms_runtime_v2.0_1409.zip` into both `./dist/kinectv2_linux_bundle` and `~/.local/share/kinectv2-runtime/dist/kinectv2_linux_bundle`.
5. Initializes `~/.wine-kinectv2`, disables `wineusb`/`winebus` services so Wine never contends with `libfreenect2`, and installs DXVK x64 (`d3d11.dll`, `dxgi.dll`).
6. Builds `lib/libkinectv2_sdk.so`, `bin/kinectv2_visualizer`, `bin/cpp_sdk_demo`, and C++ unit tests via CMake.
7. Creates `.venv` and installs `pykinectskel2` in editable mode (`kinectv2-demo` and `kinectv2-assets` CLIs).
8. Runs `ctest`, `tests/test_python_api.py`, `tests/test_runtime_assets.py`, and `tests/verify_linux_parity.py`.

Useful flags:

- `--dry-run`: Preview detected state and commands without making changes.
- `--no-visualizer`: Skip SDL2/OpenCV visualizer (useful for headless servers).
- `--runtime-root DIR` / `--wineprefix DIR` / `--venv DIR`: Override default paths.
- `--skip-verify`: Skip post-install verification tests.

---

## 5. One-Command Windows x64 Installation (`scripts/build_windows_sdk.ps1`)

No Visual Studio, MSVC, or system CMake is required (`uv` + `ziglang` compiles `libusb`, `libjpeg-turbo`, patched `libfreenect2`, `vvtechs_worker.exe`, `k4wcll.dll`, and `kinectv2_sdk.dll` natively).

1. Install **UsbDk (x64)** (recommended) or bind **libusbK** via Zadig to `Xbox NUI Sensor (Composite Parent)` (`VID 045E`, `PID 02C4` / `02D8`).
2. Run one command from the repository root:

```powershell
# Auto-detects dist\kinectv2_ms_runtime_v2.0_1409.zip or C:\Windows\System32\Kinect:
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1

# Or specify an archive or official Microsoft installer explicitly:
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1 -AssetsZip .\dist\kinectv2_ms_runtime_v2.0_1409.zip
powershell -ExecutionPolicy Bypass -File .\scripts\build_windows_sdk.ps1 -DownloadInstaller
```

This builds and stages `%LOCALAPPDATA%\kinectv2-runtime` and repository `bin/` + `dist/`, installs `.venv` with `pykinectskel2`, and runs `tests\test_python_api.py` and `tests\test_runtime_assets.py`.

---

## 6. Runtime Auto-Unpacking & Environment Variables

When you instantiate `KinectV2Sensor` (with body tracking enabled) or `KinectV2BodyTracker`, `pykinectskel2` checks whether the target bundle directory already contains valid Microsoft runtime files. If missing, it automatically searches for `kinectv2_ms_runtime_v2.0_1409.zip` in this exact order:

1. Explicit `assets_zip=...` argument
2. Environment variable `KINECTV2_ASSETS_ZIP`
3. `<repo_root>/dist/kinectv2_ms_runtime_v2.0_1409.zip`
4. `<repo_root>/kinectv2_ms_runtime_v2.0_1409.zip`
5. `<cwd>/dist/kinectv2_ms_runtime_v2.0_1409.zip` and `<cwd>/kinectv2_ms_runtime_v2.0_1409.zip`
6. `<runtime_root>/kinectv2_ms_runtime_v2.0_1409.zip` and `<runtime_root>/dist/kinectv2_ms_runtime_v2.0_1409.zip`

Environment variables:

- `KINECTV2_ASSETS_ZIP`: Explicit path to `kinectv2_ms_runtime_v2.0_1409.zip`.
- `KINECTV2_RUNTIME_ROOT`: Override the default runtime root (`~/.local/share/kinectv2-runtime` on Linux, `%LOCALAPPDATA%\kinectv2-runtime` on Windows).

Python API & CLI examples:

```python
from pykinectskel2 import ensure_ms_runtime_assets, KinectV2Sensor, KV2_STREAM_ALL

# Optional explicit pre-check / auto-unpack:
status = ensure_ms_runtime_assets()

# Or let KinectV2Sensor auto-unpack automatically on startup:
with KinectV2Sensor(stream_flags=KV2_STREAM_ALL, assets_zip="/path/to/kinectv2_ms_runtime_v2.0_1409.zip") as sensor:
    ...
```

```bash
.venv/bin/kinectv2-assets status
.venv/bin/kinectv2-assets verify
.venv/bin/kinectv2-assets unpack --dest ./dist/kinectv2_linux_bundle
```

---

## 7. Verification & Troubleshooting

Run the full offline verification suite before plugging in a sensor:

```bash
ctest --test-dir build --output-on-failure
.venv/bin/python tests/test_python_api.py
.venv/bin/python tests/test_runtime_assets.py
.venv/bin/python tests/verify_linux_parity.py --bundle ./dist/kinectv2_linux_bundle --wineprefix "$HOME/.wine-kinectv2"
```

Common issues:

- **32-bit PE32 DLL rejected (`0x014C`)**: Make sure `vvtechs.dll`, `msvcr110.dll`, and `msvcp110.dll` come from 64-bit `System32` (not `SysWOW64`).
- **Missing extractor tools on Linux**: Install `sudo apt-get install -y p7zip-full cabextract` before using `--from-installer` or `--download-installer`.
- **Vulkan / DXVK initialization failure under Wine**: Check `vulkaninfo --summary` and ensure `$WINEPREFIX/drive_c/windows/system32/{d3d11.dll,dxgi.dll}` are DXVK x64 DLLs.
- **USB permission denied on Linux**: Re-plug the Kinect v2 after installing `/etc/udev/rules.d/90-kinect2.rules` so the kernel applies the new permissions and disables USB autosuspend.
