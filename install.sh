#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNTIME_ROOT="${KINECTV2_RUNTIME_ROOT:-$HOME/.local/share/kinectv2-runtime}"
WINEPREFIX_DIR="${WINEPREFIX:-$HOME/.wine-kinectv2}"
DXVK_VERSION="${KV2_DXVK_VERSION:-2.5.3}"
VENV_DIR="$REPO_ROOT/.venv"
ASSETS_ZIP="${KINECTV2_ASSETS_ZIP:-}"
FROM_INSTALLER=""
DOWNLOAD_INSTALLER=1
NO_APT=0
NO_UDEV=0
BUILD_VISUALIZER="ON"
NO_WINE_SETUP=0
SKIP_VERIFY=0
ALLOW_UNVERIFIED=0
DRY_RUN=0

usage() {
    cat <<'EOF'
Usage: ./install.sh [OPTIONS]

Self-contained one-command Linux x86_64 installer for pykinectskel2.
Builds patched libfreenect2, clean-room PE64 skeleton worker, C/C++17 SDK,
desktop visualizer, Python package, Wine64 + DXVK prefix, and verifies the
proprietary Microsoft Kinect SDK v2.0_1409 runtime archive.

Options:
  --assets-zip PATH        Path to kinectv2_ms_runtime_v2.0_1409.zip
                           (auto-detected in ./dist/, ./, or $RUNTIME_ROOT/)
  --from-installer PATH    Path to official KinectSDK-v2.0_1409-Setup.exe
                           (extracts and packs dist/kinectv2_ms_runtime_v2.0_1409.zip)
  --download-installer     Auto-download official KinectSDK-v2.0_1409-Setup.exe
                           from Microsoft if local assets/zip are absent (default)
  --no-download-installer, --offline
                           Do not download KinectSDK-v2.0_1409-Setup.exe when
                           local zip/assets are missing
  --runtime-root DIR       Runtime root directory (default: ~/.local/share/kinectv2-runtime)
  --wineprefix DIR         Dedicated Wine64 prefix (default: ~/.wine-kinectv2)
  --dxvk-version VER       DXVK release version if not installed (default: 2.5.3)
  --venv DIR               Python virtual environment path (default: ./.venv)
  --no-apt                 Skip apt-get installation of system packages
  --no-udev                Skip installing /etc/udev/rules.d/90-kinect2.rules
  --no-visualizer          Build without SDL2 + OpenCV desktop visualizer
  --no-wine-setup          Skip Wine64 prefix and DXVK setup
  --skip-verify            Skip post-install C++, Python, and offline parity tests
  --allow-unverified       Allow non-reference asset hashes (PE64 still enforced)
  --dry-run                Print detected state and planned actions without modifying files
  -h, --help               Show this help message

Examples:
  ./install.sh
  ./install.sh --assets-zip ~/Downloads/kinectv2_ms_runtime_v2.0_1409.zip
  ./install.sh --from-installer ~/Downloads/KinectSDK-v2.0_1409-Setup.exe
  ./install.sh --download-installer
  ./install.sh --no-apt --no-udev --no-wine-setup
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --assets-zip)
            ASSETS_ZIP="$2"
            shift 2
            ;;
        --from-installer)
            FROM_INSTALLER="$2"
            shift 2
            ;;
        --download-installer)
            DOWNLOAD_INSTALLER=1
            shift
            ;;
        --no-download-installer|--offline)
            DOWNLOAD_INSTALLER=0
            shift
            ;;
        --runtime-root)
            RUNTIME_ROOT="$2"
            shift 2
            ;;
        --wineprefix)
            WINEPREFIX_DIR="$2"
            shift 2
            ;;
        --dxvk-version)
            DXVK_VERSION="$2"
            shift 2
            ;;
        --venv)
            VENV_DIR="$2"
            shift 2
            ;;
        --no-apt)
            NO_APT=1
            shift
            ;;
        --no-udev)
            NO_UDEV=1
            shift
            ;;
        --no-visualizer)
            BUILD_VISUALIZER="OFF"
            shift
            ;;
        --no-wine-setup)
            NO_WINE_SETUP=1
            shift
            ;;
        --skip-verify)
            SKIP_VERIFY=1
            shift
            ;;
        --allow-unverified)
            ALLOW_UNVERIFIED=1
            shift
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "ERROR: Unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

log() {
    printf '[install.sh] %s\n' "$*"
}

run_or_dry() {
    if [ "$DRY_RUN" -eq 1 ]; then
        printf '[dry-run] %s\n' "$*"
    else
        "$@"
    fi
}

OS_NAME="$(uname -s)"
ARCH_NAME="$(uname -m)"
if [ "$OS_NAME" != "Linux" ] || [ "$ARCH_NAME" != "x86_64" ]; then
    echo "ERROR: install.sh targets Linux x86_64 (detected ${OS_NAME}/${ARCH_NAME})." >&2
    echo "       For Windows x64, run: powershell -ExecutionPolicy Bypass -File .\\scripts\\build_windows_sdk.ps1" >&2
    exit 1
fi

PYTHON_BIN="$(command -v python3 || true)"
if [ -z "$PYTHON_BIN" ]; then
    echo "ERROR: python3 is required on PATH." >&2
    exit 1
fi

BUNDLE_DIR="$REPO_ROOT/dist/kinectv2_linux_bundle"
RT_BUNDLE_DIR="$RUNTIME_ROOT/dist/kinectv2_linux_bundle"
REPO_ZIP_DEFAULT="$REPO_ROOT/dist/kinectv2_ms_runtime_v2.0_1409.zip"

find_wine64() {
    if [ -x "$HOME/.local/bin/wine64" ]; then
        echo "$HOME/.local/bin/wine64"
    elif command -v wine64 >/dev/null 2>&1; then
        command -v wine64
    elif command -v wine >/dev/null 2>&1; then
        command -v wine
    else
        echo ""
    fi
}

log "Repository root : $REPO_ROOT"
log "Runtime root    : $RUNTIME_ROOT"
log "Bundle dir      : $BUNDLE_DIR"
log "Wine64 prefix   : $WINEPREFIX_DIR"
log "Python venv     : $VENV_DIR"
log "Visualizer      : $BUILD_VISUALIZER"

# Pre-resolve local runtime zip (if already present) before apt dependency check
if [ -z "$ASSETS_ZIP" ]; then
    for cand in \
        "$REPO_ZIP_DEFAULT" \
        "$REPO_ROOT/kinectv2_ms_runtime_v2.0_1409.zip" \
        "$RUNTIME_ROOT/kinectv2_ms_runtime_v2.0_1409.zip" \
        "$RUNTIME_ROOT/dist/kinectv2_ms_runtime_v2.0_1409.zip"; do
        if [ -f "$cand" ]; then
            ASSETS_ZIP="$cand"
            break
        fi
    done
fi

NEED_INSTALLER_EXTRACT=0
if [ -n "$FROM_INSTALLER" ]; then
    NEED_INSTALLER_EXTRACT=1
elif [ -z "$ASSETS_ZIP" ] && ! { [ -f "$BUNDLE_DIR/vvtechs.dll" ] && [ -f "$BUNDLE_DIR/exemplardb.xmplr" ]; } && [ "$DOWNLOAD_INSTALLER" -eq 1 ]; then
    NEED_INSTALLER_EXTRACT=1
fi
# ---------------------------------------------------------------------------
# Step 1/8: System build dependencies and USB udev rules (idempotent)
# ---------------------------------------------------------------------------
FN2_PREFIX="$RUNTIME_ROOT/freenect2"
NEED_FN2_BUILD=1
if { [ -f "$FN2_PREFIX/lib/libfreenect2.so" ] || [ -f "$FN2_PREFIX/lib64/libfreenect2.so" ]; } \
   && [ -f "$FN2_PREFIX/include/libfreenect2/libfreenect2.hpp" ]; then
    NEED_FN2_BUILD=0
fi

if [ "$NO_APT" -eq 0 ] && command -v apt-get >/dev/null 2>&1; then
    MISSING_PKGS=()
    command -v g++ >/dev/null 2>&1 || MISSING_PKGS+=(build-essential)
    command -v cmake >/dev/null 2>&1 || MISSING_PKGS+=(cmake)
    command -v pkg-config >/dev/null 2>&1 || MISSING_PKGS+=(pkg-config)
    command -v git >/dev/null 2>&1 || MISSING_PKGS+=(git)
    command -v curl >/dev/null 2>&1 || MISSING_PKGS+=(curl)
    if [ "$NEED_FN2_BUILD" -eq 1 ]; then
        (pkg-config --exists libusb-1.0 2>/dev/null) || MISSING_PKGS+=(libusb-1.0-0-dev)
        (pkg-config --exists libturbojpeg 2>/dev/null || [ -f /usr/include/turbojpeg.h ]) || MISSING_PKGS+=(libturbojpeg0-dev)
        [ -f /usr/include/CL/cl.h ] || MISSING_PKGS+=(ocl-icd-opencl-dev opencl-headers)
    fi
    if ! command -v x86_64-w64-mingw32-gcc >/dev/null 2>&1 \
       && ! { [ -n "${ZIG_EXE:-}" ] && [ -x "${ZIG_EXE}" ]; } \
       && ! command -v zig >/dev/null 2>&1 \
       && ! command -v uv >/dev/null 2>&1 \
       && ! { [ -f "$BUNDLE_DIR/vvtechs_worker.exe" ] && [ -f "$BUNDLE_DIR/k4wcll.dll" ]; } \
       && ! { [ -f "$RT_BUNDLE_DIR/vvtechs_worker.exe" ] && [ -f "$RT_BUNDLE_DIR/k4wcll.dll" ]; }; then
        MISSING_PKGS+=(gcc-mingw-w64-x86-64)
    fi
    if ! command -v uv >/dev/null 2>&1 && ! "$PYTHON_BIN" -c "import venv, ensurepip" >/dev/null 2>&1; then
        MISSING_PKGS+=(python3-venv)
    fi
    if [ "$NEED_INSTALLER_EXTRACT" -eq 1 ]; then
        command -v 7z >/dev/null 2>&1 || MISSING_PKGS+=(p7zip-full)
        command -v cabextract >/dev/null 2>&1 || MISSING_PKGS+=(cabextract)
    fi
    if [ "$BUILD_VISUALIZER" = "ON" ]; then
        (pkg-config --exists sdl2 2>/dev/null) || MISSING_PKGS+=(libsdl2-dev)
        (pkg-config --exists opencv4 2>/dev/null || pkg-config --exists opencv 2>/dev/null) || MISSING_PKGS+=(libopencv-dev)
    fi
    if [ "$NO_WINE_SETUP" -eq 0 ] && [ -z "$(find_wine64)" ]; then
        MISSING_PKGS+=(wine64 wine)
    fi
    if [ "$NO_WINE_SETUP" -eq 0 ] && [ "$SKIP_VERIFY" -eq 0 ] \
       && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ] \
       && ! command -v Xvfb >/dev/null 2>&1; then
        MISSING_PKGS+=(xvfb)
    fi

    if [ "${#MISSING_PKGS[@]}" -gt 0 ]; then
        log "[1/8] Installing missing apt packages: ${MISSING_PKGS[*]}"
        run_or_dry sudo apt-get update
        run_or_dry sudo apt-get install -y "${MISSING_PKGS[@]}"
    else
        log "[1/8] System build dependencies already present."
    fi
else
    log "[1/8] Skipping apt package installation."
fi

if [ "$NO_UDEV" -eq 0 ]; then
    UDEV_RULE="/etc/udev/rules.d/90-kinect2.rules"
    if [ ! -f "$UDEV_RULE" ]; then
        log "[1/8] Installing Kinect v2 USB udev rules at $UDEV_RULE"
        if [ "$DRY_RUN" -eq 1 ]; then
            echo "[dry-run] write $UDEV_RULE and reload udevadm"
        else
            sudo tee "$UDEV_RULE" >/dev/null <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02c4", MODE="0666", ATTR{power/control}="on"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02d8", MODE="0666", ATTR{power/control}="on"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02d9", MODE="0666", ATTR{power/control}="on"
EOF
            sudo udevadm control --reload-rules
            sudo udevadm trigger
        fi
    else
        log "[1/8] Kinect v2 udev rule already installed ($UDEV_RULE)."
    fi
else
    log "[1/8] Skipping udev rule installation."
fi

# ---------------------------------------------------------------------------
# Step 2/8: Patched libfreenect2
# ---------------------------------------------------------------------------
if [ "$NEED_FN2_BUILD" -eq 0 ]; then
    log "[2/8] Reusing existing patched libfreenect2 at $FN2_PREFIX"
else
    log "[2/8] Building patched libfreenect2 into $FN2_PREFIX"
    if [ "$DRY_RUN" -eq 1 ]; then
        echo "[dry-run] FREENECT2_SRC_DIR=${FREENECT2_SRC_DIR:-$RUNTIME_ROOT/src/libfreenect2} $REPO_ROOT/scripts/build_libfreenect2.sh $FN2_PREFIX"
    else
        FREENECT2_SRC_DIR="${FREENECT2_SRC_DIR:-$RUNTIME_ROOT/src/libfreenect2}" \
            "$REPO_ROOT/scripts/build_libfreenect2.sh" "$FN2_PREFIX"
    fi
fi

# ---------------------------------------------------------------------------
# Step 3/8: Clean-room PE64 worker (vvtechs_worker.exe + k4wcll.dll)
# ---------------------------------------------------------------------------
build_pe64_worker() {
    local out_bin="$REPO_ROOT/bin"
    local worker_out="$out_bin/vvtechs_worker.exe"
    local k4wcll_out="$out_bin/k4wcll.dll"

    if [ "$DRY_RUN" -eq 1 ]; then
        echo "[dry-run] compile or reuse vvtechs_worker.exe and k4wcll.dll -> $BUNDLE_DIR"
        return 0
    fi

    mkdir -p "$out_bin" "$BUNDLE_DIR" "$RT_BUNDLE_DIR"

    if command -v x86_64-w64-mingw32-gcc >/dev/null 2>&1; then
        log "[3/8] Compiling vvtechs_worker.exe + k4wcll.dll with x86_64-w64-mingw32-gcc"
        x86_64-w64-mingw32-gcc -shared -O2 \
            "$REPO_ROOT/native/src/k4wcll_stub.c" \
            -o "$k4wcll_out"
        x86_64-w64-mingw32-gcc -O2 \
            -I"$REPO_ROOT/native/include" \
            "$REPO_ROOT/native/src/vvtechs_worker.c" \
            -lws2_32 -ld3d11 -luser32 \
            -o "$worker_out"
    elif [ -n "${ZIG_EXE:-}" ] && [ -x "${ZIG_EXE}" ]; then
        log "[3/8] Compiling vvtechs_worker.exe + k4wcll.dll with ZIG_EXE=$ZIG_EXE"
        "$ZIG_EXE" cc -target x86_64-windows-gnu -shared -O2 \
            "$REPO_ROOT/native/src/k4wcll_stub.c" -o "$k4wcll_out"
        "$ZIG_EXE" cc -target x86_64-windows-gnu -O2 \
            -I"$REPO_ROOT/native/include" \
            "$REPO_ROOT/native/src/vvtechs_worker.c" \
            -lws2_32 -ld3d11 -luser32 -o "$worker_out"
    elif command -v zig >/dev/null 2>&1; then
        log "[3/8] Compiling vvtechs_worker.exe + k4wcll.dll with zig cc"
        zig cc -target x86_64-windows-gnu -shared -O2 \
            "$REPO_ROOT/native/src/k4wcll_stub.c" -o "$k4wcll_out"
        zig cc -target x86_64-windows-gnu -O2 \
            -I"$REPO_ROOT/native/include" \
            "$REPO_ROOT/native/src/vvtechs_worker.c" \
            -lws2_32 -ld3d11 -luser32 -o "$worker_out"
    elif [ -f "$BUNDLE_DIR/vvtechs_worker.exe" ] && [ -f "$BUNDLE_DIR/k4wcll.dll" ]; then
        log "[3/8] Reusing pre-staged PE64 vvtechs_worker.exe + k4wcll.dll in $BUNDLE_DIR"
        cp -f "$BUNDLE_DIR/vvtechs_worker.exe" "$worker_out"
        cp -f "$BUNDLE_DIR/k4wcll.dll" "$k4wcll_out"
    elif [ -f "$RT_BUNDLE_DIR/vvtechs_worker.exe" ] && [ -f "$RT_BUNDLE_DIR/k4wcll.dll" ]; then
        log "[3/8] Reusing pre-staged PE64 vvtechs_worker.exe + k4wcll.dll in $RT_BUNDLE_DIR"
        cp -f "$RT_BUNDLE_DIR/vvtechs_worker.exe" "$worker_out"
        cp -f "$RT_BUNDLE_DIR/k4wcll.dll" "$k4wcll_out"
    elif command -v uv >/dev/null 2>&1; then
        log "[3/8] Compiling vvtechs_worker.exe + k4wcll.dll via uv + ziglang"
        uv run --no-project --with ziglang python - "$REPO_ROOT" "$k4wcll_out" "$worker_out" <<'PY'
import subprocess, sys
from pathlib import Path
import ziglang

repo = Path(sys.argv[1])
k4wcll_out = sys.argv[2]
worker_out = sys.argv[3]
zig = str(Path(ziglang.__file__).resolve().parent / "zig")
subprocess.run(
    [zig, "cc", "-target", "x86_64-windows-gnu", "-shared", "-O2", str(repo / "native/src/k4wcll_stub.c"), "-o", k4wcll_out],
    check=True,
)
subprocess.run(
    [zig, "cc", "-target", "x86_64-windows-gnu", "-O2", f"-I{repo / 'native/include'}", str(repo / "native/src/vvtechs_worker.c"), "-lws2_32", "-ld3d11", "-luser32", "-o", worker_out],
    check=True,
)
PY
    else
        echo "ERROR: Could not compile vvtechs_worker.exe and k4wcll.dll." >&2
        echo "       Install mingw-w64 (sudo apt-get install -y mingw-w64) or uv/zig." >&2
        exit 1
    fi

    cp -f "$worker_out" "$BUNDLE_DIR/vvtechs_worker.exe"
    cp -f "$k4wcll_out" "$BUNDLE_DIR/k4wcll.dll"
    cp -f "$worker_out" "$RT_BUNDLE_DIR/vvtechs_worker.exe"
    cp -f "$k4wcll_out" "$RT_BUNDLE_DIR/k4wcll.dll"
}

build_pe64_worker

# ---------------------------------------------------------------------------
# Step 4/8: Proprietary Microsoft Kinect SDK v2.0_1409 runtime assets
# ---------------------------------------------------------------------------
log "[4/8] Verifying and staging Microsoft Kinect SDK v2.0_1409 runtime assets"
UNVERIFIED_FLAG=()
if [ "$ALLOW_UNVERIFIED" -eq 1 ]; then
    UNVERIFIED_FLAG+=(--allow-unverified)
fi

if [ -n "$FROM_INSTALLER" ]; then
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/pack_ms_runtime_zip.py" \
        --from-installer "$FROM_INSTALLER" \
        --out "$REPO_ZIP_DEFAULT" \
        "${UNVERIFIED_FLAG[@]}"
    ASSETS_ZIP="$REPO_ZIP_DEFAULT"
elif [ "$DOWNLOAD_INSTALLER" -eq 1 ] && [ -z "$ASSETS_ZIP" ] && ! { [ -f "$BUNDLE_DIR/vvtechs.dll" ] && [ -f "$BUNDLE_DIR/exemplardb.xmplr" ]; }; then
    log "[4/8] No local runtime zip found; downloading official Microsoft KinectSDK-v2.0_1409-Setup.exe"
    KINECTV2_RUNTIME_ROOT="$RUNTIME_ROOT" run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/pack_ms_runtime_zip.py" \
        --download-installer \
        --out "$REPO_ZIP_DEFAULT" \
        "${UNVERIFIED_FLAG[@]}"
    ASSETS_ZIP="$REPO_ZIP_DEFAULT"
fi

if [ -z "$ASSETS_ZIP" ]; then
    for cand in \
        "$REPO_ZIP_DEFAULT" \
        "$REPO_ROOT/kinectv2_ms_runtime_v2.0_1409.zip" \
        "$RUNTIME_ROOT/kinectv2_ms_runtime_v2.0_1409.zip" \
        "$RUNTIME_ROOT/dist/kinectv2_ms_runtime_v2.0_1409.zip"; do
        if [ -f "$cand" ]; then
            ASSETS_ZIP="$cand"
            break
        fi
    done
fi

if [ -n "$ASSETS_ZIP" ]; then
    log "[4/8] Unpacking verified archive: $ASSETS_ZIP"
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/pack_ms_runtime_zip.py" \
        --unpack-to "$BUNDLE_DIR" --zip "$ASSETS_ZIP" "${UNVERIFIED_FLAG[@]}"
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/pack_ms_runtime_zip.py" \
        --unpack-to "$RT_BUNDLE_DIR" --zip "$ASSETS_ZIP" "${UNVERIFIED_FLAG[@]}"
    if [ "$DRY_RUN" -eq 0 ]; then
        mkdir -p "$(dirname "$REPO_ZIP_DEFAULT")"
        if [ "$(realpath "$ASSETS_ZIP")" != "$(realpath -m "$REPO_ZIP_DEFAULT")" ]; then
            cp -f "$ASSETS_ZIP" "$REPO_ZIP_DEFAULT"
        fi
    else
        echo "[dry-run] ensure verified archive cached at $REPO_ZIP_DEFAULT"
    fi
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/stage_linux_bundle.py" \
        --out "$BUNDLE_DIR" --assets-zip "$ASSETS_ZIP" --worker-dir "$BUNDLE_DIR" "${UNVERIFIED_FLAG[@]}"
elif [ -f "$BUNDLE_DIR/vvtechs.dll" ] && [ -f "$BUNDLE_DIR/exemplardb.xmplr" ]; then
    log "[4/8] Validating existing MS runtime files in $BUNDLE_DIR and packing local archive"
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/pack_ms_runtime_zip.py" \
        --from-dir "$BUNDLE_DIR" --out "$REPO_ZIP_DEFAULT" "${UNVERIFIED_FLAG[@]}"
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/pack_ms_runtime_zip.py" \
        --unpack-to "$RT_BUNDLE_DIR" --zip "$REPO_ZIP_DEFAULT" "${UNVERIFIED_FLAG[@]}"
    run_or_dry "$PYTHON_BIN" "$REPO_ROOT/scripts/stage_linux_bundle.py" \
        --out "$BUNDLE_DIR" --assets-zip "$REPO_ZIP_DEFAULT" --worker-dir "$BUNDLE_DIR" "${UNVERIFIED_FLAG[@]}"
else
    echo "ERROR: Microsoft Kinect SDK v2.0_1409 runtime assets not found (offline mode)." >&2
    echo "       Provide one of:" >&2
    echo "         ./install.sh --assets-zip /path/to/kinectv2_ms_runtime_v2.0_1409.zip" >&2
    echo "         ./install.sh --from-installer /path/to/KinectSDK-v2.0_1409-Setup.exe" >&2
    echo "         ./install.sh                  (auto-downloads official Microsoft installer)" >&2
    exit 1
fi

# ---------------------------------------------------------------------------
# Step 5/8: Dedicated Wine64 prefix + DXVK setup (idempotent)
# ---------------------------------------------------------------------------
if [ "$NO_WINE_SETUP" -eq 0 ]; then
    WINE_BIN="$(find_wine64)"
    if [ -z "$WINE_BIN" ]; then
        echo "ERROR: wine64 not found on PATH or in ~/.local/bin/wine64." >&2
        echo "       Install Wine 8+ or re-run with --no-wine-setup." >&2
        exit 1
    fi
    log "[5/8] Ensuring Wine64 prefix ($WINEPREFIX_DIR) and DXVK using $WINE_BIN"
    if [ "$DRY_RUN" -eq 1 ]; then
        echo "[dry-run] initialize Wine64 prefix $WINEPREFIX_DIR, disable wineusb/winebus, ensure DXVK x64 d3d11.dll + dxgi.dll"
    else
        export WINEPREFIX="$WINEPREFIX_DIR"
        export WINEARCH=win64
        export WINEDEBUG=-all
        if [ ! -f "$WINEPREFIX_DIR/system.reg" ]; then
            "$WINE_BIN" wineboot --init >/dev/null 2>&1 || true
            if command -v wineserver >/dev/null 2>&1; then
                wineserver -w || true
            fi
        fi

        "$WINE_BIN" reg add "HKLM\\System\\CurrentControlSet\\Services\\wineusb" /v Start /t REG_DWORD /d 4 /f >/dev/null 2>&1 || true
        "$WINE_BIN" reg add "HKLM\\System\\CurrentControlSet\\Services\\winebus" /v Start /t REG_DWORD /d 4 /f >/dev/null 2>&1 || true

        SYS32_DIR="$WINEPREFIX_DIR/drive_c/windows/system32"
        mkdir -p "$SYS32_DIR"
        DXVK_MARKER="$WINEPREFIX_DIR/.kinectv2_dxvk_installed"
        D3D11_SIZE=0
        if [ -f "$SYS32_DIR/d3d11.dll" ]; then
            D3D11_SIZE="$(stat -c%s "$SYS32_DIR/d3d11.dll" 2>/dev/null || echo 0)"
        fi
        # Native DXVK d3d11.dll is > 1.5 MiB; Wine built-in stub is much smaller.
        if [ -f "$DXVK_MARKER" ] || [ "$D3D11_SIZE" -gt 1500000 ]; then
            log "[5/8] DXVK x64 already installed in $SYS32_DIR (d3d11.dll=${D3D11_SIZE} bytes)."
        else
            LOCAL_DXVK_X64="$(find "$RUNTIME_ROOT" -maxdepth 3 -type d -path '*/dxvk-*/x64' 2>/dev/null | head -n 1 || true)"
            if [ -z "$LOCAL_DXVK_X64" ]; then
                DXVK_TAR="$RUNTIME_ROOT/dxvk-${DXVK_VERSION}.tar.gz"
                DXVK_URL="https://github.com/doitsujin/dxvk/releases/download/v${DXVK_VERSION}/dxvk-${DXVK_VERSION}.tar.gz"
                mkdir -p "$RUNTIME_ROOT"
                log "[5/8] Downloading DXVK v${DXVK_VERSION} from $DXVK_URL"
                if command -v curl >/dev/null 2>&1; then
                    curl -fL --retry 3 "$DXVK_URL" -o "$DXVK_TAR"
                elif command -v wget >/dev/null 2>&1; then
                    wget -O "$DXVK_TAR" "$DXVK_URL"
                else
                    echo "ERROR: curl or wget is required to download DXVK." >&2
                    exit 1
                fi
                tar -xzf "$DXVK_TAR" -C "$RUNTIME_ROOT"
                LOCAL_DXVK_X64="$RUNTIME_ROOT/dxvk-${DXVK_VERSION}/x64"
            fi
            cp -f "$LOCAL_DXVK_X64/d3d11.dll" "$SYS32_DIR/d3d11.dll"
            cp -f "$LOCAL_DXVK_X64/dxgi.dll" "$SYS32_DIR/dxgi.dll"
            printf 'dxvk_source=%s\n' "$LOCAL_DXVK_X64" > "$DXVK_MARKER"
            log "[5/8] Installed DXVK x64 d3d11.dll & dxgi.dll from $LOCAL_DXVK_X64"
        fi
    fi
else
    log "[5/8] Skipping Wine64 + DXVK setup (--no-wine-setup)."
fi

# ---------------------------------------------------------------------------
# Step 6/8: Build C/C++17 library, visualizer, C++ demo, and C++ unit tests
# ---------------------------------------------------------------------------
log "[6/8] Building C/C++17 SDK via CMake (KV2_BUILD_VISUALIZER=$BUILD_VISUALIZER)"
run_or_dry cmake -S "$REPO_ROOT" -B "$REPO_ROOT/build" \
    -DFREENECT2_ROOT="$FN2_PREFIX" \
    -DKV2_BUILD_VISUALIZER="$BUILD_VISUALIZER" \
    -DKV2_BUILD_EXAMPLES=ON \
    -DKV2_BUILD_TESTS=ON
run_or_dry cmake --build "$REPO_ROOT/build" -j"$(nproc)"

if [ "$DRY_RUN" -eq 0 ] && [ -d "$REPO_ROOT/lib" ]; then
    mkdir -p "$RUNTIME_ROOT/lib"
    cp -a "$REPO_ROOT"/lib/libkinectv2_sdk.so* "$RUNTIME_ROOT/lib/" 2>/dev/null || true
fi

# ---------------------------------------------------------------------------
# Step 7/8: Install editable Python package (`pykinectskel2` / `kinectv2_sdk`)
# ---------------------------------------------------------------------------
log "[7/8] Installing Python package (pykinectskel2) into $VENV_DIR"
if [ "$DRY_RUN" -eq 1 ]; then
    echo "[dry-run] create venv at $VENV_DIR and install -e $REPO_ROOT"
else
    if command -v uv >/dev/null 2>&1; then
        if [ ! -x "$VENV_DIR/bin/python" ]; then
            uv venv "$VENV_DIR"
        fi
        uv pip install --python "$VENV_DIR/bin/python" -e "$REPO_ROOT"
    else
        if [ ! -x "$VENV_DIR/bin/python" ]; then
            "$PYTHON_BIN" -m venv "$VENV_DIR"
        fi
        "$VENV_DIR/bin/pip" install -e "$REPO_ROOT"
    fi
fi

# ---------------------------------------------------------------------------
# Step 8/8: Verification suite (C++ tests, Python API, assets, offline parity)
# ---------------------------------------------------------------------------
if [ "$SKIP_VERIFY" -eq 0 ]; then
    log "[8/8] Running C++, Python API, and runtime assets verification tests"
    run_or_dry ctest --test-dir "$REPO_ROOT/build" --output-on-failure
    run_or_dry "$VENV_DIR/bin/python" "$REPO_ROOT/tests/test_python_api.py"
    if [ "$DRY_RUN" -eq 1 ]; then
        echo "[dry-run] KINECTV2_REQUIRE_REAL_ZIP=1 $VENV_DIR/bin/python $REPO_ROOT/tests/test_runtime_assets.py"
    else
        KINECTV2_REQUIRE_REAL_ZIP=1 KINECTV2_RUNTIME_ROOT="$RUNTIME_ROOT" \
            "$VENV_DIR/bin/python" "$REPO_ROOT/tests/test_runtime_assets.py"
    fi

    if [ "$NO_WINE_SETUP" -eq 0 ]; then
        log "[8/8] Running offline numerical parity check against Windows SDK ground truth"
        run_or_dry "$VENV_DIR/bin/python" "$REPO_ROOT/tests/verify_linux_parity.py" \
            --bundle "$BUNDLE_DIR" \
            --wineprefix "$WINEPREFIX_DIR" \
            --wine-binary "$WINE_BIN"
    fi
else
    log "[8/8] Skipping verification tests (--skip-verify)."
fi

log "Installation complete."
log "  Shared library : $REPO_ROOT/lib/libkinectv2_sdk.so"
log "  Runtime bundle : $BUNDLE_DIR"
log "  Python venv    : $VENV_DIR/bin/python"
log "  Visualizer     : ./scripts/launch_visualizer.sh"
log "  Assets CLI     : $VENV_DIR/bin/kinectv2-assets status"
