#!/usr/bin/env python3
"""
Cross-platform zero-dependency CLI for generating, verifying, and unpacking the
git-ignored proprietary Microsoft Kinect for Windows SDK v2.0_1409 runtime archive
(`dist/kinectv2_ms_runtime_v2.0_1409.zip`).

Works with bare Python 3.9+ (standard library only, no NumPy required) on both
Linux x86_64 and Windows x64:

  # Windows with Kinect SDK v2.0_1409 installed (auto-detects C:\\Windows\\System32\\Kinect):
  python scripts/pack_ms_runtime_zip.py

  # Linux or Windows directly from official KinectSDK-v2.0_1409-Setup.exe:
  python scripts/pack_ms_runtime_zip.py --from-installer /path/to/KinectSDK-v2.0_1409-Setup.exe

  # Linux or Windows downloading the official Microsoft installer automatically:
  python scripts/pack_ms_runtime_zip.py --download-installer

  # From an existing staged bundle directory:
  python scripts/pack_ms_runtime_zip.py --from-dir ./dist/kinectv2_linux_bundle

  # Verify an existing zip archive without unpacking:
  python scripts/pack_ms_runtime_zip.py --verify ./dist/kinectv2_ms_runtime_v2.0_1409.zip

  # Verify and unpack into a target bundle directory:
  python scripts/pack_ms_runtime_zip.py --unpack-to ./dist/kinectv2_linux_bundle
"""

from __future__ import annotations

import argparse
import importlib.util
import sys
import types
from pathlib import Path
from typing import Optional, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]


def _load_runtime_modules():
    """Load assets_contract and runtime_assets using stdlib only (bypassing numpy import)."""
    pkg_dir = REPO_ROOT / "python" / "kinectv2_sdk"
    if "kinectv2_sdk" not in sys.modules:
        pkg = types.ModuleType("kinectv2_sdk")
        pkg.__path__ = [str(pkg_dir)]
        sys.modules["kinectv2_sdk"] = pkg
    for mod_name in ("assets_contract", "runtime_assets"):
        full = f"kinectv2_sdk.{mod_name}"
        if full not in sys.modules:
            spec = importlib.util.spec_from_file_location(full, pkg_dir / f"{mod_name}.py")
            if spec is None or spec.loader is None:
                raise ImportError(f"Unable to load {full} from {pkg_dir}")
            mod = importlib.util.module_from_spec(spec)
            sys.modules[full] = mod
            spec.loader.exec_module(mod)
    return sys.modules["kinectv2_sdk.assets_contract"], sys.modules["kinectv2_sdk.runtime_assets"]


def main(argv: Optional[Sequence[str]] = None) -> int:
    ac, ra = _load_runtime_modules()

    default_out = REPO_ROOT / "dist" / ac.MS_RUNTIME_ZIP_NAME
    parser = argparse.ArgumentParser(
        description=(
            f"Generate, verify, or unpack {ac.MS_RUNTIME_ZIP_NAME} "
            "(Microsoft Kinect for Windows SDK v2.0_1409 proprietary runtime archive)."
        )
    )
    parser.add_argument(
        "--out",
        "-o",
        type=Path,
        default=default_out,
        help=f"Output zip path when packing (default: {default_out})",
    )
    parser.add_argument(
        "--from-dir",
        type=Path,
        default=None,
        help="Directory containing vvtechs.dll and Kinect v2 model files",
    )
    parser.add_argument(
        "--from-installer",
        type=Path,
        default=None,
        help=f"Path to official {ac.OFFICIAL_MS_SDK_INSTALLER_NAME} (extracts without GUI install)",
    )
    parser.add_argument(
        "--download-installer",
        action="store_true",
        help=f"Download official {ac.OFFICIAL_MS_SDK_INSTALLER_NAME} from Microsoft and extract",
    )
    parser.add_argument(
        "--crt-dir",
        type=Path,
        default=None,
        help="Optional directory containing x64 msvcr110.dll / msvcp110.dll",
    )
    parser.add_argument(
        "--verify",
        nargs="?",
        const="__DEFAULT__",
        default=None,
        help="Verify an existing zip archive instead of packing (defaults to --out or auto-detected zip)",
    )
    parser.add_argument(
        "--unpack-to",
        type=Path,
        default=None,
        help="Verify and unpack a zip archive into the given bundle directory",
    )
    parser.add_argument(
        "--zip",
        dest="input_zip",
        type=Path,
        default=None,
        help="Explicit input zip path for --unpack-to",
    )
    parser.add_argument(
        "--allow-unverified",
        action="store_true",
        help="Bypass reference SHA-256 check (PE64 and zip-safety checks are still enforced)",
    )
    parser.add_argument(
        "--skip-installer-verify",
        action="store_true",
        help="Skip official installer size/MD5 check when using --from-installer",
    )
    args = parser.parse_args(argv)

    try:
        if args.verify is not None:
            if args.verify == "__DEFAULT__":
                zp = args.out if args.out.is_file() else ra.find_assets_zip(repo_root=REPO_ROOT)
            else:
                zp = Path(args.verify)
            if zp is None:
                print(f"ERROR: Could not locate {ac.MS_RUNTIME_ZIP_NAME}.", file=sys.stderr)
                return 1
            vres = ra.verify_ms_runtime_zip(zp, allow_unverified=args.allow_unverified)
            print(f"VERIFIED: {vres.zip_path} ({len(vres.files)} files, sdk={vres.manifest['sdk_version']})")
            ra._print_records(vres.files)
            if vres.missing_optional:
                print(f"  Note: optional CRT DLLs omitted: {', '.join(vres.missing_optional)}")
            return 0

        if args.unpack_to is not None:
            zp = args.input_zip or (args.out if args.out.is_file() else ra.find_assets_zip(repo_root=REPO_ROOT))
            if zp is None:
                print(f"ERROR: Could not locate {ac.MS_RUNTIME_ZIP_NAME} to unpack.", file=sys.stderr)
                return 1
            vres = ra.unpack_ms_runtime_zip(zp, args.unpack_to, allow_unverified=args.allow_unverified)
            print(f"UNPACKED {len(vres.files)} files from {vres.zip_path} into {args.unpack_to.resolve()}")
            ra._print_records(vres.files)
            return 0

        installer = args.from_installer
        if args.download_installer and installer is None:
            cache_dir = ac.default_runtime_root() / "downloads"
            installer = ra.download_official_ms_installer(
                cache_dir / ac.OFFICIAL_MS_SDK_INSTALLER_NAME,
                verify=not args.skip_installer_verify,
            )

        res = ra.pack_ms_runtime_zip(
            args.out,
            source_dir=args.from_dir,
            installer_exe=installer,
            crt_dir=args.crt_dir,
            repo_root=REPO_ROOT,
            allow_unverified=args.allow_unverified,
            verify_installer=not args.skip_installer_verify,
        )
        zip_size_mb = res.zip_path.stat().st_size / (1024 * 1024)
        print(
            f"PACKED {len(res.files)} files into {res.zip_path} "
            f"({zip_size_mb:.2f} MiB, source={res.source_kind}: {res.source_path})"
        )
        ra._print_records(res.files)
        return 0
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
