#!/usr/bin/env python3
"""
Stages a self-contained Kinect v2 3D Body Tracking runtime folder (`vvtechs_worker.exe`,
`k4wcll.dll`, and Microsoft Kinect SDK v2.0_1409 proprietary runtime files).

Supports both Windows (reading `C:\\Windows\\System32\\Kinect`) and Linux/Windows
(auto-unpacking verified `dist/kinectv2_ms_runtime_v2.0_1409.zip` or extracting
directly from `KinectSDK-v2.0_1409-Setup.exe`).

Examples:
    python scripts/stage_linux_bundle.py --out ./dist/kinectv2_linux_bundle
    python scripts/stage_linux_bundle.py --assets-zip ./dist/kinectv2_ms_runtime_v2.0_1409.zip
    python scripts/stage_linux_bundle.py --from-installer ./KinectSDK-v2.0_1409-Setup.exe --pack-zip
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import shutil
import sys
import types
from pathlib import Path
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
KINECT_SYS_DIR = Path(r"C:\Windows\System32\Kinect")
SYS32_DIR = Path(r"C:\Windows\System32")


def _load_runtime_modules():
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


_AC, _RA = _load_runtime_modules()

REQUIRED_KINECT_FILES = list(_AC.REQUIRED_KINECT_ASSET_NAMES)
OPTIONAL_CRT_FILES = list(_AC.OPTIONAL_CRT_ASSET_NAMES)


def sha256_file(path: Path) -> str:
    return _RA.sha256_file(path)


def _copy_if_distinct(src: Path, dst: Path) -> None:
    if src.resolve() != dst.resolve():
        shutil.copy2(src, dst)


def _resolve_worker_pair(repo_root: Path, out_dir: Path, worker_dir: Optional[Path]) -> tuple[Path, Path]:
    search_dirs = []
    if worker_dir is not None:
        search_dirs.append(worker_dir.expanduser().resolve())
    search_dirs.extend(
        [
            repo_root / "bin",
            out_dir,
            _AC.default_runtime_root() / "bin",
            _AC.default_runtime_root() / "dist" / "kinectv2_linux_bundle",
            _AC.default_runtime_root() / "dist" / "kinectv2_windows_bundle",
        ]
    )
    for cand in search_dirs:
        w = cand / "vvtechs_worker.exe"
        k = cand / "k4wcll.dll"
        if w.is_file() and k.is_file():
            return w, k
    raise FileNotFoundError(
        "Could not locate compiled vvtechs_worker.exe and k4wcll.dll. "
        "Compile them first (via ./install.sh, scripts/build_windows_sdk.py, or scripts/build_worker_msvc.bat)."
    )


def stage_bundle(
    repo_root: Path,
    out_dir: Path,
    *,
    assets_zip: Optional[Path] = None,
    from_dir: Optional[Path] = None,
    from_installer: Optional[Path] = None,
    worker_dir: Optional[Path] = None,
    allow_unverified: bool = False,
    pack_zip: bool = False,
) -> dict:
    out_dir = out_dir.expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    worker_exe, k4wcll_dll = _resolve_worker_pair(repo_root, out_dir, worker_dir)
    manifest = {"files": {}}

    for src in (worker_exe, k4wcll_dll):
        dst = out_dir / src.name
        _copy_if_distinct(src, dst)
        manifest["files"][dst.name] = {"size": dst.stat().st_size, "sha256": sha256_file(dst)}

    if assets_zip is not None:
        _RA.unpack_ms_runtime_zip(assets_zip, out_dir, allow_unverified=allow_unverified)
    elif from_installer is not None:
        _RA.extract_assets_from_installer(
            from_installer,
            out_dir,
            verify_installer=not allow_unverified,
            allow_unverified=allow_unverified,
        )
    elif from_dir is not None:
        found, _, _ = _RA.locate_source_assets(source_dir=from_dir, repo_root=repo_root)
        for spec in _AC.MS_RUNTIME_ASSET_SPECS:
            if spec.name in found:
                _RA.validate_asset_file(found[spec.name], spec, allow_unverified=allow_unverified)
                _copy_if_distinct(found[spec.name], out_dir / spec.name)
            elif spec.required:
                raise FileNotFoundError(f"Missing required Kinect v2 runtime file {spec.name} in {from_dir}")
    else:
        found_zip = _RA.find_assets_zip(repo_root=repo_root)
        if found_zip is not None:
            _RA.unpack_ms_runtime_zip(found_zip, out_dir, allow_unverified=allow_unverified)
        elif sys.platform == "win32" and KINECT_SYS_DIR.is_dir():
            found, _, _ = _RA.locate_source_assets(
                source_dir=KINECT_SYS_DIR,
                crt_dir=SYS32_DIR,
                repo_root=repo_root,
            )
            for spec in _AC.MS_RUNTIME_ASSET_SPECS:
                if spec.name in found:
                    _RA.validate_asset_file(found[spec.name], spec, allow_unverified=allow_unverified)
                    _copy_if_distinct(found[spec.name], out_dir / spec.name)
                elif spec.required:
                    raise FileNotFoundError(f"Missing required Kinect v2 runtime file: {KINECT_SYS_DIR / spec.name}")
        elif _RA.bundle_has_ms_assets(out_dir, verify_hashes=True, allow_unverified=allow_unverified):
            pass
        else:
            raise FileNotFoundError(
                f"Could not locate Microsoft Kinect v2 runtime files or {_AC.MS_RUNTIME_ZIP_NAME}. "
                "Pass --assets-zip, --from-installer, or --from-dir."
            )

    for spec in _AC.MS_RUNTIME_ASSET_SPECS:
        dst = out_dir / spec.name
        if dst.is_file():
            rec = _RA.validate_asset_file(dst, spec, allow_unverified=allow_unverified)
            manifest["files"][dst.name] = {"size": rec.size, "sha256": rec.sha256}
        elif spec.required:
            raise FileNotFoundError(f"Missing required Kinect v2 runtime file after staging: {dst}")

    if pack_zip:
        zip_out = repo_root / "dist" / _AC.MS_RUNTIME_ZIP_NAME
        _RA.pack_ms_runtime_zip(zip_out, source_dir=out_dir, allow_unverified=allow_unverified)

    manifest_path = out_dir / "bundle_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage Kinect v2 runtime bundle (Linux/Windows)")
    parser.add_argument(
        "--out",
        type=Path,
        default=REPO_ROOT / "dist" / "kinectv2_linux_bundle",
        help="Output bundle directory",
    )
    parser.add_argument("--assets-zip", type=Path, default=None, help=f"Path to {_AC.MS_RUNTIME_ZIP_NAME}")
    parser.add_argument("--from-dir", type=Path, default=None, help="Directory containing vvtechs.dll and model files")
    parser.add_argument("--from-installer", type=Path, default=None, help="Path to KinectSDK-v2.0_1409-Setup.exe")
    parser.add_argument("--worker-dir", type=Path, default=None, help="Directory containing compiled vvtechs_worker.exe and k4wcll.dll")
    parser.add_argument("--pack-zip", action="store_true", help=f"Also write dist/{_AC.MS_RUNTIME_ZIP_NAME}")
    parser.add_argument("--allow-unverified", action="store_true", help="Allow non-reference hashes (PE64 still enforced)")
    args = parser.parse_args()

    manifest = stage_bundle(
        REPO_ROOT,
        args.out,
        assets_zip=args.assets_zip,
        from_dir=args.from_dir,
        from_installer=args.from_installer,
        worker_dir=args.worker_dir,
        allow_unverified=args.allow_unverified,
        pack_zip=args.pack_zip,
    )
    print(f"Staged {len(manifest['files'])} files into {args.out.resolve()}")
    for name, info in manifest["files"].items():
        print(f"  {name:28s} {info['size']:10d} bytes  sha256={info['sha256'][:16]}...")


if __name__ == "__main__":
    main()
