"""
Contract specification for `pykinectskel2` self-contained runtime packaging and
the git-ignored proprietary Microsoft Kinect for Windows SDK v2.0_1409 zip archive.

Owned by `sdk-designer` as the single source of truth shared across:
  - `python/kinectv2_sdk/runtime_assets.py` (zip packer, verifier, installer extractor, auto-unpacker)
  - `scripts/pack_ms_runtime_zip.py` (standalone zero-dependency CLI wrapper)
  - `install.sh` / `scripts/build_windows_sdk.py` (one-command Linux & Windows repository installers)
  - `tests/test_runtime_assets.py` (contract and tamper-rejection verification suite)
"""

from __future__ import annotations

import os
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

MS_RUNTIME_ZIP_NAME = "kinectv2_ms_runtime_v2.0_1409.zip"
MANIFEST_FILENAME = "manifest.json"
MANIFEST_SCHEMA_VERSION = 1
SDK_VERSION_TAG = "2.0_1409"
ARCHIVE_KIND = "kinectv2_ms_proprietary_runtime"

ENV_ASSETS_ZIP = "KINECTV2_ASSETS_ZIP"
ENV_RUNTIME_ROOT = "KINECTV2_RUNTIME_ROOT"

OFFICIAL_MS_SDK_INSTALLER_NAME = "KinectSDK-v2.0_1409-Setup.exe"
OFFICIAL_MS_SDK_DOWNLOAD_PAGE = "https://www.microsoft.com/en-us/download/details.aspx?id=44561"
OFFICIAL_MS_SDK_DIRECT_URL = (
    "https://download.microsoft.com/download/f/2/d/"
    "f2d1012e-3bc6-49c5-b8b3-5acff58af7b8/KinectSDK-v2.0_1409-Setup.exe"
)
OFFICIAL_MS_SDK_SIZE_BYTES = 289212808
OFFICIAL_MS_SDK_MD5 = "09a95ea4bdb9a619828e6d13ac486962"

DEFAULT_DXVK_VERSION = "2.5.3"
DEFAULT_DXVK_TARBALL_URL = (
    f"https://github.com/doitsujin/dxvk/releases/download/v{DEFAULT_DXVK_VERSION}/"
    f"dxvk-{DEFAULT_DXVK_VERSION}.tar.gz"
)

PE_IMAGE_FILE_MACHINE_I386 = 0x014C
PE_IMAGE_FILE_MACHINE_AMD64 = 0x8664


@dataclass(frozen=True)
class AssetSpec:
    """Immutable contract entry for a single proprietary Microsoft runtime file."""

    name: str
    required: bool
    reference_size: int
    reference_sha256: str
    is_pe64_dll: bool
    strict_hash_by_default: bool
    accepted_variants: Tuple[Tuple[int, str], ...] = ()

    def all_reference_variants(self) -> Tuple[Tuple[int, str], ...]:
        primary = ((self.reference_size, self.reference_sha256.lower()),)
        extras = tuple(
            (sz, sha.lower())
            for sz, sha in self.accepted_variants
            if (sz, sha.lower()) != primary[0]
        )
        return primary + extras

    def matches_reference(self, size: int, sha256_hex: str) -> bool:
        digest = sha256_hex.lower()
        return any(size == sz and digest == sha for sz, sha in self.all_reference_variants())


MS_RUNTIME_ASSET_SPECS: Tuple[AssetSpec, ...] = (
    AssetSpec(
        name="vvtechs.dll",
        required=True,
        reference_size=1935744,
        reference_sha256="3825b0a5264fc5767245bb6fb63f1d8d81bb918de7043b5c670b71e1c9753657",
        is_pe64_dll=True,
        strict_hash_by_default=True,
        accepted_variants=(
            # Windows Update Kinect Runtime v2.2.1811 / v2.2.1905 (x64)
            (1935744, "3825b0a5264fc5767245bb6fb63f1d8d81bb918de7043b5c670b71e1c9753657"),
            # Official KinectSDK-v2.0_1409-Setup.exe payload (v2.0.1410.19000, x64)
            (1937392, "76206b59c1c6d77c3f123c6ddeb1560ee7976fb3d2fa32a9cb1bd1f780d1f912"),
        ),
    ),
    AssetSpec(
        name="exemplardb.xmplr",
        required=True,
        reference_size=36700552,
        reference_sha256="7f16906d72c98bf62a1c214ace67cf2094d145ef4b52c5da2da428e7d3289d25",
        is_pe64_dll=False,
        strict_hash_by_default=True,
    ),
    AssetSpec(
        name="FernsModel.bin",
        required=True,
        reference_size=932064,
        reference_sha256="28fa27b2ced75a01d6a8b860a464f5720e96f50ff792169a34092bae9c9bf1f1",
        is_pe64_dll=False,
        strict_hash_by_default=True,
    ),
    AssetSpec(
        name="HeadPosition.mshdf",
        required=True,
        reference_size=262352,
        reference_sha256="fd86285cb779c76e307c2f05a654810fe462a48c6f5544d1249fbc82c87131b0",
        is_pe64_dll=False,
        strict_hash_by_default=True,
    ),
    AssetSpec(
        name="LSVMGripReleaseRight.gbd",
        required=True,
        reference_size=7492,
        reference_sha256="a0c1481d2c742b7f062d2bed6f75efb0dde0fed1df5cf52d1721ac5055b14e6c",
        is_pe64_dll=False,
        strict_hash_by_default=True,
    ),
    AssetSpec(
        name="msvcr110.dll",
        required=False,
        reference_size=849360,
        reference_sha256="ae996edb9b050677c4f82d56092efdc75f0addc97a14e2c46753e2db3f6bd732",
        is_pe64_dll=True,
        strict_hash_by_default=False,
    ),
    AssetSpec(
        name="msvcp110.dll",
        required=False,
        reference_size=661456,
        reference_sha256="27f394ae01d12f851f1dee3632dee3c5afa1d267f7a96321d35fd43105b035ad",
        is_pe64_dll=True,
        strict_hash_by_default=False,
    ),
)

ASSET_SPEC_BY_NAME: Dict[str, AssetSpec] = {spec.name: spec for spec in MS_RUNTIME_ASSET_SPECS}
ASSET_SPEC_BY_LOWER_NAME: Dict[str, AssetSpec] = {spec.name.lower(): spec for spec in MS_RUNTIME_ASSET_SPECS}
REFERENCE_SHA256_TO_SPEC: Dict[str, AssetSpec] = {
    sha: spec
    for spec in MS_RUNTIME_ASSET_SPECS
    for _, sha in spec.all_reference_variants()
}
REFERENCE_SIZES: Tuple[int, ...] = tuple(
    sorted({sz for spec in MS_RUNTIME_ASSET_SPECS for sz, _ in spec.all_reference_variants()})
)

REQUIRED_KINECT_ASSET_NAMES: Tuple[str, ...] = tuple(
    spec.name for spec in MS_RUNTIME_ASSET_SPECS if spec.required
)
OPTIONAL_CRT_ASSET_NAMES: Tuple[str, ...] = tuple(
    spec.name for spec in MS_RUNTIME_ASSET_SPECS if not spec.required
)


def default_runtime_root() -> Path:
    """Returns the user-level Kinect v2 runtime root directory for the active OS."""
    env_rt = os.environ.get(ENV_RUNTIME_ROOT)
    if env_rt:
        return Path(env_rt).expanduser().resolve()
    if sys.platform == "win32":
        local_appdata = os.environ.get("LOCALAPPDATA")
        if local_appdata:
            return (Path(local_appdata) / "kinectv2-runtime").resolve()
    return (Path.home() / ".local" / "share" / "kinectv2-runtime").resolve()


def default_bundle_subdir_name(platform: Optional[str] = None) -> str:
    """Returns `kinectv2_windows_bundle` on win32 and `kinectv2_linux_bundle` on POSIX."""
    plat = sys.platform if platform is None else platform
    return "kinectv2_windows_bundle" if plat == "win32" else "kinectv2_linux_bundle"


def candidate_assets_zip_paths(
    repo_root: Optional[os.PathLike | str] = None,
    explicit_zip: Optional[os.PathLike | str] = None,
    runtime_root: Optional[os.PathLike | str] = None,
) -> List[Path]:
    """Ordered candidate locations searched for `kinectv2_ms_runtime_v2.0_1409.zip`."""
    out: List[Path] = []
    if explicit_zip is not None:
        out.append(Path(explicit_zip).expanduser())
    env_zip = os.environ.get(ENV_ASSETS_ZIP)
    if env_zip:
        out.append(Path(env_zip).expanduser())

    if repo_root is not None:
        rroot = Path(repo_root).expanduser()
        out.append(rroot / "dist" / MS_RUNTIME_ZIP_NAME)
        out.append(rroot / MS_RUNTIME_ZIP_NAME)

    cwd = Path.cwd()
    out.append(cwd / "dist" / MS_RUNTIME_ZIP_NAME)
    out.append(cwd / MS_RUNTIME_ZIP_NAME)

    rt = Path(runtime_root).expanduser() if runtime_root is not None else default_runtime_root()
    out.append(rt / MS_RUNTIME_ZIP_NAME)
    out.append(rt / "dist" / MS_RUNTIME_ZIP_NAME)

    deduped: List[Path] = []
    seen = set()
    for p in out:
        key = os.path.normcase(str(p.absolute()))
        if key not in seen:
            seen.add(key)
            deduped.append(p)
    return deduped


def inspect_pe_machine_bytes(header_bytes: bytes) -> Optional[int]:
    """Parses the COFF `Machine` uint16 field from a PE header prefix, or returns None if not PE."""
    if len(header_bytes) < 0x40 or header_bytes[:2] != b"MZ":
        return None
    (pe_off,) = struct.unpack_from("<I", header_bytes, 0x3C)
    if pe_off < 0x40 or pe_off + 6 > len(header_bytes):
        return None
    if header_bytes[pe_off : pe_off + 4] != b"PE\x00\x00":
        return None
    (machine,) = struct.unpack_from("<H", header_bytes, pe_off + 4)
    return int(machine)


def inspect_pe_machine(path: os.PathLike | str) -> Optional[int]:
    """Reads up to 4 KB from `path` and returns its PE COFF `Machine` code (0x8664 for x86_64)."""
    p = Path(path)
    if not p.is_file():
        return None
    with p.open("rb") as fp:
        head = fp.read(4096)
    return inspect_pe_machine_bytes(head)


def is_pe64_file(path: os.PathLike | str) -> bool:
    """Returns True iff `path` is a valid 64-bit x86_64 Windows PE binary (`Machine == 0x8664`)."""
    return inspect_pe_machine(path) == PE_IMAGE_FILE_MACHINE_AMD64
