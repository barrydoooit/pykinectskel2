"""
Self-contained runtime asset manager for `pykinectskel2`.

Handles packing, cryptographic and PE64 integrity verification, official Microsoft
Kinect SDK v2.0_1409 installer extraction (cross-platform), and atomic auto-unpacking
of the git-ignored proprietary runtime archive `kinectv2_ms_runtime_v2.0_1409.zip`.

Zero third-party dependencies (standard library only) so standalone scripts such as
`scripts/pack_ms_runtime_zip.py` work in any Python 3.9+ environment.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import posixpath
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .assets_contract import (
    ARCHIVE_KIND,
    ASSET_SPEC_BY_LOWER_NAME,
    ASSET_SPEC_BY_NAME,
    ENV_ASSETS_ZIP,
    MANIFEST_FILENAME,
    MANIFEST_SCHEMA_VERSION,
    MS_RUNTIME_ASSET_SPECS,
    MS_RUNTIME_ZIP_NAME,
    OFFICIAL_MS_SDK_DIRECT_URL,
    OFFICIAL_MS_SDK_DOWNLOAD_PAGE,
    OFFICIAL_MS_SDK_INSTALLER_NAME,
    OFFICIAL_MS_SDK_MD5,
    OFFICIAL_MS_SDK_SIZE_BYTES,
    OPTIONAL_CRT_ASSET_NAMES,
    PE_IMAGE_FILE_MACHINE_AMD64,
    PE_IMAGE_FILE_MACHINE_I386,
    REFERENCE_SHA256_TO_SPEC,
    REFERENCE_SIZES,
    REQUIRED_KINECT_ASSET_NAMES,
    SDK_VERSION_TAG,
    AssetSpec,
    candidate_assets_zip_paths,
    default_bundle_subdir_name,
    default_runtime_root,
    inspect_pe_machine,
    inspect_pe_machine_bytes,
    is_pe64_file,
)

BUNDLE_MS_MANIFEST_FILENAME = "ms_runtime_manifest.json"
_DETERMINISTIC_ZIP_DATE = (2020, 1, 1, 0, 0, 0)
_HASH_CHUNK_BYTES = 1024 * 1024
_EXTRACTION_MAX_DEPTH = 5
_CONTAINER_EXTENSIONS = {".exe", ".msi", ".cab", ".zip"}


class RuntimeAssetError(RuntimeError):
    """Base error for Kinect v2 proprietary runtime asset operations."""


class AssetVerificationError(RuntimeAssetError):
    """Raised when an asset file or runtime zip fails integrity or safety checks."""


class InstallerExtractionError(RuntimeAssetError):
    """Raised when extracting proprietary assets from KinectSDK-v2.0_1409-Setup.exe fails."""


@dataclass(frozen=True)
class AssetFileRecord:
    name: str
    size: int
    sha256: str
    required: bool
    is_pe64: bool
    matches_reference: bool


@dataclass(frozen=True)
class PackResult:
    zip_path: Path
    source_kind: str
    source_path: Path
    manifest: dict
    files: Dict[str, AssetFileRecord]


@dataclass(frozen=True)
class VerifyResult:
    zip_path: Path
    manifest: dict
    files: Dict[str, AssetFileRecord]
    missing_optional: List[str]


@dataclass(frozen=True)
class EnsureResult:
    bundle_dir: Path
    source_zip: Optional[Path]
    unpacked: bool
    files_present: List[str]


def sha256_file(path: os.PathLike | str) -> str:
    h = hashlib.sha256()
    with Path(path).open("rb") as fp:
        for chunk in iter(lambda: fp.read(_HASH_CHUNK_BYTES), b""):
            h.update(chunk)
    return h.hexdigest()


def md5_file(path: os.PathLike | str) -> str:
    h = hashlib.md5()
    with Path(path).open("rb") as fp:
        for chunk in iter(lambda: fp.read(_HASH_CHUNK_BYTES), b""):
            h.update(chunk)
    return h.hexdigest()


def _format_machine(machine: Optional[int]) -> str:
    if machine is None:
        return "non-PE"
    if machine == PE_IMAGE_FILE_MACHINE_AMD64:
        return "0x8664 (x86_64 PE64)"
    if machine == PE_IMAGE_FILE_MACHINE_I386:
        return "0x014C (x86 32-bit PE32)"
    return f"0x{machine:04X}"


def _validate_zip_member_name(name: str) -> str:
    if not name or "\x00" in name:
        raise AssetVerificationError(f"Invalid archive member name: {name!r}")
    if "\\" in name:
        raise AssetVerificationError(f"Backslash path separator rejected in archive member: {name!r}")
    if name.startswith("/") or name.endswith("/"):
        raise AssetVerificationError(f"Absolute or directory entry rejected in archive member: {name!r}")
    if len(name) >= 2 and name[1] == ":":
        raise AssetVerificationError(f"Drive-prefixed path rejected in archive member: {name!r}")
    parts = name.split("/")
    if any(part in ("", ".", "..") for part in parts):
        raise AssetVerificationError(f"Path traversal component rejected in archive member: {name!r}")
    norm = posixpath.normpath(name)
    if norm != name or "/" in norm:
        raise AssetVerificationError(
            f"Only flat root-level archive members are allowed; rejected: {name!r}"
        )
    return norm


def _is_zip_symlink(info: zipfile.ZipInfo) -> bool:
    mode = (info.external_attr >> 16) & 0xFFFF
    return stat.S_ISLNK(mode)


def validate_asset_file(
    path: os.PathLike | str,
    spec: AssetSpec,
    *,
    allow_unverified: bool = False,
) -> AssetFileRecord:
    p = Path(path)
    if not p.is_file():
        raise AssetVerificationError(f"Asset file not found: {p}")

    size = p.stat().st_size
    digest = sha256_file(p)
    is_pe64 = False
    if spec.is_pe64_dll:
        machine = inspect_pe_machine(p)
        if machine != PE_IMAGE_FILE_MACHINE_AMD64:
            hint = ""
            if machine == PE_IMAGE_FILE_MACHINE_I386:
                hint = (
                    " (32-bit DLL detected; copy the 64-bit binary from "
                    r"C:\Windows\System32\Kinect or C:\Windows\System32 instead of SysWOW64)"
                )
            raise AssetVerificationError(
                f"{spec.name} at {p} is not a valid 64-bit x86_64 PE64 DLL: "
                f"detected {_format_machine(machine)}{hint}"
            )
        is_pe64 = True

    matches_reference = spec.matches_reference(size, digest)
    if spec.strict_hash_by_default and not allow_unverified and not matches_reference:
        expected_desc = " or ".join(
            f"(size={sz}, sha256={sha})" for sz, sha in spec.all_reference_variants()
        )
        raise AssetVerificationError(
            f"Integrity mismatch for {spec.name} ({p}): "
            f"got size={size} sha256={digest}, "
            f"expected {expected_desc} "
            f"(pass allow_unverified=True only if intentionally testing a non-reference build)"
        )

    return AssetFileRecord(
        name=spec.name,
        size=size,
        sha256=digest,
        required=spec.required,
        is_pe64=is_pe64,
        matches_reference=matches_reference,
    )


def _find_in_directory_case_insensitive(directory: Path, filename: str) -> Optional[Path]:
    direct = directory / filename
    if direct.is_file():
        return direct
    if not directory.is_dir():
        return None
    target_lower = filename.lower()
    for entry in directory.iterdir():
        if entry.is_file() and entry.name.lower() == target_lower:
            return entry
    return None


def _scan_tree_for_assets(search_root: Path) -> Dict[str, Path]:
    """
    Recursively locates Microsoft Kinect v2 runtime files inside an arbitrary
    directory or unpacked installer tree.

    Matching priority per AssetSpec:
      1. Exact reference SHA-256 match (recovers MSI-mangled filenames reliably).
      2. Case-insensitive canonical filename match (filtered by PE64 for DLLs).
    """
    exact_matches: Dict[str, Path] = {}
    name_matches: Dict[str, Path] = {}

    if not search_root.is_dir():
        return {}

    ref_sizes = set(REFERENCE_SIZES)
    for root, _, filenames in os.walk(search_root):
        root_p = Path(root)
        for fname in sorted(filenames):
            fpath = root_p / fname
            if fpath.is_symlink() or not fpath.is_file():
                continue
            try:
                fsize = fpath.stat().st_size
            except OSError:
                continue

            if fsize in ref_sizes:
                try:
                    digest = sha256_file(fpath)
                except OSError:
                    digest = ""
                spec_by_hash = REFERENCE_SHA256_TO_SPEC.get(digest)
                if spec_by_hash is not None and spec_by_hash.name not in exact_matches:
                    if not spec_by_hash.is_pe64_dll or is_pe64_file(fpath):
                        exact_matches[spec_by_hash.name] = fpath
                        continue

            fname_lower = fname.lower()
            spec_by_name = ASSET_SPEC_BY_LOWER_NAME.get(fname_lower)
            if spec_by_name is None and "x86" not in fname_lower:
                for cand_lower, cand_spec in ASSET_SPEC_BY_LOWER_NAME.items():
                    if fname_lower.endswith(f"_{cand_lower}"):
                        spec_by_name = cand_spec
                        break
            if spec_by_name is not None and spec_by_name.name not in exact_matches:
                if spec_by_name.is_pe64_dll and not is_pe64_file(fpath):
                    continue
                if spec_by_name.name not in name_matches:
                    name_matches[spec_by_name.name] = fpath

    found: Dict[str, Path] = {}
    for spec in MS_RUNTIME_ASSET_SPECS:
        if spec.name in exact_matches:
            found[spec.name] = exact_matches[spec.name]
        elif spec.name in name_matches:
            found[spec.name] = name_matches[spec.name]
    return found


def locate_source_assets(
    source_dir: Optional[os.PathLike | str] = None,
    *,
    crt_dir: Optional[os.PathLike | str] = None,
    repo_root: Optional[os.PathLike | str] = None,
    runtime_root: Optional[os.PathLike | str] = None,
) -> Tuple[Dict[str, Path], str, Path]:
    """Locate the 5 required Kinect v2 files and optional x64 CRT DLLs from local directories."""
    if source_dir is not None:
        src = Path(source_dir).expanduser().resolve()
        if not src.is_dir():
            raise FileNotFoundError(f"Asset source directory does not exist: {src}")
        found: Dict[str, Path] = {}
        for spec in MS_RUNTIME_ASSET_SPECS:
            cand = _find_in_directory_case_insensitive(src, spec.name)
            if cand is not None:
                if not spec.is_pe64_dll or is_pe64_file(cand):
                    found[spec.name] = cand
        if any(name not in found for name in REQUIRED_KINECT_ASSET_NAMES):
            scanned = _scan_tree_for_assets(src)
            for k, v in scanned.items():
                found.setdefault(k, v)
        _supplement_crt_files(found, crt_dir=crt_dir)
        return found, "directory", src

    candidates: List[Tuple[str, Path]] = []
    if sys.platform == "win32":
        candidates.append(("windows_sdk", Path(r"C:\Windows\System32\Kinect")))

    rroot = Path(repo_root).expanduser().resolve() if repo_root is not None else _guess_repo_root()
    rt_root = (
        Path(runtime_root).expanduser().resolve()
        if runtime_root is not None
        else default_runtime_root()
    )
    if rroot is not None:
        candidates.append(("directory", rroot / "dist" / "kinectv2_windows_bundle"))
        candidates.append(("directory", rroot / "dist" / "kinectv2_linux_bundle"))
    candidates.append(("directory", rt_root / "dist" / "kinectv2_windows_bundle"))
    candidates.append(("directory", rt_root / "dist" / "kinectv2_linux_bundle"))

    for kind, cand_dir in candidates:
        if not cand_dir.is_dir():
            continue
        found = {}
        for spec in MS_RUNTIME_ASSET_SPECS:
            hit = _find_in_directory_case_insensitive(cand_dir, spec.name)
            if hit is not None and (not spec.is_pe64_dll or is_pe64_file(hit)):
                found[spec.name] = hit
        if all(name in found for name in REQUIRED_KINECT_ASSET_NAMES):
            _supplement_crt_files(found, crt_dir=crt_dir)
            return found, kind, cand_dir.resolve()

    searched = ", ".join(str(p) for _, p in candidates)
    raise FileNotFoundError(
        "Could not auto-locate Microsoft Kinect v2 SDK v2.0_1409 runtime files "
        f"(searched: {searched}). Pass --from-dir, --from-installer, or --download-installer."
    )


def _supplement_crt_files(
    found: Dict[str, Path],
    *,
    crt_dir: Optional[os.PathLike | str] = None,
) -> None:
    search_dirs: List[Path] = []
    if crt_dir is not None:
        search_dirs.append(Path(crt_dir).expanduser().resolve())
    if sys.platform == "win32":
        search_dirs.append(Path(r"C:\Windows\System32"))
    for name in OPTIONAL_CRT_ASSET_NAMES:
        if name in found:
            continue
        for sdir in search_dirs:
            hit = _find_in_directory_case_insensitive(sdir, name)
            if hit is not None and is_pe64_file(hit):
                found[name] = hit
                break


def _guess_repo_root() -> Optional[Path]:
    cand = Path(__file__).resolve().parents[2]
    if (cand / "pyproject.toml").is_file() or (cand / "CMakeLists.txt").is_file():
        return cand
    return None


def download_official_ms_installer(
    dest_path: os.PathLike | str,
    *,
    url: str = OFFICIAL_MS_SDK_DIRECT_URL,
    verify: bool = True,
) -> Path:
    """Download the official Microsoft KinectSDK-v2.0_1409-Setup.exe atomically."""
    dst = Path(dest_path).expanduser().resolve()
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.is_file():
        if not verify:
            return dst
        if dst.stat().st_size == OFFICIAL_MS_SDK_SIZE_BYTES and md5_file(dst) == OFFICIAL_MS_SDK_MD5:
            return dst

    tmp = dst.with_suffix(dst.suffix + ".part")
    try:
        req = urllib.request.Request(
            url,
            headers={"User-Agent": "pykinectskel2-runtime-assets/1.1"},
        )
        with urllib.request.urlopen(req, timeout=120) as resp, tmp.open("wb") as out_fp:
            total = int(resp.headers.get("Content-Length") or 0)
            written = 0
            last_pct = -1
            while True:
                chunk = resp.read(_HASH_CHUNK_BYTES)
                if not chunk:
                    break
                out_fp.write(chunk)
                written += len(chunk)
                if total > 0:
                    pct = int((written * 100) / total)
                    if pct >= last_pct + 10 or pct == 100:
                        last_pct = pct
                        print(
                            f"  Downloading {OFFICIAL_MS_SDK_INSTALLER_NAME}: "
                            f"{written / (1024 * 1024):.1f} / {total / (1024 * 1024):.1f} MiB ({pct}%)",
                            file=sys.stderr,
                        )
        os.replace(tmp, dst)
    except Exception as exc:
        if tmp.exists():
            try:
                tmp.unlink()
            except OSError:
                pass
        raise InstallerExtractionError(
            f"Failed to download {OFFICIAL_MS_SDK_INSTALLER_NAME} from {url}: {exc}\n"
            f"Download manually from: {OFFICIAL_MS_SDK_DOWNLOAD_PAGE}"
        ) from exc

    if verify:
        _verify_official_installer(dst)
    return dst


def _verify_official_installer(installer_path: Path) -> None:
    size = installer_path.stat().st_size
    if size != OFFICIAL_MS_SDK_SIZE_BYTES:
        raise InstallerExtractionError(
            f"Installer size mismatch for {installer_path}: got {size} bytes, "
            f"expected {OFFICIAL_MS_SDK_SIZE_BYTES} bytes ({OFFICIAL_MS_SDK_INSTALLER_NAME})"
        )
    digest = md5_file(installer_path)
    if digest != OFFICIAL_MS_SDK_MD5:
        raise InstallerExtractionError(
            f"Installer MD5 mismatch for {installer_path}: got {digest}, "
            f"expected {OFFICIAL_MS_SDK_MD5}"
        )


def _find_extractor_tools() -> Dict[str, Optional[str]]:
    seven_z = shutil.which("7z") or shutil.which("7zz") or shutil.which("7za")
    if seven_z is None and sys.platform == "win32":
        for prog in (
            Path(r"C:\Program Files\7-Zip\7z.exe"),
            Path(r"C:\Program Files (x86)\7-Zip\7z.exe"),
        ):
            if prog.is_file():
                seven_z = str(prog)
                break
    return {
        "7z": seven_z,
        "cabextract": shutil.which("cabextract"),
        "msiextract": shutil.which("msiextract"),
        "msiexec": shutil.which("msiexec") if sys.platform == "win32" else None,
        "expand": shutil.which("expand") if sys.platform == "win32" else None,
    }


def _carve_embedded_mscf_cabinets(pe_path: Path, out_dir: Path) -> List[Path]:
    """
    Carve embedded Microsoft Cabinet (`MSCF`) streams out of a WiX Burn `.exe`
    installer using pure Python stdlib so nested payloads can be unpacked even
    without `cabextract` (e.g. via `7z` on Linux or built-in `expand.exe` on Windows).
    """
    try:
        total_size = pe_path.stat().st_size
    except OSError:
        return []
    if total_size < 64:
        return []

    magic = b"MSCF\x00\x00\x00\x00"
    scan_chunk = 4 * 1024 * 1024
    overlap = 64
    offsets: List[Tuple[int, int]] = []

    with pe_path.open("rb") as fp:
        pos = 0
        next_min_offset = 0
        while pos < total_size:
            fp.seek(pos)
            buf = fp.read(scan_chunk + overlap)
            if not buf:
                break
            local = 0
            while True:
                idx = buf.find(magic, local)
                if idx < 0 or (idx >= scan_chunk and pos + scan_chunk < total_size):
                    break
                abs_off = pos + idx
                if abs_off >= next_min_offset and abs_off + 36 <= total_size:
                    hdr = buf[idx : idx + 36]
                    if len(hdr) < 36:
                        cur = fp.tell()
                        fp.seek(abs_off)
                        hdr = fp.read(36)
                        fp.seek(cur)
                    if len(hdr) == 36:
                        cb_cab, r1, _, r2, ver_min, ver_maj = struct.unpack_from("<IIIIBB", hdr, 8)
                        if (
                            ver_maj == 1
                            and ver_min == 3
                            and r1 == 0
                            and r2 == 0
                            and 64 < cb_cab <= total_size - abs_off
                        ):
                            offsets.append((abs_off, cb_cab))
                            next_min_offset = abs_off + cb_cab
                local = idx + 4
            pos += scan_chunk

        if not offsets:
            return []

        carved_dir = out_dir / "_burn_cabs"
        carved_dir.mkdir(parents=True, exist_ok=True)
        carved: List[Path] = []
        for idx, (off, sz) in enumerate(offsets):
            if off == 0 and sz == total_size:
                continue
            cab_out = carved_dir / f"burn_{idx:02d}.cab"
            fp.seek(off)
            rem = sz
            with cab_out.open("wb") as out_fp:
                while rem > 0:
                    chunk = fp.read(min(_HASH_CHUNK_BYTES, rem))
                    if not chunk:
                        break
                    out_fp.write(chunk)
                    rem -= len(chunk)
            if cab_out.is_file() and cab_out.stat().st_size == sz:
                carved.append(cab_out)
        return carved


def _file_magic(path: Path, nbytes: int = 8) -> bytes:
    try:
        with path.open("rb") as fp:
            return fp.read(nbytes)
    except OSError:
        return b""


def _try_extract_container(container: Path, out_dir: Path, tools: Dict[str, Optional[str]]) -> bool:
    ext = container.suffix.lower()
    magic = _file_magic(container, 8)
    is_cab = ext == ".cab" or magic.startswith(b"MSCF")
    is_msi = ext == ".msi" or magic.startswith(b"\xD0\xCF\x11\xE0\xA1\xB1\x1A\xE1")
    is_pe_exe = ext == ".exe" or magic.startswith(b"MZ")
    out_dir.mkdir(parents=True, exist_ok=True)
    extracted_any = False

    if ext == ".zip" or magic.startswith(b"PK\x03\x04"):
        try:
            with zipfile.ZipFile(container, "r") as zf:
                for info in zf.infolist():
                    if info.is_dir() or _is_zip_symlink(info):
                        continue
                    rel = Path(*[p for p in Path(info.filename).parts if p not in ("", ".", "..", "/")])
                    if not rel.parts:
                        continue
                    target = (out_dir / rel).resolve()
                    if out_dir.resolve() not in target.parents and target != out_dir.resolve():
                        continue
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with zf.open(info, "r") as src_f, target.open("wb") as dst_f:
                        shutil.copyfileobj(src_f, dst_f)
            return any(out_dir.iterdir())
        except zipfile.BadZipFile:
            pass

    if is_pe_exe:
        carved = _carve_embedded_mscf_cabinets(container, out_dir)
        if carved:
            extracted_any = True

    if tools.get("7z") and not (is_pe_exe and extracted_any):
        proc = subprocess.run(
            [tools["7z"], "x", "-y", f"-o{out_dir}", str(container)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if proc.returncode in (0, 1) and any(out_dir.iterdir()):
            extracted_any = True

    if is_msi and not extracted_any and tools.get("msiextract"):
        msi_dir = out_dir / "_msiextract"
        msi_dir.mkdir(parents=True, exist_ok=True)
        proc = subprocess.run(
            [tools["msiextract"], "-C", str(msi_dir), str(container)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if proc.returncode == 0 and any(msi_dir.iterdir()):
            extracted_any = True

    if is_msi and not extracted_any and tools.get("msiexec"):
        msi_dir = out_dir / "_msiexec"
        msi_dir.mkdir(parents=True, exist_ok=True)
        msi_input = container
        if ext != ".msi":
            msi_input = out_dir / f"{container.name}.msi"
            shutil.copy2(container, msi_input)
        proc = subprocess.run(
            [tools["msiexec"], "/a", str(msi_input), "/qn", f"TARGETDIR={msi_dir}"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if proc.returncode == 0 and any(msi_dir.iterdir()):
            extracted_any = True

    if (is_cab or is_pe_exe) and not extracted_any and tools.get("cabextract"):
        cab_dir = out_dir / "_cabextract"
        cab_dir.mkdir(parents=True, exist_ok=True)
        proc = subprocess.run(
            [tools["cabextract"], "-q", "-d", str(cab_dir), str(container)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if proc.returncode == 0 and any(cab_dir.iterdir()):
            extracted_any = True

    if is_cab and not extracted_any and tools.get("expand"):
        exp_dir = out_dir / "_expand"
        exp_dir.mkdir(parents=True, exist_ok=True)
        proc = subprocess.run(
            [tools["expand"], str(container), "-F:*", str(exp_dir)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if proc.returncode == 0 and any(exp_dir.iterdir()):
            extracted_any = True

    return extracted_any


def _is_candidate_container(path: Path) -> bool:
    ext = path.suffix.lower()
    if ext in _CONTAINER_EXTENSIONS:
        return True
    try:
        st_size = path.stat().st_size
        with path.open("rb") as fp:
            magic = fp.read(8)
    except OSError:
        return False
    if (
        magic.startswith(b"MSCF")
        or magic.startswith(b"\xD0\xCF\x11\xE0\xA1\xB1\x1A\xE1")
        or magic.startswith(b"PK\x03\x04")
    ):
        return True
    # WiX Burn payload streams such as `a4` (vcredist_x64.exe, ~7 MiB) are
    # extensionless PE executables containing embedded MSCF cabinets.
    if ext == "" and magic.startswith(b"MZ") and (1 * 1024 * 1024 <= st_size <= 60 * 1024 * 1024):
        return True
    return False


def extract_assets_from_installer(
    installer_exe: os.PathLike | str,
    dest_dir: os.PathLike | str,
    *,
    verify_installer: bool = True,
    allow_unverified: bool = False,
) -> Dict[str, Path]:
    """
    Extract the 5 required Kinect v2 runtime files (plus optional x64 CRT DLLs)
    from `KinectSDK-v2.0_1409-Setup.exe` without running the Windows GUI installer.
    """
    inst = Path(installer_exe).expanduser().resolve()
    if not inst.is_file():
        raise FileNotFoundError(f"Microsoft Kinect SDK installer not found: {inst}")

    if verify_installer and not allow_unverified:
        _verify_official_installer(inst)

    tools = _find_extractor_tools()
    if not any(tools.values()):
        hint = (
            "Install p7zip-full and cabextract (e.g. `sudo apt-get install -y p7zip-full cabextract msitools`)"
            if sys.platform != "win32"
            else "Install 7-Zip or ensure Windows msiexec/expand are on PATH"
        )
        raise InstallerExtractionError(f"No archive extraction tool available. {hint}")

    dst = Path(dest_dir).expanduser().resolve()
    dst.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="kv2_sdk_extract_") as tmp:
        work_root = Path(tmp)
        visited: set[Path] = set()
        queue: List[Tuple[Path, int]] = [(inst, 0)]
        stage_idx = 0
        found: Dict[str, Path] = {}

        while queue:
            current, depth = queue.pop(0)
            curr_res = current.resolve()
            if curr_res in visited or depth > _EXTRACTION_MAX_DEPTH:
                continue
            visited.add(curr_res)

            stage_dir = work_root / f"stage_{stage_idx:03d}"
            stage_idx += 1
            if not _try_extract_container(curr_res, stage_dir, tools):
                continue

            found = _scan_tree_for_assets(work_root)
            if all(spec.name in found for spec in MS_RUNTIME_ASSET_SPECS):
                break

            if depth < _EXTRACTION_MAX_DEPTH:
                discovered: List[Tuple[int, str, Path]] = []
                for root, _, fnames in os.walk(stage_dir):
                    root_p = Path(root)
                    for fname in sorted(fnames):
                        cand = root_p / fname
                        if cand.is_symlink() or not cand.is_file():
                            continue
                        if cand.name.lower() in ASSET_SPEC_BY_LOWER_NAME:
                            continue
                        if _is_candidate_container(cand):
                            try:
                                csize = cand.stat().st_size
                            except OSError:
                                csize = 0
                            # Unpack compact runtime/CRT containers (< 60 MiB) before
                            # huge SDK sample/documentation MSIs (~197 MiB) so we can
                            # exit early as soon as all 7 runtime files are found.
                            bucket = 0 if csize <= 60 * 1024 * 1024 else 1
                            discovered.append((bucket, str(cand), cand))
                for _, _, cand in sorted(discovered, key=lambda item: (item[0], item[1])):
                    queue.append((cand, depth + 1))

        if not found:
            found = _scan_tree_for_assets(work_root)

        missing = [name for name in REQUIRED_KINECT_ASSET_NAMES if name not in found]
        if missing:
            raise InstallerExtractionError(
                f"Extracted {inst.name} but could not locate required files: {', '.join(missing)}. "
                f"Available tools: {', '.join(k for k, v in tools.items() if v) or 'none'}."
            )

        out_map: Dict[str, Path] = {}
        for spec in MS_RUNTIME_ASSET_SPECS:
            src_path = found.get(spec.name)
            if src_path is None:
                continue
            validate_asset_file(src_path, spec, allow_unverified=allow_unverified)
            target = dst / spec.name
            shutil.copy2(src_path, target)
            out_map[spec.name] = target

        return out_map


def pack_ms_runtime_zip(
    output_zip: os.PathLike | str,
    *,
    source_dir: Optional[os.PathLike | str] = None,
    installer_exe: Optional[os.PathLike | str] = None,
    crt_dir: Optional[os.PathLike | str] = None,
    repo_root: Optional[os.PathLike | str] = None,
    runtime_root: Optional[os.PathLike | str] = None,
    allow_unverified: bool = False,
    verify_installer: bool = True,
    deterministic: bool = True,
) -> PackResult:
    """
    Create a verified `kinectv2_ms_runtime_v2.0_1409.zip` archive containing the
    5 required Kinect v2 runtime files, optional x64 CRT DLLs, and `manifest.json`.
    """
    out_path = Path(output_zip).expanduser().resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="kv2_pack_stage_") as tmp_stage:
        if installer_exe is not None:
            inst_path = Path(installer_exe).expanduser().resolve()
            asset_paths = extract_assets_from_installer(
                inst_path,
                tmp_stage,
                verify_installer=verify_installer,
                allow_unverified=allow_unverified,
            )
            _supplement_crt_files(asset_paths, crt_dir=crt_dir)
            source_kind = "installer_exe"
            source_path = inst_path
        else:
            asset_paths, source_kind, source_path = locate_source_assets(
                source_dir=source_dir,
                crt_dir=crt_dir,
                repo_root=repo_root,
                runtime_root=runtime_root,
            )

        missing = [name for name in REQUIRED_KINECT_ASSET_NAMES if name not in asset_paths]
        if missing:
            raise AssetVerificationError(
                f"Missing required Microsoft Kinect v2 runtime files in {source_path}: "
                f"{', '.join(missing)}"
            )

        records: Dict[str, AssetFileRecord] = {}
        manifest_files: Dict[str, dict] = {}
        for spec in MS_RUNTIME_ASSET_SPECS:
            if spec.name not in asset_paths:
                continue
            rec = validate_asset_file(
                asset_paths[spec.name],
                spec,
                allow_unverified=allow_unverified,
            )
            records[spec.name] = rec
            manifest_files[spec.name] = {
                "size": rec.size,
                "sha256": rec.sha256,
                "required": rec.required,
                "pe64": rec.is_pe64,
                "matches_reference": rec.matches_reference,
            }

        manifest = {
            "schema_version": MANIFEST_SCHEMA_VERSION,
            "archive_kind": ARCHIVE_KIND,
            "sdk_version": SDK_VERSION_TAG,
            "strict_verified": all(
                rec.matches_reference for rec in records.values() if rec.required
            ),
            "source_kind": source_kind,
            "files": manifest_files,
        }
        manifest_bytes = (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode("utf-8")

        fd, tmp_zip_str = tempfile.mkstemp(
            prefix=".kv2_runtime_tmp_",
            suffix=".zip",
            dir=str(out_path.parent),
        )
        os.close(fd)
        tmp_zip = Path(tmp_zip_str)
        try:
            with zipfile.ZipFile(
                tmp_zip,
                mode="w",
                compression=zipfile.ZIP_DEFLATED,
                compresslevel=6,
            ) as zf:
                zi_manifest = zipfile.ZipInfo(
                    filename=MANIFEST_FILENAME,
                    date_time=_DETERMINISTIC_ZIP_DATE if deterministic else (2026, 1, 1, 0, 0, 0),
                )
                zi_manifest.compress_type = zipfile.ZIP_DEFLATED
                zi_manifest.external_attr = (0o100644 & 0xFFFF) << 16
                zf.writestr(zi_manifest, manifest_bytes)

                for spec in sorted(MS_RUNTIME_ASSET_SPECS, key=lambda s: s.name):
                    if spec.name not in asset_paths:
                        continue
                    src_file = asset_paths[spec.name]
                    zi = zipfile.ZipInfo(
                        filename=spec.name,
                        date_time=_DETERMINISTIC_ZIP_DATE if deterministic else (2026, 1, 1, 0, 0, 0),
                    )
                    zi.compress_type = zipfile.ZIP_DEFLATED
                    zi.external_attr = (0o100644 & 0xFFFF) << 16
                    with src_file.open("rb") as src_fp, zf.open(zi, mode="w") as dst_fp:
                        shutil.copyfileobj(src_fp, dst_fp, length=_HASH_CHUNK_BYTES)

            verify_ms_runtime_zip(tmp_zip, allow_unverified=allow_unverified)
            os.replace(tmp_zip, out_path)
        except Exception:
            if tmp_zip.exists():
                try:
                    tmp_zip.unlink()
                except OSError:
                    pass
            raise

    return PackResult(
        zip_path=out_path,
        source_kind=source_kind,
        source_path=source_path,
        manifest=manifest,
        files=records,
    )


def verify_ms_runtime_zip(
    zip_path: os.PathLike | str,
    *,
    allow_unverified: bool = False,
) -> VerifyResult:
    """
    Strictly verify a `kinectv2_ms_runtime_v2.0_1409.zip` archive without unpacking it.

    Enforces:
      - Valid zip container with zero duplicate member names
      - Flat root-level member paths only (rejects path traversal / Zip Slip / symlinks)
      - No unrecognized extra files
      - Valid `manifest.json` matching schema version, archive kind, SDK tag, and member set
      - All 5 required Kinect v2 assets present
      - Byte-exact size and SHA-256 match against both manifest and reference hashes
      - 64-bit x86_64 PE64 machine check (`0x8664`) on all DLLs (even with allow_unverified=True)
    """
    zp = Path(zip_path).expanduser().resolve()
    if not zp.is_file():
        raise FileNotFoundError(f"Runtime assets zip not found: {zp}")

    try:
        zf = zipfile.ZipFile(zp, mode="r")
    except zipfile.BadZipFile as exc:
        raise AssetVerificationError(f"Corrupt or invalid zip archive: {zp}: {exc}") from exc

    with zf:
        infos = zf.infolist()
        seen_names: set[str] = set()
        info_by_name: Dict[str, zipfile.ZipInfo] = {}
        for info in infos:
            if info.is_dir():
                raise AssetVerificationError(f"Unexpected directory entry in archive: {info.filename!r}")
            if _is_zip_symlink(info):
                raise AssetVerificationError(f"Symlink entry rejected in archive: {info.filename!r}")
            clean_name = _validate_zip_member_name(info.filename)
            if clean_name in seen_names:
                raise AssetVerificationError(f"Duplicate member name rejected in archive: {clean_name!r}")
            seen_names.add(clean_name)
            if clean_name != MANIFEST_FILENAME and clean_name not in ASSET_SPEC_BY_NAME:
                raise AssetVerificationError(f"Unexpected unrecognized member in archive: {clean_name!r}")
            info_by_name[clean_name] = info

        if MANIFEST_FILENAME not in info_by_name:
            raise AssetVerificationError(f"Missing required {MANIFEST_FILENAME} in {zp}")

        try:
            manifest = json.loads(zf.read(info_by_name[MANIFEST_FILENAME]).decode("utf-8"))
        except Exception as exc:
            raise AssetVerificationError(f"Invalid JSON in {MANIFEST_FILENAME}: {exc}") from exc

        if not isinstance(manifest, dict):
            raise AssetVerificationError(f"{MANIFEST_FILENAME} root must be a JSON object")
        if manifest.get("schema_version") != MANIFEST_SCHEMA_VERSION:
            raise AssetVerificationError(
                f"Unsupported manifest schema_version {manifest.get('schema_version')!r}; "
                f"expected {MANIFEST_SCHEMA_VERSION}"
            )
        if manifest.get("archive_kind") != ARCHIVE_KIND:
            raise AssetVerificationError(
                f"Unsupported archive_kind {manifest.get('archive_kind')!r}; expected {ARCHIVE_KIND!r}"
            )
        if manifest.get("sdk_version") != SDK_VERSION_TAG:
            raise AssetVerificationError(
                f"Unsupported sdk_version {manifest.get('sdk_version')!r}; expected {SDK_VERSION_TAG!r}"
            )

        manifest_files = manifest.get("files")
        if not isinstance(manifest_files, dict):
            raise AssetVerificationError(f"{MANIFEST_FILENAME} 'files' must be a JSON object")

        archive_asset_names = {n for n in info_by_name if n != MANIFEST_FILENAME}
        manifest_asset_names = set(manifest_files.keys())
        if archive_asset_names != manifest_asset_names:
            raise AssetVerificationError(
                f"Archive members {sorted(archive_asset_names)} do not match "
                f"manifest entries {sorted(manifest_asset_names)}"
            )

        missing_req = [n for n in REQUIRED_KINECT_ASSET_NAMES if n not in archive_asset_names]
        if missing_req:
            raise AssetVerificationError(
                f"Archive {zp} is missing required Kinect v2 files: {', '.join(missing_req)}"
            )

        records: Dict[str, AssetFileRecord] = {}
        for name in sorted(archive_asset_names):
            spec = ASSET_SPEC_BY_NAME[name]
            m_entry = manifest_files[name]
            if not isinstance(m_entry, dict):
                raise AssetVerificationError(f"Invalid manifest entry for {name}")
            expected_size = m_entry.get("size")
            expected_sha = m_entry.get("sha256")
            if not isinstance(expected_size, int) or not isinstance(expected_sha, str):
                raise AssetVerificationError(f"Manifest entry for {name} must specify integer size and sha256")

            h = hashlib.sha256()
            actual_size = 0
            head = bytearray()
            with zf.open(info_by_name[name], mode="r") as fp:
                while True:
                    chunk = fp.read(_HASH_CHUNK_BYTES)
                    if not chunk:
                        break
                    if len(head) < 4096:
                        need = 4096 - len(head)
                        head.extend(chunk[:need])
                    h.update(chunk)
                    actual_size += len(chunk)
            actual_sha = h.hexdigest()

            if actual_size != expected_size:
                raise AssetVerificationError(
                    f"Size mismatch for {name} in {zp}: archive has {actual_size} bytes, "
                    f"manifest declares {expected_size} bytes"
                )
            if actual_sha != expected_sha.lower():
                raise AssetVerificationError(
                    f"SHA-256 mismatch for {name} in {zp}: archive has {actual_sha}, "
                    f"manifest declares {expected_sha}"
                )

            is_pe64 = False
            if spec.is_pe64_dll:
                machine = inspect_pe_machine_bytes(bytes(head))
                if machine != PE_IMAGE_FILE_MACHINE_AMD64:
                    raise AssetVerificationError(
                        f"{name} in {zp} is not a 64-bit x86_64 PE64 DLL: "
                        f"detected {_format_machine(machine)}"
                    )
                is_pe64 = True

            matches_ref = spec.matches_reference(actual_size, actual_sha)
            if spec.strict_hash_by_default and not allow_unverified and not matches_ref:
                expected_desc = " or ".join(
                    f"(size={sz}, sha256={sha})" for sz, sha in spec.all_reference_variants()
                )
                raise AssetVerificationError(
                    f"Reference hash mismatch for {name} in {zp}: "
                    f"got size={actual_size} sha256={actual_sha}, "
                    f"expected {expected_desc}"
                )

            records[name] = AssetFileRecord(
                name=name,
                size=actual_size,
                sha256=actual_sha,
                required=spec.required,
                is_pe64=is_pe64,
                matches_reference=matches_ref,
            )

        missing_optional = [n for n in OPTIONAL_CRT_ASSET_NAMES if n not in records]
        return VerifyResult(
            zip_path=zp,
            manifest=manifest,
            files=records,
            missing_optional=missing_optional,
        )


def unpack_ms_runtime_zip(
    zip_path: os.PathLike | str,
    dest_dir: os.PathLike | str,
    *,
    allow_unverified: bool = False,
    overwrite: bool = True,
) -> VerifyResult:
    """
    Verify `zip_path` strictly and atomically unpack its proprietary runtime files
    into `dest_dir`, preserving any existing `vvtechs_worker.exe` or `k4wcll.dll`.
    """
    verified = verify_ms_runtime_zip(zip_path, allow_unverified=allow_unverified)
    dst = Path(dest_dir).expanduser().resolve()
    dst.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(verified.zip_path, mode="r") as zf:
        for name, rec in verified.files.items():
            target = (dst / name).resolve()
            if target.parent != dst:
                raise AssetVerificationError(f"Refusing to unpack outside destination directory: {name!r}")
            if target.exists() and not overwrite:
                continue

            fd, tmp_str = tempfile.mkstemp(prefix=f".{name}.", suffix=".tmp", dir=str(dst))
            os.close(fd)
            tmp_path = Path(tmp_str)
            try:
                h = hashlib.sha256()
                written = 0
                with zf.open(name, mode="r") as src_fp, tmp_path.open("wb") as dst_fp:
                    while True:
                        chunk = src_fp.read(_HASH_CHUNK_BYTES)
                        if not chunk:
                            break
                        dst_fp.write(chunk)
                        h.update(chunk)
                        written += len(chunk)
                if written != rec.size or h.hexdigest() != rec.sha256:
                    raise AssetVerificationError(f"Post-write integrity failure unpacking {name}")
                os.chmod(tmp_path, 0o644)
                os.replace(tmp_path, target)
            except Exception:
                if tmp_path.exists():
                    try:
                        tmp_path.unlink()
                    except OSError:
                        pass
                raise

        manifest_target = dst / BUNDLE_MS_MANIFEST_FILENAME
        manifest_tmp = dst / f".{BUNDLE_MS_MANIFEST_FILENAME}.tmp"
        manifest_tmp.write_text(
            json.dumps(verified.manifest, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        os.replace(manifest_tmp, manifest_target)

    return verified


def bundle_has_ms_assets(
    bundle_dir: os.PathLike | str,
    *,
    verify_hashes: bool = False,
    allow_unverified: bool = False,
) -> bool:
    """Return True if `bundle_dir` contains all 5 required Microsoft Kinect v2 runtime files."""
    bdir = Path(bundle_dir).expanduser()
    if not bdir.is_dir():
        return False
    for spec in MS_RUNTIME_ASSET_SPECS:
        p = bdir / spec.name
        if spec.required and not p.is_file():
            return False
        if not p.is_file():
            continue
        if verify_hashes:
            try:
                validate_asset_file(p, spec, allow_unverified=allow_unverified)
            except AssetVerificationError:
                return False
        else:
            if p.stat().st_size <= 0:
                return False
            if spec.is_pe64_dll and not is_pe64_file(p):
                return False
    return True


def find_assets_zip(
    repo_root: Optional[os.PathLike | str] = None,
    explicit_zip: Optional[os.PathLike | str] = None,
    runtime_root: Optional[os.PathLike | str] = None,
) -> Optional[Path]:
    """Return the first existing `kinectv2_ms_runtime_v2.0_1409.zip` across contract search paths."""
    rroot = repo_root if repo_root is not None else _guess_repo_root()
    for cand in candidate_assets_zip_paths(
        repo_root=rroot,
        explicit_zip=explicit_zip,
        runtime_root=runtime_root,
    ):
        if cand.is_file():
            return cand.resolve()
    return None


def resolve_default_bundle_dir(
    *,
    repo_root: Optional[os.PathLike | str] = None,
    runtime_root: Optional[os.PathLike | str] = None,
) -> Path:
    """Resolve the active platform's preferred bundle directory."""
    subdir = default_bundle_subdir_name()
    rroot = Path(repo_root).expanduser().resolve() if repo_root is not None else _guess_repo_root()
    rt_root = (
        Path(runtime_root).expanduser().resolve()
        if runtime_root is not None
        else default_runtime_root()
    )

    candidates: List[Path] = []
    if rroot is not None:
        candidates.append(rroot / "dist" / subdir)
        alt = "kinectv2_linux_bundle" if subdir == "kinectv2_windows_bundle" else "kinectv2_windows_bundle"
        candidates.append(rroot / "dist" / alt)
    candidates.append(rt_root / "dist" / subdir)

    for cand in candidates:
        if (cand / "vvtechs_worker.exe").is_file() or bundle_has_ms_assets(cand):
            return cand.resolve()
    if rroot is not None and (rroot / "dist").is_dir():
        return (rroot / "dist" / subdir).resolve()
    return (rt_root / "dist" / subdir).resolve()


def ensure_ms_runtime_assets(
    bundle_dir: Optional[os.PathLike | str] = None,
    *,
    assets_zip: Optional[os.PathLike | str] = None,
    repo_root: Optional[os.PathLike | str] = None,
    runtime_root: Optional[os.PathLike | str] = None,
    allow_unverified: bool = False,
    verify_existing: bool = False,
) -> EnsureResult:
    """
    Ensure `bundle_dir` has the required Microsoft Kinect v2 runtime files.
    If missing, automatically locates, verifies, and unpacks `kinectv2_ms_runtime_v2.0_1409.zip`.
    """
    rroot = Path(repo_root).expanduser().resolve() if repo_root is not None else _guess_repo_root()
    target_dir = (
        Path(bundle_dir).expanduser().resolve()
        if bundle_dir is not None
        else resolve_default_bundle_dir(repo_root=rroot, runtime_root=runtime_root)
    )

    if bundle_has_ms_assets(
        target_dir,
        verify_hashes=verify_existing,
        allow_unverified=allow_unverified,
    ):
        present = [spec.name for spec in MS_RUNTIME_ASSET_SPECS if (target_dir / spec.name).is_file()]
        return EnsureResult(
            bundle_dir=target_dir,
            source_zip=None,
            unpacked=False,
            files_present=present,
        )

    if assets_zip is not None:
        zip_path = Path(assets_zip).expanduser().resolve()
        if not zip_path.is_file():
            raise FileNotFoundError(f"Specified runtime assets zip does not exist: {zip_path}")
    else:
        found_zip = find_assets_zip(
            repo_root=rroot,
            explicit_zip=None,
            runtime_root=runtime_root,
        )
        if found_zip is None:
            searched = candidate_assets_zip_paths(
                repo_root=rroot,
                explicit_zip=None,
                runtime_root=runtime_root,
            )
            searched_text = "\n  - ".join(str(p) for p in searched)
            raise FileNotFoundError(
                f"Microsoft Kinect v2 proprietary runtime files are missing from {target_dir}, "
                f"and {MS_RUNTIME_ZIP_NAME} was not found in any search path:\n"
                f"  - {searched_text}\n"
                f"Generate the zip once with `python scripts/pack_ms_runtime_zip.py` "
                f"(or `--from-installer KinectSDK-v2.0_1409-Setup.exe`), then place it in "
                f"`dist/{MS_RUNTIME_ZIP_NAME}` or set {ENV_ASSETS_ZIP}."
            )
        zip_path = found_zip

    verified = unpack_ms_runtime_zip(
        zip_path,
        target_dir,
        allow_unverified=allow_unverified,
        overwrite=True,
    )
    return EnsureResult(
        bundle_dir=target_dir,
        source_zip=zip_path,
        unpacked=True,
        files_present=sorted(verified.files.keys()),
    )


def _print_records(records: Dict[str, AssetFileRecord]) -> None:
    for name in sorted(records.keys()):
        rec = records[name]
        kind = "req" if rec.required else "opt"
        pe = "PE64" if rec.is_pe64 else "DATA"
        ref = "ref-ok" if rec.matches_reference else "custom"
        print(
            f"  {name:26s} {rec.size:10d} bytes  [{kind}|{pe}|{ref}]  sha256={rec.sha256[:16]}..."
        )


def _build_cli_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="kinectv2-assets",
        description="Pack, verify, unpack, or inspect Kinect v2 proprietary SDK v2.0_1409 runtime assets.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_pack = sub.add_parser("pack", help=f"Build a verified {MS_RUNTIME_ZIP_NAME} archive")
    p_pack.add_argument(
        "--out",
        "-o",
        type=Path,
        default=None,
        help=f"Output zip path (default: ./dist/{MS_RUNTIME_ZIP_NAME})",
    )
    p_pack.add_argument(
        "--from-dir",
        type=Path,
        default=None,
        help="Directory containing vvtechs.dll and Kinect v2 model files",
    )
    p_pack.add_argument(
        "--from-installer",
        type=Path,
        default=None,
        help=f"Path to official {OFFICIAL_MS_SDK_INSTALLER_NAME} (extracts without GUI install)",
    )
    p_pack.add_argument(
        "--download-installer",
        action="store_true",
        help=f"Download official {OFFICIAL_MS_SDK_INSTALLER_NAME} from Microsoft and extract",
    )
    p_pack.add_argument("--crt-dir", type=Path, default=None, help="Optional dir with x64 msvcr110/msvcp110.dll")
    p_pack.add_argument("--allow-unverified", action="store_true", help="Allow non-reference hashes (PE64 still enforced)")
    p_pack.add_argument("--skip-installer-verify", action="store_true", help="Skip official installer size/MD5 check")

    p_verify = sub.add_parser("verify", help=f"Verify an existing {MS_RUNTIME_ZIP_NAME} archive")
    p_verify.add_argument("zip_path", nargs="?", type=Path, default=None, help="Path to zip archive (auto-detected if omitted)")
    p_verify.add_argument("--allow-unverified", action="store_true", help="Allow non-reference hashes (PE64 still enforced)")

    p_unpack = sub.add_parser("unpack", help="Verify and unpack runtime assets into a bundle directory")
    p_unpack.add_argument("zip_path", nargs="?", type=Path, default=None, help="Path to zip archive (auto-detected if omitted)")
    p_unpack.add_argument("--dest", "-d", type=Path, default=None, help="Destination bundle directory")
    p_unpack.add_argument("--allow-unverified", action="store_true", help="Allow non-reference hashes (PE64 still enforced)")

    sub.add_parser("status", help="Show detected runtime root, bundle status, and asset zip search paths")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = _build_cli_parser()
    args = parser.parse_args(argv)
    rroot = _guess_repo_root()

    if args.command == "pack":
        out_zip = args.out
        if out_zip is None:
            base = rroot if rroot is not None else Path.cwd()
            out_zip = base / "dist" / MS_RUNTIME_ZIP_NAME

        installer = args.from_installer
        if args.download_installer and installer is None:
            cache_dir = default_runtime_root() / "downloads"
            installer = download_official_ms_installer(
                cache_dir / OFFICIAL_MS_SDK_INSTALLER_NAME,
                verify=not args.skip_installer_verify,
            )

        res = pack_ms_runtime_zip(
            out_zip,
            source_dir=args.from_dir,
            installer_exe=installer,
            crt_dir=args.crt_dir,
            repo_root=rroot,
            allow_unverified=args.allow_unverified,
            verify_installer=not args.skip_installer_verify,
        )
        print(f"Packed {len(res.files)} files into {res.zip_path} (source={res.source_kind}: {res.source_path})")
        _print_records(res.files)
        return 0

    if args.command == "verify":
        zp = args.zip_path or find_assets_zip(repo_root=rroot)
        if zp is None:
            print(f"ERROR: Could not locate {MS_RUNTIME_ZIP_NAME}.", file=sys.stderr)
            return 1
        vres = verify_ms_runtime_zip(zp, allow_unverified=args.allow_unverified)
        print(f"VERIFIED: {vres.zip_path} ({len(vres.files)} files, sdk={vres.manifest['sdk_version']})")
        _print_records(vres.files)
        if vres.missing_optional:
            print(f"  Note: optional CRT DLLs omitted: {', '.join(vres.missing_optional)}")
        return 0

    if args.command == "unpack":
        dest = args.dest or resolve_default_bundle_dir(repo_root=rroot)
        zp = args.zip_path or find_assets_zip(repo_root=rroot)
        if zp is None:
            print(f"ERROR: Could not locate {MS_RUNTIME_ZIP_NAME}.", file=sys.stderr)
            return 1
        vres = unpack_ms_runtime_zip(zp, dest, allow_unverified=args.allow_unverified)
        print(f"UNPACKED {len(vres.files)} files from {vres.zip_path} into {dest.resolve()}")
        _print_records(vres.files)
        return 0

    if args.command == "status":
        rt = default_runtime_root()
        bdir = resolve_default_bundle_dir(repo_root=rroot, runtime_root=rt)
        found_zip = find_assets_zip(repo_root=rroot, runtime_root=rt)
        has_assets = bundle_has_ms_assets(bdir)
        has_worker = (bdir / "vvtechs_worker.exe").is_file()
        print(f"Runtime root       : {rt}")
        print(f"Preferred bundle   : {bdir}")
        print(f"  vvtechs_worker   : {'present' if has_worker else 'missing'}")
        print(f"  MS runtime assets: {'present' if has_assets else 'missing'}")
        print(f"Detected assets zip: {found_zip if found_zip else 'not found'}")
        print("Search paths:")
        for cand in candidate_assets_zip_paths(repo_root=rroot, runtime_root=rt):
            mark = "[FOUND]" if cand.is_file() else "[  -  ]"
            print(f"  {mark} {cand}")
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
