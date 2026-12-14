"""
Comprehensive unit & tamper-rejection test suite for `kinectv2_sdk.runtime_assets`,
`kinectv2_sdk.assets_contract`, `scripts/pack_ms_runtime_zip.py`, and auto-unpacker hooks.

Runnable both with `pytest tests/test_runtime_assets.py` and directly via:
    .venv/bin/python tests/test_runtime_assets.py
"""

from __future__ import annotations

import hashlib
import inspect
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import warnings
import zipfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "python"))

import kinectv2_sdk as kv2
import pykinectskel2 as pks2
from kinectv2_sdk import assets_contract as ac
from kinectv2_sdk import runtime_assets as ra

LOCAL_BUNDLE_DIR = REPO_ROOT / "dist" / "kinectv2_linux_bundle"
LOCAL_RUNTIME_ZIP = REPO_ROOT / "dist" / ac.MS_RUNTIME_ZIP_NAME


def _make_synthetic_pe(machine: int, payload: bytes = b"TEST_PE_PAYLOAD") -> bytes:
    """Build a minimal valid DOS+PE header with the requested COFF Machine value."""
    dos_hdr = bytearray(0x80)
    dos_hdr[0:2] = b"MZ"
    struct.pack_into("<I", dos_hdr, 0x3C, 0x80)
    pe_hdr = b"PE\x00\x00" + struct.pack("<H", machine) + (b"\x00" * 18)
    return bytes(dos_hdr) + pe_hdr + payload


def _make_synthetic_asset_dir(base_dir: Path, *, pe32_dll: str | None = None) -> Path:
    base_dir.mkdir(parents=True, exist_ok=True)
    for spec in ac.MS_RUNTIME_ASSET_SPECS:
        if spec.is_pe64_dll:
            machine = ac.PE_IMAGE_FILE_MACHINE_I386 if spec.name == pe32_dll else ac.PE_IMAGE_FILE_MACHINE_AMD64
            data = _make_synthetic_pe(machine, payload=spec.name.encode("utf-8") * 16)
        else:
            data = (f"SYNTHETIC_{spec.name}_" * 32).encode("utf-8")
        (base_dir / spec.name).write_bytes(data)
    return base_dir


def _rewrite_zip_with_edit(
    src_zip: Path,
    dst_zip: Path,
    *,
    replace_bytes: dict[str, bytes] | None = None,
    drop_names: set[str] | None = None,
    extra_entries: list[tuple[zipfile.ZipInfo, bytes]] | None = None,
    update_manifest: bool = False,
) -> None:
    replace_bytes = replace_bytes or {}
    drop_names = drop_names or set()
    extra_entries = extra_entries or []

    with zipfile.ZipFile(src_zip, "r") as zin:
        manifest = json.loads(zin.read(ac.MANIFEST_FILENAME).decode("utf-8"))
        items: list[tuple[zipfile.ZipInfo, bytes]] = []
        for info in zin.infolist():
            if info.filename in drop_names:
                continue
            if info.filename == ac.MANIFEST_FILENAME:
                continue
            data = replace_bytes.get(info.filename, zin.read(info.filename))
            if update_manifest and info.filename in manifest.get("files", {}):
                manifest["files"][info.filename]["size"] = len(data)
                manifest["files"][info.filename]["sha256"] = hashlib.sha256(data).hexdigest()
            new_info = zipfile.ZipInfo(info.filename, date_time=info.date_time)
            new_info.compress_type = zipfile.ZIP_DEFLATED
            new_info.external_attr = info.external_attr
            items.append((new_info, data))

        if update_manifest:
            for dropped in drop_names:
                manifest.get("files", {}).pop(dropped, None)

        with zipfile.ZipFile(dst_zip, "w", compression=zipfile.ZIP_DEFLATED) as zout:
            if ac.MANIFEST_FILENAME not in drop_names:
                m_bytes = replace_bytes.get(
                    ac.MANIFEST_FILENAME,
                    (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode("utf-8"),
                )
                mi = zipfile.ZipInfo(ac.MANIFEST_FILENAME, date_time=(2020, 1, 1, 0, 0, 0))
                mi.compress_type = zipfile.ZIP_DEFLATED
                mi.external_attr = (0o100644 & 0xFFFF) << 16
                zout.writestr(mi, m_bytes)
            for info, data in items:
                zout.writestr(info, data)
            for info, data in extra_entries:
                zout.writestr(info, data)


def test_pe_header_inspection() -> None:
    pe64 = _make_synthetic_pe(ac.PE_IMAGE_FILE_MACHINE_AMD64)
    pe32 = _make_synthetic_pe(ac.PE_IMAGE_FILE_MACHINE_I386)
    assert ac.inspect_pe_machine_bytes(pe64) == ac.PE_IMAGE_FILE_MACHINE_AMD64
    assert ac.inspect_pe_machine_bytes(pe32) == ac.PE_IMAGE_FILE_MACHINE_I386
    assert ac.inspect_pe_machine_bytes(b"\x7fELF" + b"\x00" * 128) is None
    assert ac.inspect_pe_machine_bytes(b"MZ" + b"\x00" * 10) is None

    with tempfile.TemporaryDirectory() as tmp:
        p64 = Path(tmp) / "ok64.dll"
        p32 = Path(tmp) / "bad32.dll"
        p64.write_bytes(pe64)
        p32.write_bytes(pe32)
        assert ac.is_pe64_file(p64) is True
        assert ac.is_pe64_file(p32) is False
        assert ac.is_pe64_file(Path(tmp) / "missing.dll") is False


def test_public_exports_and_signatures() -> None:
    for sym in (
        "MS_RUNTIME_ZIP_NAME",
        "ENV_ASSETS_ZIP",
        "ENV_RUNTIME_ROOT",
        "REQUIRED_KINECT_ASSET_NAMES",
        "OPTIONAL_CRT_ASSET_NAMES",
        "default_runtime_root",
        "default_bundle_subdir_name",
        "RuntimeAssetError",
        "AssetVerificationError",
        "InstallerExtractionError",
        "pack_ms_runtime_zip",
        "verify_ms_runtime_zip",
        "unpack_ms_runtime_zip",
        "ensure_ms_runtime_assets",
        "find_assets_zip",
        "bundle_has_ms_assets",
    ):
        assert hasattr(kv2, sym), f"Missing export in kinectv2_sdk: {sym}"
        assert getattr(pks2, sym) is getattr(kv2, sym), f"Alias mismatch in pykinectskel2: {sym}"

    sensor_sig = inspect.signature(kv2.KinectV2Sensor.__init__)
    assert "assets_zip" in sensor_sig.parameters
    assert sensor_sig.parameters["assets_zip"].default is None
    assert "auto_unpack_assets" in sensor_sig.parameters
    assert sensor_sig.parameters["auto_unpack_assets"].default is True

    tracker_sig = inspect.signature(kv2.KinectV2BodyTracker.__init__)
    assert tracker_sig.parameters["worker_exe"].default is None
    assert "assets_zip" in tracker_sig.parameters
    assert "auto_unpack_assets" in tracker_sig.parameters


def test_synthetic_pack_verify_unpack_and_pe32_rejection() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        tmp_p = Path(tmp)
        src_dir = _make_synthetic_asset_dir(tmp_p / "src_ok")
        out_zip = tmp_p / ac.MS_RUNTIME_ZIP_NAME

        # Strict mode must reject synthetic non-reference files
        try:
            ra.pack_ms_runtime_zip(out_zip, source_dir=src_dir, allow_unverified=False)
            raise AssertionError("Expected AssetVerificationError for synthetic assets in strict mode")
        except ra.AssetVerificationError:
            pass

        # allow_unverified=True packs synthetic PE64 files cleanly
        pack_res = ra.pack_ms_runtime_zip(out_zip, source_dir=src_dir, allow_unverified=True)
        assert out_zip.is_file()
        assert len(pack_res.files) == len(ac.MS_RUNTIME_ASSET_SPECS)

        # Deterministic output check
        out_zip2 = tmp_p / "second.zip"
        ra.pack_ms_runtime_zip(out_zip2, source_dir=src_dir, allow_unverified=True)
        assert out_zip.read_bytes() == out_zip2.read_bytes()

        # Verify in strict mode must still reject synthetic archive
        try:
            ra.verify_ms_runtime_zip(out_zip, allow_unverified=False)
            raise AssertionError("Expected strict verify_ms_runtime_zip to reject synthetic archive")
        except ra.AssetVerificationError:
            pass

        vres = ra.verify_ms_runtime_zip(out_zip, allow_unverified=True)
        assert len(vres.files) == len(ac.MS_RUNTIME_ASSET_SPECS)
        assert vres.missing_optional == []

        # PE32 (32-bit) DLL must be rejected EVEN when allow_unverified=True
        for dll_name in ("vvtechs.dll", "msvcr110.dll", "msvcp110.dll"):
            bad_dir = _make_synthetic_asset_dir(tmp_p / f"bad_{dll_name}", pe32_dll=dll_name)
            try:
                ra.validate_asset_file(bad_dir / dll_name, ac.ASSET_SPEC_BY_NAME[dll_name], allow_unverified=True)
                raise AssertionError(f"Expected PE32 rejection for {dll_name}")
            except ra.AssetVerificationError as exc:
                assert "0x014C" in str(exc)


def test_tamper_rejection_suite() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        tmp_p = Path(tmp)
        src_dir = _make_synthetic_asset_dir(tmp_p / "src")
        base_zip = tmp_p / "base.zip"
        ra.pack_ms_runtime_zip(base_zip, source_dir=src_dir, allow_unverified=True)

        # 1. Bit-flip in vvtechs.dll without updating manifest
        bad_hash_zip = tmp_p / "bad_hash.zip"
        orig_vv = (src_dir / "vvtechs.dll").read_bytes()
        tampered_vv = orig_vv[:-1] + bytes([orig_vv[-1] ^ 0xFF])
        _rewrite_zip_with_edit(base_zip, bad_hash_zip, replace_bytes={"vvtechs.dll": tampered_vv})
        try:
            ra.verify_ms_runtime_zip(bad_hash_zip, allow_unverified=True)
            raise AssertionError("Expected SHA-256 mismatch error")
        except ra.AssetVerificationError as exc:
            assert "SHA-256 mismatch" in str(exc)

        # 2. PE32 replacement inside zip with updated manifest (must fail even with allow_unverified=True)
        bad_pe32_zip = tmp_p / "bad_pe32.zip"
        pe32_vv = _make_synthetic_pe(ac.PE_IMAGE_FILE_MACHINE_I386, payload=b"32BIT")
        _rewrite_zip_with_edit(
            base_zip,
            bad_pe32_zip,
            replace_bytes={"vvtechs.dll": pe32_vv},
            update_manifest=True,
        )
        try:
            ra.verify_ms_runtime_zip(bad_pe32_zip, allow_unverified=True)
            raise AssertionError("Expected PE32 rejection inside zip")
        except ra.AssetVerificationError as exc:
            assert "PE64" in str(exc)

        # 3. Missing required file
        missing_req_zip = tmp_p / "missing_req.zip"
        _rewrite_zip_with_edit(
            base_zip,
            missing_req_zip,
            drop_names={"HeadPosition.mshdf"},
            update_manifest=True,
        )
        try:
            ra.verify_ms_runtime_zip(missing_req_zip, allow_unverified=True)
            raise AssertionError("Expected missing required file error")
        except ra.AssetVerificationError as exc:
            assert "HeadPosition.mshdf" in str(exc)

        # 4. Missing manifest.json
        no_manifest_zip = tmp_p / "no_manifest.zip"
        _rewrite_zip_with_edit(base_zip, no_manifest_zip, drop_names={ac.MANIFEST_FILENAME})
        try:
            ra.verify_ms_runtime_zip(no_manifest_zip, allow_unverified=True)
            raise AssertionError("Expected missing manifest error")
        except ra.AssetVerificationError as exc:
            assert ac.MANIFEST_FILENAME in str(exc)

        # 5. Wrong schema_version
        bad_schema_zip = tmp_p / "bad_schema.zip"
        with zipfile.ZipFile(base_zip, "r") as zf:
            bad_m = json.loads(zf.read(ac.MANIFEST_FILENAME).decode("utf-8"))
        bad_m["schema_version"] = 99
        _rewrite_zip_with_edit(
            base_zip,
            bad_schema_zip,
            replace_bytes={ac.MANIFEST_FILENAME: json.dumps(bad_m).encode("utf-8")},
        )
        try:
            ra.verify_ms_runtime_zip(bad_schema_zip, allow_unverified=True)
            raise AssertionError("Expected schema_version rejection")
        except ra.AssetVerificationError as exc:
            assert "schema_version" in str(exc)

        # 6. Zip Slip path traversal entry
        zipslip_zip = tmp_p / "zipslip.zip"
        zi_slip = zipfile.ZipInfo("../escaped.dll")
        _rewrite_zip_with_edit(base_zip, zipslip_zip, extra_entries=[(zi_slip, b"evil")])
        unpack_dir = tmp_p / "unpack_target"
        try:
            ra.unpack_ms_runtime_zip(zipslip_zip, unpack_dir, allow_unverified=True)
            raise AssertionError("Expected Zip Slip rejection")
        except ra.AssetVerificationError:
            pass
        assert not (tmp_p / "escaped.dll").exists()

        # 7. Symlink entry in zip
        symlink_zip = tmp_p / "symlink.zip"
        zi_sym = zipfile.ZipInfo("evil_link")
        zi_sym.external_attr = (0o120777 & 0xFFFF) << 16
        _rewrite_zip_with_edit(base_zip, symlink_zip, extra_entries=[(zi_sym, b"/etc/passwd")])
        try:
            ra.verify_ms_runtime_zip(symlink_zip, allow_unverified=True)
            raise AssertionError("Expected symlink rejection")
        except ra.AssetVerificationError as exc:
            assert "Symlink" in str(exc)

        # 8. Unexpected extra file
        extra_zip = tmp_p / "extra.zip"
        zi_extra = zipfile.ZipInfo("unexpected.bin")
        _rewrite_zip_with_edit(base_zip, extra_zip, extra_entries=[(zi_extra, b"hello")])
        try:
            ra.verify_ms_runtime_zip(extra_zip, allow_unverified=True)
            raise AssertionError("Expected unexpected member rejection")
        except ra.AssetVerificationError as exc:
            assert "unexpected.bin" in str(exc)

        # 9. Duplicate member name tampering
        dup_zip = tmp_p / "dup.zip"
        zi_dup = zipfile.ZipInfo("FernsModel.bin")
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)
            _rewrite_zip_with_edit(base_zip, dup_zip, extra_entries=[(zi_dup, b"tampered_duplicate")])
        try:
            ra.verify_ms_runtime_zip(dup_zip, allow_unverified=True)
            raise AssertionError("Expected duplicate member rejection")
        except ra.AssetVerificationError as exc:
            assert "Duplicate" in str(exc)


def test_real_local_zip_and_auto_unpacker() -> None:
    live_zip = LOCAL_RUNTIME_ZIP if LOCAL_RUNTIME_ZIP.is_file() else ra.find_assets_zip(repo_root=REPO_ROOT)

    # Test missing zip produces clear FileNotFoundError regardless of local proprietary files
    with tempfile.TemporaryDirectory() as tmp:
        empty_bundle = Path(tmp) / "empty_bundle"
        empty_rt = Path(tmp) / "empty_rt"
        old_env = os.environ.pop(ac.ENV_ASSETS_ZIP, None)
        old_cwd = os.getcwd()
        try:
            os.chdir(tmp)
            try:
                ra.ensure_ms_runtime_assets(empty_bundle, repo_root=Path(tmp), runtime_root=empty_rt)
                raise AssertionError("Expected FileNotFoundError when no zip exists")
            except FileNotFoundError as exc:
                assert ac.MS_RUNTIME_ZIP_NAME in str(exc)
        finally:
            os.chdir(old_cwd)
            if old_env is not None:
                os.environ[ac.ENV_ASSETS_ZIP] = old_env

    if live_zip is None:
        if os.environ.get("KINECTV2_REQUIRE_REAL_ZIP") == "1":
            raise AssertionError(f"Expected generated local archive at {LOCAL_RUNTIME_ZIP}")
        return

    # Strict verification of local kinectv2_ms_runtime_v2.0_1409.zip
    vres = ra.verify_ms_runtime_zip(live_zip, allow_unverified=False)
    assert vres.manifest["schema_version"] == ac.MANIFEST_SCHEMA_VERSION
    assert vres.manifest["archive_kind"] == ac.ARCHIVE_KIND
    assert vres.manifest["sdk_version"] == ac.SDK_VERSION_TAG
    for req_name in ac.REQUIRED_KINECT_ASSET_NAMES:
        assert req_name in vres.files
        assert vres.files[req_name].matches_reference is True
    assert vres.files["vvtechs.dll"].is_pe64 is True

    # Test auto-unpacker preserves vvtechs_worker.exe & k4wcll.dll and is idempotent
    with tempfile.TemporaryDirectory() as tmp:
        bundle_dir = Path(tmp) / "kinectv2_linux_bundle"
        bundle_dir.mkdir(parents=True, exist_ok=True)
        sentinel_worker = b"SENTINEL_WORKER_EXE"
        sentinel_stub = b"SENTINEL_K4WCLL_DLL"
        (bundle_dir / "vvtechs_worker.exe").write_bytes(sentinel_worker)
        (bundle_dir / "k4wcll.dll").write_bytes(sentinel_stub)

        old_env = os.environ.get(ac.ENV_ASSETS_ZIP)
        try:
            os.environ[ac.ENV_ASSETS_ZIP] = str(live_zip)
            found = ra.find_assets_zip(repo_root=Path(tmp))
            assert found == live_zip.resolve()

            res1 = ra.ensure_ms_runtime_assets(bundle_dir, repo_root=Path(tmp))
            assert res1.unpacked is True
            assert res1.source_zip == live_zip.resolve()
            assert ra.bundle_has_ms_assets(bundle_dir, verify_hashes=True) is True
            assert (bundle_dir / "vvtechs_worker.exe").read_bytes() == sentinel_worker
            assert (bundle_dir / "k4wcll.dll").read_bytes() == sentinel_stub
            assert (bundle_dir / ra.BUNDLE_MS_MANIFEST_FILENAME).is_file()

            # Second call is a fast no-op
            res2 = ra.ensure_ms_runtime_assets(bundle_dir, repo_root=Path(tmp))
            assert res2.unpacked is False
            assert res2.source_zip is None
        finally:
            if old_env is None:
                os.environ.pop(ac.ENV_ASSETS_ZIP, None)
            else:
                os.environ[ac.ENV_ASSETS_ZIP] = old_env


def test_msi_mangled_filename_scanner_and_pe32_decoy() -> None:
    """Verify _scan_tree_for_assets recovers MSI-mangled names via SHA-256 and skips PE32 decoys."""
    if not LOCAL_BUNDLE_DIR.is_dir():
        return
    with tempfile.TemporaryDirectory() as tmp:
        tree = Path(tmp) / "extracted"
        sub_x86 = tree / "x86"
        sub_msi = tree / "msi_cab"
        sub_x86.mkdir(parents=True)
        sub_msi.mkdir(parents=True)

        # Place a 32-bit decoy named vvtechs.dll and msvcr110.dll in x86/
        (sub_x86 / "vvtechs.dll").write_bytes(_make_synthetic_pe(ac.PE_IMAGE_FILE_MACHINE_I386, b"DECOY"))
        (sub_x86 / "msvcr110.dll").write_bytes(_make_synthetic_pe(ac.PE_IMAGE_FILE_MACHINE_I386, b"DECOY"))

        # Copy real files under mangled MSI-style filenames
        for idx, spec in enumerate(ac.MS_RUNTIME_ASSET_SPECS):
            real_src = LOCAL_BUNDLE_DIR / spec.name
            if real_src.is_file():
                shutil.copy2(real_src, sub_msi / f"F_MANGLED_{idx:02d}.bin")

        found = ra._scan_tree_for_assets(tree)
        for spec in ac.MS_RUNTIME_ASSET_SPECS:
            if (LOCAL_BUNDLE_DIR / spec.name).is_file():
                assert spec.name in found, f"Failed to recover mangled {spec.name}"
                assert found[spec.name].parent == sub_msi


def test_standalone_pack_cli_verify_and_status() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        tmp_p = Path(tmp)
        synth_dir = _make_synthetic_asset_dir(tmp_p / "synth_src")
        synth_zip = tmp_p / ac.MS_RUNTIME_ZIP_NAME
        ra.pack_ms_runtime_zip(synth_zip, source_dir=synth_dir, allow_unverified=True)
        proc_synth = subprocess.run(
            [
                sys.executable,
                str(REPO_ROOT / "scripts" / "pack_ms_runtime_zip.py"),
                "--verify",
                str(synth_zip),
                "--allow-unverified",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc_synth.returncode == 0, f"Synthetic CLI verify failed: {proc_synth.stdout}\n{proc_synth.stderr}"
        assert "VERIFIED:" in proc_synth.stdout

    live_zip = LOCAL_RUNTIME_ZIP if LOCAL_RUNTIME_ZIP.is_file() else ra.find_assets_zip(repo_root=REPO_ROOT)
    if live_zip is not None:
        proc_verify = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "pack_ms_runtime_zip.py"), "--verify", str(live_zip)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc_verify.returncode == 0, f"CLI verify failed: {proc_verify.stdout}\n{proc_verify.stderr}"
        assert "VERIFIED:" in proc_verify.stdout

    proc_status = subprocess.run(
        [sys.executable, "-m", "kinectv2_sdk.runtime_assets", "status"],
        env={**os.environ, "PYTHONPATH": str(REPO_ROOT / "python")},
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc_status.returncode == 0, f"CLI status failed: {proc_status.stdout}\n{proc_status.stderr}"
    assert "Runtime root" in proc_status.stdout


def test_sensor_prepare_body_assets_and_stage_bundle_cli() -> None:
    live_zip = LOCAL_RUNTIME_ZIP if LOCAL_RUNTIME_ZIP.is_file() else ra.find_assets_zip(repo_root=REPO_ROOT)
    if live_zip is None or not LOCAL_BUNDLE_DIR.is_dir():
        return
    with tempfile.TemporaryDirectory() as tmp:
        tmp_p = Path(tmp)
        bundle_only_worker = tmp_p / "worker_only"
        bundle_only_worker.mkdir()
        shutil.copy2(LOCAL_BUNDLE_DIR / "vvtechs_worker.exe", bundle_only_worker / "vvtechs_worker.exe")
        shutil.copy2(LOCAL_BUNDLE_DIR / "k4wcll.dll", bundle_only_worker / "k4wcll.dll")

        worker_out, dll_out = kv2.KinectV2Sensor._prepare_body_assets(
            worker_exe=bundle_only_worker / "vvtechs_worker.exe",
            dll_dir=None,
            assets_zip=live_zip,
            auto_unpack_assets=True,
        )
        assert worker_out == bundle_only_worker / "vvtechs_worker.exe"
        assert dll_out == bundle_only_worker.resolve()
        assert ra.bundle_has_ms_assets(bundle_only_worker, verify_hashes=True) is True

        # Also exercise auto-discovery when assets_zip=None
        bundle_auto_discover = tmp_p / "worker_auto_discover"
        bundle_auto_discover.mkdir()
        shutil.copy2(LOCAL_BUNDLE_DIR / "vvtechs_worker.exe", bundle_auto_discover / "vvtechs_worker.exe")
        shutil.copy2(LOCAL_BUNDLE_DIR / "k4wcll.dll", bundle_auto_discover / "k4wcll.dll")
        old_env = os.environ.get(ac.ENV_ASSETS_ZIP)
        try:
            os.environ[ac.ENV_ASSETS_ZIP] = str(live_zip)
            worker_out2, dll_out2 = kv2.KinectV2Sensor._prepare_body_assets(
                worker_exe=bundle_auto_discover / "vvtechs_worker.exe",
                dll_dir=None,
                assets_zip=None,
                auto_unpack_assets=True,
            )
            assert worker_out2 == bundle_auto_discover / "vvtechs_worker.exe"
            assert dll_out2 == bundle_auto_discover.resolve()
            assert ra.bundle_has_ms_assets(bundle_auto_discover, verify_hashes=True) is True
        finally:
            if old_env is None:
                os.environ.pop(ac.ENV_ASSETS_ZIP, None)
            else:
                os.environ[ac.ENV_ASSETS_ZIP] = old_env

        staged_out = tmp_p / "staged_bundle"
        proc_stage = subprocess.run(
            [
                sys.executable,
                str(REPO_ROOT / "scripts" / "stage_linux_bundle.py"),
                "--out",
                str(staged_out),
                "--assets-zip",
                str(live_zip),
                "--worker-dir",
                str(LOCAL_BUNDLE_DIR),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc_stage.returncode == 0, f"stage_linux_bundle failed: {proc_stage.stdout}\n{proc_stage.stderr}"
        assert (staged_out / "bundle_manifest.json").is_file()
        assert (staged_out / "vvtechs_worker.exe").is_file()
        assert ra.bundle_has_ms_assets(staged_out, verify_hashes=True) is True


def test_official_1409_vvtechs_variant_and_burn_mscf_carver() -> None:
    import struct

    vv_spec = ac.ASSET_SPEC_BY_NAME["vvtechs.dll"]
    assert vv_spec.matches_reference(
        1935744,
        "3825b0a5264fc5767245bb6fb63f1d8d81bb918de7043b5c670b71e1c9753657",
    )
    assert vv_spec.matches_reference(
        1937392,
        "76206b59c1c6d77c3f123c6ddeb1560ee7976fb3d2fa32a9cb1bd1f780d1f912",
    )
    assert (
        ac.REFERENCE_SHA256_TO_SPEC[
            "76206b59c1c6d77c3f123c6ddeb1560ee7976fb3d2fa32a9cb1bd1f780d1f912"
        ].name
        == "vvtechs.dll"
    )

    with tempfile.TemporaryDirectory() as tmp:
        tmp_p = Path(tmp)
        cab_len = 128
        cab_hdr = bytearray(cab_len)
        cab_hdr[0:8] = b"MSCF\x00\x00\x00\x00"
        struct.pack_into("<IIIIBB", cab_hdr, 8, cab_len, 0, 64, 0, 3, 1)
        fake_burn_exe = tmp_p / "BurnSetup.exe"
        fake_burn_exe.write_bytes(b"MZ" + (b"\x00" * 510) + bytes(cab_hdr) + (b"\xAA" * 64))

        carved = ra._carve_embedded_mscf_cabinets(fake_burn_exe, tmp_p / "out")
        assert len(carved) == 1
        assert carved[0].stat().st_size == cab_len
        assert carved[0].read_bytes() == bytes(cab_hdr)


def main() -> int:
    tests = [
        test_pe_header_inspection,
        test_public_exports_and_signatures,
        test_synthetic_pack_verify_unpack_and_pe32_rejection,
        test_tamper_rejection_suite,
        test_real_local_zip_and_auto_unpacker,
        test_msi_mangled_filename_scanner_and_pe32_decoy,
        test_standalone_pack_cli_verify_and_status,
        test_sensor_prepare_body_assets_and_stage_bundle_cli,
        test_official_1409_vvtechs_variant_and_burn_mscf_carver,
    ]
    for fn in tests:
        fn()
        print(f"  PASS  {fn.__name__}")
    print(f"RESULT: ALL {len(tests)} RUNTIME ASSET TESTS PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
