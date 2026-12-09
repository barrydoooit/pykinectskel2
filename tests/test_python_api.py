"""Unit tests for `kinectv2_sdk` public Python API, enums, constants, and C ABI binding."""

from __future__ import annotations

import ctypes
import inspect
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

import kinectv2_sdk as kv2
import pykinectskel2 as pks2
from kinectv2_sdk.sensor import (
    FrameGuard,
    _CKv2Body,
    _CKv2Config,
    _CKv2FrameView,
    _CKv2Joint,
    _load_sdk_lib,
)


def test_public_exports_and_abi() -> None:
    assert pks2.KinectV2Sensor is kv2.KinectV2Sensor
    assert pks2.ExposureAnchor is kv2.ExposureAnchor
    assert len(kv2.JOINT_NAMES) == 25
    assert len(kv2.BONE_CONNECTIONS) == 24
    assert kv2.JointType.HEAD == 3
    assert kv2.JointType.HAND_LEFT == 7
    assert kv2.JointType.HAND_RIGHT == 11
    assert kv2.TrackingState.TRACKED == 2
    assert kv2.StreamFlags.ALL == 0x3F

    # Option B exposure anchor enum & clock sync bitmask exports
    assert kv2.ExposureAnchor.MID == 0
    assert kv2.ExposureAnchor.START == 1
    assert kv2.ExposureAnchor.END == 2
    assert kv2.KV2_EXPOSURE_ANCHOR_MID == 0
    assert kv2.KV2_EXPOSURE_ANCHOR_START == 1
    assert kv2.KV2_EXPOSURE_ANCHOR_END == 2
    assert kv2.KV2_CLOCK_SYNC_COLOR == 0x01
    assert kv2.KV2_CLOCK_SYNC_DEPTH == 0x02
    assert pks2.KV2_CLOCK_SYNC_COLOR == 0x01
    assert pks2.KV2_CLOCK_SYNC_DEPTH == 0x02

    # Exact C/Python struct ABI size & offset parity against include/kinectv2_sdk.h
    assert ctypes.sizeof(_CKv2Joint) == 48
    assert ctypes.sizeof(_CKv2Body) == 16 + 25 * 48
    assert ctypes.sizeof(_CKv2Config) == 72
    assert _CKv2Config.mirror_skeleton.offset == 48
    assert _CKv2Config.exposure_anchor.offset == 52
    assert _CKv2Config.rgb_latency_offset_sec.offset == 56
    assert _CKv2Config.rotate_180.offset == 64
    assert _CKv2Config._reserved_cfg.offset == 68

    assert ctypes.sizeof(_CKv2FrameView) == 7456
    assert _CKv2FrameView._slot_id.offset == 7416
    assert _CKv2FrameView._reserved.offset == 7420
    assert _CKv2FrameView.rgb_capture_timestamp_sec.offset == 7424
    assert _CKv2FrameView.depth_capture_timestamp_sec.offset == 7432
    assert _CKv2FrameView.color_exposure_ms.offset == 7440
    assert _CKv2FrameView.color_raw_timestamp_ticks.offset == 7444
    assert _CKv2FrameView.depth_raw_timestamp_ticks.offset == 7448
    assert _CKv2FrameView.clock_sync_locked.offset == 7452

    # Verify live shared library kv2_default_config & kv2_joint_name
    lib = _load_sdk_lib()
    cfg = _CKv2Config()
    cfg.pipeline = 99
    cfg.stream_flags = 0
    cfg.mirror_skeleton = 1
    cfg.exposure_anchor = 99
    cfg.rgb_latency_offset_sec = 12.345
    cfg.rotate_180 = 1
    cfg._reserved_cfg = 77
    lib.kv2_default_config(ctypes.byref(cfg))
    assert cfg.pipeline == kv2.KV2_PIPELINE_AUTO
    assert cfg.stream_flags == kv2.KV2_STREAM_DEFAULT
    assert cfg.mirror_skeleton == 0
    assert cfg.exposure_anchor == kv2.KV2_EXPOSURE_ANCHOR_MID
    assert cfg.rgb_latency_offset_sec == 0.0
    assert cfg.rotate_180 == 0
    assert cfg._reserved_cfg == 0

    lib.kv2_joint_name.argtypes = [ctypes.c_int]
    lib.kv2_joint_name.restype = ctypes.c_char_p
    for idx, expected in enumerate(kv2.JOINT_NAMES):
        actual = lib.kv2_joint_name(idx).decode("utf-8")
        assert actual == expected, f"Joint {idx}: {actual} != {expected}"


def test_frame_guard_and_sensor_signature() -> None:
    sig = inspect.signature(kv2.KinectV2Sensor.__init__)
    assert "exposure_anchor" in sig.parameters
    assert sig.parameters["exposure_anchor"].default == kv2.KV2_EXPOSURE_ANCHOR_MID
    assert "rgb_latency_offset_sec" in sig.parameters
    assert sig.parameters["rgb_latency_offset_sec"].default == 0.0
    assert "rotate_180" in sig.parameters
    assert sig.parameters["rotate_180"].default is False

    view = _CKv2FrameView()
    view.frame_seq = 42
    view.timestamp_sec = 1234.5
    view.rgb_capture_timestamp_sec = 1796590001.25
    view.depth_capture_timestamp_sec = 1796590001.26
    view.color_exposure_ms = 16.5
    view.color_raw_timestamp_ticks = 800266
    view.depth_raw_timestamp_ticks = 800300
    view.clock_sync_locked = kv2.KV2_CLOCK_SYNC_COLOR | kv2.KV2_CLOCK_SYNC_DEPTH

    fg = FrameGuard(None, None, view)  # type: ignore[arg-type]
    try:
        assert fg.frame_seq == 42
        assert math.isclose(fg.timestamp_sec, 1234.5, rel_tol=0.0, abs_tol=1e-9)
        assert math.isclose(fg.rgb_capture_timestamp_sec, 1796590001.25, rel_tol=0.0, abs_tol=1e-9)
        assert math.isclose(fg.depth_capture_timestamp_sec, 1796590001.26, rel_tol=0.0, abs_tol=1e-9)
        assert math.isclose(fg.color_exposure_ms, 16.5, rel_tol=0.0, abs_tol=1e-5)
        assert fg.color_raw_timestamp_ticks == 800266
        assert fg.depth_raw_timestamp_ticks == 800300
        assert fg.clock_sync_locked == (kv2.KV2_CLOCK_SYNC_COLOR | kv2.KV2_CLOCK_SYNC_DEPTH)
    finally:
        fg.release()


if __name__ == "__main__":
    test_public_exports_and_abi()
    test_frame_guard_and_sensor_signature()
    print("RESULT: PYTHON API & C ABI CHECK PASSED.")
