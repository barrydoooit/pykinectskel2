#include "kinectv2_sdk.h"
#include "clock_sync.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <vector>

namespace {

int g_failures = 0;

void check(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL [line %d]: %s\n", line, expr);
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __LINE__)

void test_abi_layout() {
    static_assert(KV2_EXPOSURE_ANCHOR_MID == 0, "KV2_EXPOSURE_ANCHOR_MID mismatch");
    static_assert(KV2_EXPOSURE_ANCHOR_START == 1, "KV2_EXPOSURE_ANCHOR_START mismatch");
    static_assert(KV2_EXPOSURE_ANCHOR_END == 2, "KV2_EXPOSURE_ANCHOR_END mismatch");
    static_assert(KV2_CLOCK_SYNC_COLOR == 0x01u, "KV2_CLOCK_SYNC_COLOR mismatch");
    static_assert(KV2_CLOCK_SYNC_DEPTH == 0x02u, "KV2_CLOCK_SYNC_DEPTH mismatch");

    static_assert(offsetof(Kv2FrameView, _slot_id) == 7416, "Kv2FrameView prefix offset changed");
    static_assert(offsetof(Kv2FrameView, _reserved) == 7420, "Kv2FrameView _reserved offset changed");
    static_assert(offsetof(Kv2FrameView, rgb_capture_timestamp_sec) == 7424, "rgb_capture_timestamp_sec offset");
    static_assert(offsetof(Kv2FrameView, depth_capture_timestamp_sec) == 7432, "depth_capture_timestamp_sec offset");
    static_assert(offsetof(Kv2FrameView, color_exposure_ms) == 7440, "color_exposure_ms offset");
    static_assert(offsetof(Kv2FrameView, color_raw_timestamp_ticks) == 7444, "color_raw_timestamp_ticks offset");
    static_assert(offsetof(Kv2FrameView, depth_raw_timestamp_ticks) == 7448, "depth_raw_timestamp_ticks offset");
    static_assert(offsetof(Kv2FrameView, clock_sync_locked) == 7452, "clock_sync_locked offset");
    static_assert(sizeof(Kv2FrameView) == 7456, "Kv2FrameView size mismatch");

    static_assert(offsetof(Kv2Config, mirror_skeleton) == 48, "Kv2Config prefix offset changed");
    static_assert(offsetof(Kv2Config, exposure_anchor) == 52, "Kv2Config exposure_anchor offset");
    static_assert(offsetof(Kv2Config, rgb_latency_offset_sec) == 56, "Kv2Config rgb_latency_offset_sec offset");
    static_assert(offsetof(Kv2Config, rotate_180) == 64, "Kv2Config rotate_180 offset");
    static_assert(offsetof(Kv2Config, _reserved_cfg) == 68, "Kv2Config _reserved_cfg offset");
    static_assert(sizeof(Kv2Config) == 72, "Kv2Config size mismatch");

    CHECK(sizeof(Kv2FrameView) == 7456);
    CHECK(sizeof(Kv2Config) == 72);
}

void test_jitter_rejection_and_lock() {
    kv2::detail::SensorClockSync sync;
    CHECK(!sync.is_initialized());
    CHECK(!sync.is_locked());
    CHECK(sync.map_depth_capture_sec(1000) == 0.0);
    CHECK(sync.map_rgb_capture_sec(1000, 10.0f, KV2_EXPOSURE_ANCHOR_MID, 0.0) == 0.0);

    std::mt19937 rng(42);
    std::exponential_distribution<double> jitter_dist(1.0 / 0.004); /* mean 4 ms asymmetric USB/OS jitter */

    const double epoch_base = 1796590000.0;
    const double mono_base  = 5000.0;
    const double min_pipe_delay = 0.012; /* 12 ms minimum USB + decode latency */
    uint32_t ticks = 100000u;

    double prev_ts = 0.0;
    double sq_err_sum = 0.0;
    double max_abs_err = 0.0;
    int eval_count = 0;

    for (int i = 0; i < 600; ++i) { /* 20 seconds at 30 FPS */
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        double jitter = (i % 15 == 0) ? 0.0 : std::min(jitter_dist(rng), 0.025);
        if (i % 47 == 5) jitter += 0.035; /* periodic 35 ms OS scheduling spike */

        const double true_floor_mono = mono_base + hw_elapsed + min_pipe_delay;
        const double host_mono = true_floor_mono + jitter;
        const double host_real = epoch_base + (host_mono - mono_base);

        sync.observe(ticks, host_mono, host_real);

        const double est_wall = sync.map_depth_capture_sec(ticks);
        const double true_floor_wall = epoch_base + hw_elapsed + min_pipe_delay;

        if (i < 14) {
            CHECK(!sync.is_locked());
            CHECK(est_wall > epoch_base - 1.0 && est_wall < epoch_base + 100.0);
        } else {
            CHECK(sync.is_locked());
            if (prev_ts > 0.0) {
                CHECK(est_wall > prev_ts);
            }
            const double err = std::fabs(est_wall - true_floor_wall);
            sq_err_sum += err * err;
            if (err > max_abs_err) max_abs_err = err;
            ++eval_count;
        }
        prev_ts = est_wall;
        ticks += 266u;
    }

    const double rms_err = std::sqrt(sq_err_sum / static_cast<double>(eval_count));
    CHECK(rms_err < 0.0003);      /* < 0.3 ms RMS */
    CHECK(max_abs_err < 0.0010);  /* < 1.0 ms max */
}

void test_long_duration_skew_compensation(double true_skew_ppm) {
    kv2::detail::SensorClockSync sync;
    std::mt19937 rng(true_skew_ppm > 0 ? 101 : 202);
    std::uniform_real_distribution<double> u_jitter(0.0, 0.003); /* 0..3 ms */

    const double true_skew = true_skew_ppm * 1e-6;
    const double epoch_base = 1796591000.0;
    const double mono_base  = 10000.0;
    const double min_pipe_delay = 0.010;
    uint32_t ticks = 50000u;

    double max_abs_err = 0.0;
    /* 10 minutes = 18000 frames at 30 FPS -> 90 ms total drift at 150 ppm */
    for (int i = 0; i < 18000; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        const double jitter = (i % 10 == 0) ? 0.0 : u_jitter(rng);
        const double true_floor_mono = mono_base + min_pipe_delay + hw_elapsed * (1.0 + true_skew);
        const double host_mono = true_floor_mono + jitter;
        const double host_real = epoch_base + (host_mono - mono_base);

        sync.observe(ticks, host_mono, host_real);

        if (i >= 180) { /* after initial 6 s warmup */
            const double est_wall = sync.map_depth_capture_sec(ticks);
            const double true_floor_wall = epoch_base + min_pipe_delay + hw_elapsed * (1.0 + true_skew);
            const double err = std::fabs(est_wall - true_floor_wall);
            if (err > max_abs_err) max_abs_err = err;
        }
        ticks += 266u;
    }

    CHECK(sync.is_locked());
    CHECK(std::fabs(sync.skew() - true_skew) < 15e-6); /* within 15 ppm */
    CHECK(max_abs_err < 0.0005);                       /* < 0.5 ms over 10 minutes */
}

void test_uint32_tick_wraparound() {
    kv2::detail::SensorClockSync sync;
    const double epoch_base = 1796592000.0;
    const double mono_base  = 2000.0;
    uint32_t ticks = 0xFFFFF000u; /* 4096 ticks = 0.512 s before wraparound */

    double prev_wall = 0.0;
    bool crossed = false;

    for (int i = 0; i < 120; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        const double jitter = (i % 5 == 0) ? 0.0 : 0.0015;
        const double host_mono = mono_base + hw_elapsed + jitter;
        const double host_real = epoch_base + hw_elapsed + jitter;

        sync.observe(ticks, host_mono, host_real);
        const double est_wall = sync.map_depth_capture_sec(ticks);
        const double true_wall = epoch_base + hw_elapsed;

        if (i >= 15) {
            CHECK(sync.is_locked());
            CHECK(std::fabs(est_wall - true_wall) < 0.0005);
            if (prev_wall > 0.0) {
                const double dt = est_wall - prev_wall;
                CHECK(std::fabs(dt - 266.0 * 0.000125) < 0.0005);
            }
        }
        prev_wall = est_wall;
        const uint32_t next_ticks = ticks + 266u;
        if (next_ticks < ticks) crossed = true;
        ticks = next_ticks;
    }
    CHECK(crossed);
}

void test_wall_clock_ntp_step_and_slew() {
    kv2::detail::SensorClockSync sync;
    double wall_offset = 1796593000.0;
    const double mono_base = 3000.0;
    uint32_t ticks = 1000u;

    for (int i = 0; i < 300; ++i) {
        if (i == 100) wall_offset += 3.500;  /* +3.5 s forward NTP step */
        if (i == 200) wall_offset -= 2.250;  /* -2.25 s backward NTP step */

        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        const double jitter = (i % 4 == 0) ? 0.0 : 0.001;
        const double host_mono = mono_base + hw_elapsed + jitter;
        const double host_real = wall_offset + host_mono;

        sync.observe(ticks, host_mono, host_real);

        if (i >= 20) {
            CHECK(sync.is_locked());
            const double est_wall = sync.map_depth_capture_sec(ticks);
            const double expected_wall = wall_offset + mono_base + hw_elapsed;
            CHECK(std::fabs(est_wall - expected_wall) < 0.0005);
        }
        ticks += 266u;
    }
    /* Monotonic skew must remain near zero despite huge wall-clock steps. */
    CHECK(std::fabs(sync.skew()) < 20e-6);
}

void test_exposure_anchors_and_latency_offset() {
    kv2::detail::SensorClockSync sync;
    const double epoch_base = 1796594000.0;
    const double mono_base  = 4000.0;
    uint32_t ticks = 2000u;

    for (int i = 0; i < 30; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        sync.observe(ticks, mono_base + hw_elapsed, epoch_base + hw_elapsed);
        ticks += 266u;
    }
    CHECK(sync.is_locked());

    const uint32_t q_ticks = ticks - 266u;
    const float exp_ms = 20.0f;

    const double t_end   = sync.map_rgb_capture_sec(q_ticks, exp_ms, KV2_EXPOSURE_ANCHOR_END, 0.0);
    const double t_mid   = sync.map_rgb_capture_sec(q_ticks, exp_ms, KV2_EXPOSURE_ANCHOR_MID, 0.0);
    const double t_start = sync.map_rgb_capture_sec(q_ticks, exp_ms, KV2_EXPOSURE_ANCHOR_START, 0.0);

    /* IEEE-754 double at ~1.8e9 s has ULP ~2.38e-7 s (0.24 us), so 1e-6 s (1 us) is exact to a few ULPs. */
    CHECK(std::fabs((t_end - t_mid) - 0.010) < 1e-6);
    CHECK(std::fabs((t_end - t_start) - 0.020) < 1e-6);
    CHECK(std::fabs((t_mid - t_start) - 0.010) < 1e-6);

    /* Explicit latency calibration offset */
    const double t_mid_cal = sync.map_rgb_capture_sec(q_ticks, exp_ms, KV2_EXPOSURE_ANCHOR_MID, -0.0085);
    CHECK(std::fabs((t_mid_cal - t_mid) - (-0.0085)) < 1e-6);

    /* Invalid exposure anchor falls back to MID */
    const double t_fallback = sync.map_rgb_capture_sec(q_ticks, exp_ms, 999, 0.0);
    CHECK(std::fabs(t_fallback - t_mid) < 1e-6);

    /* NaN / negative exposure and NaN latency offset safely clamp to 0.0 */
    const float nan_f = std::numeric_limits<float>::quiet_NaN();
    const double nan_d = std::numeric_limits<double>::quiet_NaN();
    const double t_san_neg = sync.map_rgb_capture_sec(q_ticks, -5.0f, KV2_EXPOSURE_ANCHOR_MID, 0.0);
    const double t_san_nan = sync.map_rgb_capture_sec(q_ticks, nan_f, KV2_EXPOSURE_ANCHOR_MID, nan_d);
    CHECK(std::isfinite(t_san_neg) && std::fabs(t_san_neg - t_end) < 1e-6);
    CHECK(std::isfinite(t_san_nan) && std::fabs(t_san_nan - t_end) < 1e-6);
}

void test_glitch_rejection_and_sensor_reset_recovery() {
    kv2::detail::SensorClockSync sync;
    const double epoch_base = 1796595000.0;
    const double mono_base  = 6000.0;
    uint32_t ticks = 500000u;

    for (int i = 0; i < 60; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        sync.observe(ticks, mono_base + hw_elapsed, epoch_base + hw_elapsed);
        ticks += 266u;
    }
    CHECK(sync.is_locked());

    /* Inject 1-frame corrupted backward jump to tick=0 */
    const double t_glitch = 60.0 * (266.0 * 0.000125);
    sync.observe(0u, mono_base + t_glitch, epoch_base + t_glitch);
    CHECK(sync.is_locked());

    /* Next normal frame must still align accurately with zero corruption */
    const double t_next = 61.0 * (266.0 * 0.000125);
    ticks += 266u;
    sync.observe(ticks, mono_base + t_next, epoch_base + t_next);
    CHECK(sync.is_locked());
    CHECK(std::fabs(sync.map_depth_capture_sec(ticks) - (epoch_base + t_next)) < 0.0005);

    /* Inject 1-frame corrupted forward jump (+200000 ticks = +25 s) */
    const double t_glitch2 = 62.0 * (266.0 * 0.000125);
    sync.observe(ticks + 200000u, mono_base + t_glitch2, epoch_base + t_glitch2);
    CHECK(sync.is_locked());

    /* Now simulate a genuine Kinect hardware reboot: ticks restart from 266, 533, 800... */
    uint32_t reboot_ticks = 266u;
    for (int j = 0; j < 25; ++j) {
        const double t_cur = (63 + j) * (266.0 * 0.000125);
        sync.observe(reboot_ticks, mono_base + t_cur, epoch_base + t_cur);
        if (j >= 20) {
            CHECK(sync.is_locked());
            const double est = sync.map_depth_capture_sec(reboot_ticks);
            CHECK(std::fabs(est - (epoch_base + t_cur)) < 0.0005);
        }
        reboot_ticks += 266u;
    }
}

void test_15hz_and_dropped_frames_and_duplicates() {
    kv2::detail::SensorClockSync sync;
    const double epoch_base = 1796596000.0;
    const double mono_base  = 7000.0;
    uint32_t ticks = 10000u;
    double elapsed = 0.0;

    for (int i = 0; i < 90; ++i) {
        /* 15 Hz baseline (533 ticks), with occasional dropped frames (1066 or 1599 ticks) */
        const uint32_t step = (i % 13 == 0 && i > 0) ? 1066u : ((i % 29 == 0 && i > 0) ? 1599u : 533u);
        ticks += step;
        elapsed += static_cast<double>(step) * 0.000125;
        const double jitter = (i % 3 == 0) ? 0.0 : 0.002;
        sync.observe(ticks, mono_base + elapsed + jitter, epoch_base + elapsed + jitter);
        /* Duplicate observation (e.g. IR + Depth sharing tick) must not break count or accuracy */
        sync.observe(ticks, mono_base + elapsed + jitter + 0.0005, epoch_base + elapsed + jitter + 0.0005);

        if (i >= 20) {
            CHECK(sync.is_locked());
            CHECK(std::fabs(sync.map_depth_capture_sec(ticks) - (epoch_base + elapsed)) < 0.0005);
        }
    }
}

void test_immature_bucket_spike_immunity() {
    kv2::detail::SensorClockSync sync;
    const double epoch_base = 1796597000.0;
    const double mono_base  = 8000.0;
    uint32_t ticks = 4000u;

    /* 2 clean seconds (60 frames), then frame 0 of second 3 has a 25 ms jitter spike */
    for (int i = 0; i < 65; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        const double jitter = (i == 61) ? 0.025 : 0.0;
        sync.observe(ticks, mono_base + hw_elapsed + jitter, epoch_base + hw_elapsed + jitter);
        if (i == 61) {
            CHECK(std::fabs(sync.skew()) < 5e-6);
            CHECK(std::fabs(sync.map_depth_capture_sec(ticks) - (epoch_base + hw_elapsed)) < 0.0002);
        }
        ticks += 266u;
    }
}

void test_sustained_late_shift_and_host_clock_sampler() {
    /* Verify live sample_host_clocks() returns plausible finite Unix epoch + monotonic timestamps */
    const auto s0 = kv2::detail::sample_host_clocks();
    const auto s1 = kv2::detail::sample_host_clocks();
    CHECK(std::isfinite(s0.mono_sec) && std::isfinite(s0.real_sec));
    CHECK(s0.real_sec > 1577836800.0); /* > 2020-01-01T00:00:00Z */
    CHECK(s1.mono_sec >= s0.mono_sec);

    /* Simulate a sustained +1.0 s late shift (e.g. host suspend/resume pause) */
    kv2::detail::SensorClockSync sync;
    const double epoch_base = 1796598000.0;
    const double mono_base  = 9000.0;
    uint32_t ticks = 8000u;

    for (int i = 0; i < 40; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        sync.observe(ticks, mono_base + hw_elapsed, epoch_base + hw_elapsed);
        ticks += 266u;
    }
    CHECK(sync.is_locked());

    /* Inject persistent +1.0 s shift for 30 frames */
    for (int i = 40; i < 70; ++i) {
        const double hw_elapsed = static_cast<double>(i) * (266.0 * 0.000125);
        const double shifted_mono = mono_base + hw_elapsed + 1.0;
        const double shifted_real = epoch_base + hw_elapsed + 1.0;
        sync.observe(ticks, shifted_mono, shifted_real);
        if (i >= 65) {
            CHECK(sync.is_locked());
            CHECK(std::fabs(sync.map_depth_capture_sec(ticks) - shifted_real) < 0.0005);
        }
        ticks += 266u;
    }
}

std::vector<unsigned char> build_synthetic_rgb_packet(
    uint32_t seq,
    uint32_t ts_ticks,
    float exposure_ms,
    size_t jpeg_payload_bytes,
    uint32_t filler_len = 16u
) {
    const size_t total =
        sizeof(kv2::detail::RawRgbPacketHeader) + jpeg_payload_bytes + filler_len +
        sizeof(kv2::detail::RawRgbPacketFooter);
    std::vector<unsigned char> pkt(total, 0x5Au);

    kv2::detail::RawRgbPacketHeader hdr{};
    hdr.sequence = seq;
    hdr.magic_header = 0x42424242u;
    std::memcpy(pkt.data(), &hdr, sizeof(hdr));

    /* Put JPEG SOI/EOI markers inside payload */
    const size_t jpeg_off = sizeof(hdr);
    pkt[jpeg_off + 0] = 0xFFu;
    pkt[jpeg_off + 1] = 0xD8u;
    pkt[jpeg_off + jpeg_payload_bytes - 2] = 0xFFu;
    pkt[jpeg_off + jpeg_payload_bytes - 1] = 0xD9u;

    kv2::detail::RawRgbPacketFooter ftr{};
    ftr.magic_header = 0x39393939u;
    ftr.sequence = seq;
    ftr.filler_length = filler_len;
    ftr.timestamp = ts_ticks;
    ftr.exposure = exposure_ms;
    ftr.gain = 1.0f;
    ftr.magic_footer = 0x42424242u;
    ftr.packet_size = static_cast<uint32_t>(total);
    ftr.gamma = 2.2f;
    std::memcpy(pkt.data() + total - sizeof(ftr), &ftr, sizeof(ftr));
    return pkt;
}

std::vector<unsigned char> build_synthetic_depth_subpacket(
    uint32_t seq,
    uint32_t subseq,
    uint32_t ts_ticks,
    uint32_t footer_len = static_cast<uint32_t>(kv2::detail::IrPacketTapCore::kSubPacketImageBytes)
) {
    const size_t total = kv2::detail::IrPacketTapCore::kSubPacketTotalBytes;
    std::vector<unsigned char> pkt(total, 0x11u);
    kv2::detail::RawDepthSubPacketFooter ftr{};
    ftr.magic0 = 0x00000000u;
    ftr.magic1 = 0x00000009u;
    ftr.timestamp = ts_ticks;
    ftr.sequence = seq;
    ftr.subsequence = subseq;
    ftr.length = footer_len;
    std::memcpy(pkt.data() + kv2::detail::IrPacketTapCore::kSubPacketImageBytes, &ftr, sizeof(ftr));
    return pkt;
}

void test_rgb_packet_tap_wire_parity() {
    kv2::detail::RgbPacketTapCore tap;

    /* 1. Single-chunk delivery */
    auto pkt1 = build_synthetic_rgb_packet(10u, 123456u, 16.25f, 4096u);
    uint32_t ts = 0, seq = 0;
    float exp_ms = 0.0f;
    CHECK(tap.feed(pkt1.data(), pkt1.size(), &ts, &exp_ms, &seq));
    CHECK(ts == 123456u);
    CHECK(seq == 10u);
    CHECK(std::fabs(exp_ms - 16.25f) < 1e-5f);

    /* 2. Multi-chunk delivery splitting BOTH the 8-byte header AND the 56-byte footer across chunk boundaries */
    auto pkt2 = build_synthetic_rgb_packet(11u, 123722u, 22.5f, 2000u);
    const size_t cuts[] = {
        3u,                        /* splits 8-byte header */
        5u,                        /* completes 8-byte header */
        pkt2.size() - 8u - 40u,    /* lands inside 56-byte footer (16 bytes into footer) */
        20u,                       /* middle of footer */
        20u                        /* final 20 bytes completing footer */
    };
    size_t off = 0;
    for (size_t c = 0; c < 5; ++c) {
        const bool got = tap.feed(pkt2.data() + off, cuts[c], &ts, &exp_ms, &seq);
        off += cuts[c];
        if (c < 4) {
            CHECK(!got);
        } else {
            CHECK(got);
            CHECK(ts == 123722u);
            CHECK(seq == 11u);
            CHECK(std::fabs(exp_ms - 22.5f) < 1e-5f);
        }
    }
    CHECK(off == pkt2.size());

    /* 3. Sequence mismatch rejection & clean recovery on next packet */
    auto bad_pkt = build_synthetic_rgb_packet(12u, 999999u, 10.0f, 1024u);
    /* Corrupt header sequence */
    uint32_t wrong_seq = 99u;
    std::memcpy(bad_pkt.data(), &wrong_seq, sizeof(wrong_seq));
    CHECK(!tap.feed(bad_pkt.data(), bad_pkt.size(), &ts, &exp_ms, &seq));

    auto pkt3 = build_synthetic_rgb_packet(13u, 123988u, 8.0f, 1024u);
    CHECK(tap.feed(pkt3.data(), pkt3.size(), &ts, &exp_ms, &seq));
    CHECK(ts == 123988u && seq == 13u);

    /* 4. Overflow (> 2 MB) resets cleanly without poisoning subsequent frame */
    std::vector<unsigned char> huge(kv2::detail::RgbPacketTapCore::kMaxRgbPacketBytes + 64u, 0xAAu);
    CHECK(!tap.feed(huge.data(), huge.size(), &ts, &exp_ms, &seq));
    auto pkt4 = build_synthetic_rgb_packet(14u, 124254u, 12.0f, 512u);
    CHECK(tap.feed(pkt4.data(), pkt4.size(), &ts, &exp_ms, &seq));
    CHECK(ts == 124254u && seq == 14u);
}

void test_ir_packet_tap_wire_parity() {
    kv2::detail::IrPacketTapCore tap;
    uint32_t ts = 0, seq = 0, sub = 0;
    bool emitted_prev = false;

    /* Feed sequence 100 (subsequences 0..9) using realistic 33792-byte USB 3.0 iso chunks */
    constexpr size_t kIsoChunk = 33792u;
    for (uint32_t s = 0; s < 10u; ++s) {
        auto subpkt = build_synthetic_depth_subpacket(100u, s, 500000u);
        size_t off = 0;
        bool triggered = false;
        while (off < subpkt.size()) {
            const size_t n = std::min(kIsoChunk, subpkt.size() - off);
            if (tap.feed(subpkt.data() + off, n, &ts, &seq, &sub, &emitted_prev)) {
                triggered = true;
            }
            off += n;
        }
        if (s == 0u) {
            CHECK(triggered);
            CHECK(ts == 500000u && seq == 100u && sub == 0u);
            CHECK(!emitted_prev);
        } else {
            CHECK(!triggered);
        }
    }

    /* Feed sequence 101 sub=0 with the 152-byte footer split across two chunks (100 + 52 bytes) */
    auto sub101_0 = build_synthetic_depth_subpacket(101u, 0u, 500266u);
    const size_t split_point = sub101_0.size() - 52u;
    CHECK(!tap.feed(sub101_0.data(), split_point, &ts, &seq, &sub, &emitted_prev));
    CHECK(tap.feed(sub101_0.data() + split_point, 52u, &ts, &seq, &sub, &emitted_prev));
    CHECK(ts == 500266u && seq == 101u && sub == 0u);
    CHECK(emitted_prev); /* All 10 subsequences (0x3ff) of sequence 100 were complete */

    /* Test zero-length iso boundary resync after partial garbage + missing subpackets */
    std::vector<unsigned char> partial(10000u, 0x33u);
    CHECK(!tap.feed(partial.data(), partial.size(), &ts, &seq, &sub, &emitted_prev));
    CHECK(!tap.feed(nullptr, 0u, &ts, &seq, &sub, &emitted_prev)); /* resync wb_len_ = 0 */

    /* Bad footer.length rejected cleanly */
    auto bad_sub = build_synthetic_depth_subpacket(102u, 0u, 500532u, 12345u);
    CHECK(!tap.feed(bad_sub.data(), bad_sub.size(), &ts, &seq, &sub, &emitted_prev));

    /* Next valid sequence 102 sub=0 succeeds, emitted_prev=false because seq 101 was incomplete */
    auto sub102_0 = build_synthetic_depth_subpacket(102u, 0u, 500532u);
    CHECK(tap.feed(sub102_0.data(), sub102_0.size(), &ts, &seq, &sub, &emitted_prev));
    CHECK(ts == 500532u && seq == 102u && sub == 0u);
    CHECK(!emitted_prev);
}

void test_physical_readout_offsets_and_dual_stream_parity() {
    kv2::detail::SensorClockSync rgb_sync(kv2::detail::make_rgb_clock_sync_config());
    kv2::detail::SensorClockSync depth_sync(kv2::detail::make_depth_clock_sync_config());
    kv2::detail::RgbPacketTapCore rgb_tap;
    kv2::detail::IrPacketTapCore  ir_tap;

    CHECK(std::fabs(rgb_sync.capture_readout_offset_sec() - kv2::detail::kDefaultRgbReadoutOffsetSec) < 1e-12);
    CHECK(std::fabs(depth_sync.capture_readout_offset_sec() - kv2::detail::kDefaultDepthTofReadoutOffsetSec) < 1e-12);

    std::mt19937 rng(777);
    std::uniform_real_distribution<double> usb_jitter(0.0, 0.0025); /* 0..2.5 ms USB scheduling jitter */

    const double epoch_base = 1796600000.0;
    const double mono_base  = 20000.0;
    const double true_skew  = +80e-6; /* +80 ppm crystal skew */
    const double frame_dt   = 1.0 / 30.0; /* exact 30.0 Hz physical cadence */

    uint32_t rgb_ticks_base   = 200000u;
    uint32_t depth_ticks_base = 200000u;

    double max_rgb_err = 0.0;
    double max_depth_err = 0.0;
    double max_cross_modal_diff = 0.0;

    /* Simulate 180 frames (6 seconds) where both sensors observe the same physical event t_event(k).
     * Exposure switches from 8.0 ms to 24.0 ms at frame 90 to verify per-frame exposure tracking. */
    for (int k = 0; k < 180; ++k) {
        const float exp_ms = (k < 90) ? 8.0f : 24.0f;
        const double t_event_elapsed = static_cast<double>(k) * frame_dt * (1.0 + true_skew);
        const double t_event_mono = mono_base + t_event_elapsed;
        const double t_event_real = epoch_base + t_event_elapsed;

        /* --- RGB physical timeline ---
         * Center-row mid-exposure is at t_event.
         * Center-row exposure ends at t_event + 0.5 * exp_ms.
         * Bottom-row readout + USB bulk completes kDefaultRgbReadoutOffsetSec (17.0 ms) later + jitter.
         * Hardware ticks advance proportionally to bottom-row readout completion time in sensor clock. */
        const double rgb_hw_sec = static_cast<double>(k) * frame_dt + 0.5 * (exp_ms * 1e-3);
        const uint32_t rgb_ticks = rgb_ticks_base + static_cast<uint32_t>(std::llround(rgb_hw_sec / 0.000125));
        const double rgb_jitter = (k % 8 == 0) ? 0.0 : usb_jitter(rng);
        const double rgb_usb_mono =
            t_event_mono + 0.5 * (exp_ms * 1e-3) * (1.0 + true_skew) +
            kv2::detail::kDefaultRgbReadoutOffsetSec + rgb_jitter;
        const double rgb_usb_real = epoch_base + (rgb_usb_mono - mono_base);

        auto rgb_pkt = build_synthetic_rgb_packet(static_cast<uint32_t>(k + 1), rgb_ticks, exp_ms, 1024u);
        uint32_t parsed_rgb_ts = 0;
        float parsed_exp = 0.0f;
        CHECK(rgb_tap.feed(rgb_pkt.data(), rgb_pkt.size(), &parsed_rgb_ts, &parsed_exp));
        rgb_sync.observe(parsed_rgb_ts, rgb_usb_mono, rgb_usb_real);

        /* --- Depth/IR physical timeline ---
         * Frame k ToF burst is centered at t_event(k).
         * DepthPacketStreamParser emits frame k when sub=0 of frame k+1 arrives over USB iso
         * at t_event(k) + kDefaultDepthTofReadoutOffsetSec (27.8333 ms) + jitter, stamping frame k
         * with footer(k+1, sub=0).timestamp. */
        const double depth_next_hw_sec = static_cast<double>(k + 1) * frame_dt;
        const uint32_t depth_next_ticks =
            depth_ticks_base + static_cast<uint32_t>(std::llround(depth_next_hw_sec / 0.000125));
        const double depth_jitter = (k % 8 == 0) ? 0.0 : usb_jitter(rng);
        const double depth_usb_mono =
            t_event_mono + kv2::detail::kDefaultDepthTofReadoutOffsetSec + depth_jitter;
        const double depth_usb_real = epoch_base + (depth_usb_mono - mono_base);

        auto depth_sub0 = build_synthetic_depth_subpacket(static_cast<uint32_t>(k + 2), 0u, depth_next_ticks);
        uint32_t parsed_ir_ts = 0;
        CHECK(ir_tap.feed(depth_sub0.data(), depth_sub0.size(), &parsed_ir_ts));
        depth_sync.observe(parsed_ir_ts, depth_usb_mono, depth_usb_real);

        if (k >= 30) {
            CHECK(rgb_sync.is_locked());
            CHECK(depth_sync.is_locked());

            const double t_rgb_mid = rgb_sync.map_rgb_capture_sec(
                parsed_rgb_ts, parsed_exp, KV2_EXPOSURE_ANCHOR_MID, 0.0);
            const double t_rgb_end = rgb_sync.map_rgb_capture_sec(
                parsed_rgb_ts, parsed_exp, KV2_EXPOSURE_ANCHOR_END, 0.0);
            const double t_rgb_start = rgb_sync.map_rgb_capture_sec(
                parsed_rgb_ts, parsed_exp, KV2_EXPOSURE_ANCHOR_START, 0.0);
            const double t_depth_mid = depth_sync.map_depth_capture_sec(parsed_ir_ts);

            /* Verify anchor ordering and exposure spacing */
            CHECK(std::fabs((t_rgb_end - t_rgb_mid) - 0.5 * (exp_ms * 1e-3)) < 1e-6);
            CHECK(std::fabs((t_rgb_end - t_rgb_start) - (exp_ms * 1e-3)) < 1e-6);

            /* Verify physical readout offset was subtracted relative to raw USB arrival floor */
            const double t_rgb_usb_floor = rgb_sync.map_to_wall_sec(parsed_rgb_ts);
            const double t_depth_usb_floor = depth_sync.map_to_wall_sec(parsed_ir_ts);
            CHECK(std::fabs((t_rgb_usb_floor - t_rgb_end) - kv2::detail::kDefaultRgbReadoutOffsetSec) < 1e-6);
            CHECK(std::fabs((t_depth_usb_floor - t_depth_mid) - kv2::detail::kDefaultDepthTofReadoutOffsetSec) < 1e-6);

            const double rgb_err = std::fabs(t_rgb_mid - t_event_real);
            const double depth_err = std::fabs(t_depth_mid - t_event_real);
            const double cross_diff = std::fabs(t_rgb_mid - t_depth_mid);
            if (rgb_err > max_rgb_err) max_rgb_err = rgb_err;
            if (depth_err > max_depth_err) max_depth_err = depth_err;
            if (cross_diff > max_cross_modal_diff) max_cross_modal_diff = cross_diff;
        }
    }

    CHECK(max_rgb_err < 0.0005);          /* < 0.5 ms vs true optical event */
    CHECK(max_depth_err < 0.0005);        /* < 0.5 ms vs true optical event */
    CHECK(max_cross_modal_diff < 0.0005); /* < 0.5 ms RGB-to-Depth inter-stream parity */
}

} /* namespace */

int main() {
    test_abi_layout();
    test_jitter_rejection_and_lock();
    test_long_duration_skew_compensation(+150.0);
    test_long_duration_skew_compensation(-150.0);
    test_uint32_tick_wraparound();
    test_wall_clock_ntp_step_and_slew();
    test_exposure_anchors_and_latency_offset();
    test_glitch_rejection_and_sensor_reset_recovery();
    test_15hz_and_dropped_frames_and_duplicates();
    test_immature_bucket_spike_immunity();
    test_sustained_late_shift_and_host_clock_sampler();
    test_rgb_packet_tap_wire_parity();
    test_ir_packet_tap_wire_parity();
    test_physical_readout_offsets_and_dual_stream_parity();

    if (g_failures > 0) {
        std::fprintf(stderr, "RESULT: %d CLOCK SYNC TEST FAILURE(S).\n", g_failures);
        return 1;
    }
    std::printf("RESULT: ALL CLOCK SYNC UNIT TESTS PASSED.\n");
    return 0;
}
