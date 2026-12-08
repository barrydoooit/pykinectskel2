#ifndef KINECTV2_CLOCK_SYNC_HPP_
#define KINECTV2_CLOCK_SYNC_HPP_

#include "kinectv2_sdk.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <vector>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#endif

namespace kv2 {
namespace detail {

constexpr double kKinectTickPeriodSec = 0.000125; /* 0.125 ms per hardware tick (8000 Hz) */

/* Physical Kinect v2 RGB rolling-shutter + USB 3.0 bulk readout offsets:
 * - 1080p30 CMOS sensor active readout spans ~1080/1125 * 33.333 ms = 32.0 ms.
 * - Center row (y=540) finishes optical exposure 0.5 * 32.0 ms = 16.0 ms before bottom row
 *   readout / JPEG EOI footer generation.
 * - USB 3.0 SuperSpeed bulk flush of ~200 KB JPEG adds ~1.0 ms before RgbParserTap receives
 *   the packet footer.
 * Total offset from RGB USB footer arrival back to center-row optical exposure END: 17.0 ms. */
constexpr double kRgbRollingShutterReadoutSec = 0.032;
constexpr double kRgbUsbBulkTailSec           = 0.001;
constexpr double kDefaultRgbReadoutOffsetSec  = 0.5 * kRgbRollingShutterReadoutSec + kRgbUsbBulkTailSec;

/* Physical Kinect v2 Depth/IR ToF burst + libfreenect2 DepthPacketStreamParser readout offsets:
 * - Depth/IR hardware runs at a fixed 30.0 Hz cycle (33.333 ms period).
 * - Each depth frame acquires 10 raw ToF sub-frames (9 active phase + 1 ambient) over ~14.0 ms,
 *   placing the true ToF optical capture midpoint ~7.0 ms after frame start.
 * - Subpacket 0 readout + USB 3.0 isochronous transfer takes ~1.5 ms.
 * - Upstream libfreenect2 DepthPacketStreamParser emits frame S only when subpacket 0 of frame S+1
 *   arrives and assigns packet.timestamp = footer(S+1, sub=0).timestamp.
 * Total offset from IrParserTap (S+1, sub=0) arrival back to frame S ToF capture midpoint:
 *   33.3333 ms - 7.0 ms + 1.5 ms = 27.8333 ms. */
constexpr double kDepthFramePeriodSec             = 1.0 / 30.0;
constexpr double kDepthTofBurstDurationSec        = 0.014;
constexpr double kDepthSub0ReadoutUsbSec          = 0.0015;
constexpr double kDefaultDepthTofReadoutOffsetSec =
    kDepthFramePeriodSec - 0.5 * kDepthTofBurstDurationSec + kDepthSub0ReadoutUsbSec;

/* Exact Kinect v2 USB wire packet headers/footers matching libfreenect2 parsers. */
#pragma pack(push, 1)
struct RawRgbPacketHeader {
    uint32_t sequence;
    uint32_t magic_header; /* 0x42424242 ('BBBB') */
};

struct RawRgbPacketFooter {
    uint32_t magic_header;  /* 0x39393939 ('9999') */
    uint32_t sequence;
    uint32_t filler_length;
    uint32_t unknown1;
    uint32_t unknown2;
    uint32_t timestamp;     /* 0.125 ms ticks */
    float    exposure;      /* ms (0.5 .. ~60.0) */
    float    gain;
    uint32_t magic_footer;  /* 0x42424242 ('BBBB') */
    uint32_t packet_size;
    float    gamma;
    uint32_t unknown4[3];
};

struct RawDepthSubPacketFooter {
    uint32_t magic0;
    uint32_t magic1;
    uint32_t timestamp;     /* 0.125 ms ticks */
    uint32_t sequence;
    uint32_t subsequence;   /* 0..9 */
    uint32_t length;        /* 512 * 424 * 11 / 8 = 298496 */
    uint32_t fields[32];
};
#pragma pack(pop)

static_assert(sizeof(RawRgbPacketHeader) == 8, "RawRgbPacketHeader must be 8 bytes");
static_assert(sizeof(RawRgbPacketFooter) == 56, "RawRgbPacketFooter must be 56 bytes");
static_assert(sizeof(RawDepthSubPacketFooter) == 152, "RawDepthSubPacketFooter must be 152 bytes");

struct HostClockSample {
    double mono_sec = 0.0; /* Host monotonic clock (CLOCK_MONOTONIC / QPC) in seconds */
    double real_sec = 0.0; /* Host wall-clock Unix epoch (CLOCK_REALTIME / time.time()) in seconds */
};

/* Sample paired monotonic and wall-clock timestamps using a bracketed read to keep
 * pairing error below ~1 microsecond on both Linux (vDSO) and Windows (QPC + precise FILETIME). */
inline HostClockSample sample_host_clocks() {
    auto m0 = std::chrono::steady_clock::now();
#ifdef _WIN32
    using GetPreciseFtFn = void (WINAPI *)(LPFILETIME);
    static const GetPreciseFtFn kPreciseFt = []() -> GetPreciseFtFn {
        HMODULE k32 = GetModuleHandleW(L"kernel32.dll");
        return k32 ? reinterpret_cast<GetPreciseFtFn>(
            GetProcAddress(k32, "GetSystemTimePreciseAsFileTime")) : nullptr;
    }();
    FILETIME ft{};
    if (kPreciseFt) {
        kPreciseFt(&ft);
    } else {
        GetSystemTimeAsFileTime(&ft);
    }
    auto m1 = std::chrono::steady_clock::now();
    constexpr uint64_t kWinToUnixEpoch100ns = 116444736000000000ULL;
    uint64_t ft100ns = (static_cast<uint64_t>(ft.dwHighDateTime) << 32) |
                       static_cast<uint64_t>(ft.dwLowDateTime);
    double real_sec = (ft100ns >= kWinToUnixEpoch100ns)
        ? static_cast<double>(ft100ns - kWinToUnixEpoch100ns) * 1e-7
        : 0.0;
#else
    auto r  = std::chrono::system_clock::now();
    auto m1 = std::chrono::steady_clock::now();
    double real_sec = std::chrono::duration<double>(r.time_since_epoch()).count();
#endif
    double m0_sec = std::chrono::duration<double>(m0.time_since_epoch()).count();
    double m1_sec = std::chrono::duration<double>(m1.time_since_epoch()).count();
    return HostClockSample{0.5 * (m0_sec + m1_sec), real_sec};
}

inline double exposure_anchor_factor(int32_t anchor) {
    switch (anchor) {
        case KV2_EXPOSURE_ANCHOR_START: return 1.0;
        case KV2_EXPOSURE_ANCHOR_END:   return 0.0;
        case KV2_EXPOSURE_ANCHOR_MID:
        default:                        return 0.5;
    }
}

struct ClockSyncConfig {
    double tick_period_sec            = kKinectTickPeriodSec; /* 0.125 ms/tick */
    double window_sec                 = 60.0;  /* Sliding lower-envelope window duration */
    double bucket_sec                 = 1.0;   /* Time-bucket width for minimum-delay points */
    double min_skew_span_sec          = 2.0;   /* Minimum hardware span before estimating skew */
    double max_abs_skew               = 0.001; /* Maximum plausible crystal skew (±1000 ppm) */
    size_t min_lock_samples           = 15;    /* Minimum valid frames before reporting locked */
    double outlier_step_sec           = 0.050; /* Early jump threshold for glitch/reset gating (50 ms) */
    size_t reset_confirm_frames       = 3;     /* Consecutive consistent shifted frames to confirm reset */
    double high_step_sec              = 0.250; /* Sustained late shift threshold (e.g., suspend/resume) */
    size_t high_confirm_frames        = 10;    /* Consecutive consistent late frames to trigger re-lock */
    double high_pair_tol_sec          = 0.020; /* Inter-frame consistency tolerance for late shift */
    double wall_step_snap_sec         = 0.005; /* Immediate wall-offset snap on NTP step (> 5 ms) */
    double wall_ema_alpha             = 0.10;  /* Low-pass smoothing for sub-ms wall/mono pairing */
    double capture_readout_offset_sec = 0.0;   /* Physical readout-to-USB offset subtracted on capture mapping */
};

inline ClockSyncConfig make_rgb_clock_sync_config() {
    ClockSyncConfig cfg{};
    cfg.capture_readout_offset_sec = kDefaultRgbReadoutOffsetSec;
    return cfg;
}

inline ClockSyncConfig make_depth_clock_sync_config() {
    ClockSyncConfig cfg{};
    cfg.capture_readout_offset_sec = kDefaultDepthTofReadoutOffsetSec;
    return cfg;
}

/*
 * Zero-allocation USB bulk stream parser tap mirroring libfreenect2::RgbPacketStreamParser.
 * Tracks only the 8-byte header, a rolling 56-byte footer tail, and byte count in O(1) time
 * per USB bulk transfer so host timestamps are captured before JPEG decoding or queue wait.
 */
class RgbPacketTapCore {
public:
    static constexpr size_t   kMaxRgbPacketBytes = 2u * 1024u * 1024u;
    static constexpr uint32_t kFooterMagicHeader = 0x39393939u; /* '9999' */
    static constexpr uint32_t kFooterMagicFooter = 0x42424242u; /* 'BBBB' */

    void reset() {
        accum_len_ = 0;
    }

    bool feed(
        const unsigned char* buffer,
        size_t length,
        uint32_t* out_timestamp,
        float* out_exposure = nullptr,
        uint32_t* out_sequence = nullptr
    ) {
        if (length == 0) {
            return false;
        }
        if (!buffer) {
            accum_len_ = 0;
            return false;
        }
        if (length > kMaxRgbPacketBytes || accum_len_ > kMaxRgbPacketBytes - length) {
            accum_len_ = 0;
            return false;
        }

        if (accum_len_ < sizeof(RawRgbPacketHeader)) {
            const size_t take = std::min(length, sizeof(RawRgbPacketHeader) - accum_len_);
            std::memcpy(header_buf_ + accum_len_, buffer, take);
        }

        constexpr size_t kFooterSize = sizeof(RawRgbPacketFooter);
        if (length >= kFooterSize) {
            std::memcpy(tail_buf_, buffer + (length - kFooterSize), kFooterSize);
        } else {
            const size_t keep = std::min(accum_len_, kFooterSize - length);
            if (keep > 0) {
                const size_t src_off = (accum_len_ >= kFooterSize)
                    ? (kFooterSize - keep)
                    : (accum_len_ - keep);
                std::memmove(tail_buf_, tail_buf_ + src_off, keep);
            }
            std::memcpy(tail_buf_ + keep, buffer, length);
        }
        accum_len_ += length;

        if (accum_len_ <= sizeof(RawRgbPacketHeader) + sizeof(RawRgbPacketFooter)) {
            return false;
        }

        RawRgbPacketFooter footer{};
        std::memcpy(&footer, tail_buf_, sizeof(footer));
        if (footer.magic_header != kFooterMagicHeader || footer.magic_footer != kFooterMagicFooter) {
            return false;
        }

        RawRgbPacketHeader hdr{};
        std::memcpy(&hdr, header_buf_, sizeof(hdr));
        const size_t frame_len = accum_len_;
        accum_len_ = 0;

        if (frame_len != footer.packet_size || hdr.sequence != footer.sequence) {
            return false;
        }
        if (frame_len - sizeof(RawRgbPacketHeader) - sizeof(RawRgbPacketFooter) < footer.filler_length) {
            return false;
        }

        if (out_timestamp) *out_timestamp = footer.timestamp;
        if (out_exposure)  *out_exposure  = footer.exposure;
        if (out_sequence)  *out_sequence  = footer.sequence;
        return true;
    }

private:
    size_t        accum_len_ = 0;
    unsigned char header_buf_[sizeof(RawRgbPacketHeader)]{};
    unsigned char tail_buf_[sizeof(RawRgbPacketFooter)]{};
};

/*
 * Zero-allocation USB isochronous stream parser tap mirroring libfreenect2::DepthPacketStreamParser.
 * Tracks only the 152-byte rolling subpacket footer tail, subpacket byte count, and active
 * sequence/subsequence mask so host timestamps are captured at USB arrival before GPU/CPU ToF
 * phase unwrapping or AsyncPacketProcessor queueing.
 */
class IrPacketTapCore {
public:
    static constexpr size_t   kSubPacketImageBytes = 512u * 424u * 11u / 8u; /* 298496 */
    static constexpr size_t   kSubPacketTotalBytes = kSubPacketImageBytes + sizeof(RawDepthSubPacketFooter);
    static constexpr uint32_t kAllSubsequencesMask = 0x3ffu;

    void reset() {
        wb_len_ = 0;
        has_sequence_ = false;
        current_sequence_ = 0;
        current_subsequence_ = 0;
    }

    bool feed(
        const unsigned char* buffer,
        size_t length,
        uint32_t* out_timestamp,
        uint32_t* out_sequence = nullptr,
        uint32_t* out_subsequence = nullptr,
        bool* out_emitted_prev_frame = nullptr
    ) {
        if (out_emitted_prev_frame) *out_emitted_prev_frame = false;

        if (length == 0) {
            wb_len_ = 0;
            return false;
        }
        if (!buffer) {
            wb_len_ = 0;
            return false;
        }

        if (length > kSubPacketTotalBytes || wb_len_ > kSubPacketTotalBytes - length) {
            wb_len_ = 0;
            return false;
        }
        constexpr size_t kFooterSize = sizeof(RawDepthSubPacketFooter);
        if (length >= kFooterSize) {
            std::memcpy(tail_buf_, buffer + (length - kFooterSize), kFooterSize);
        } else {
            const size_t keep = std::min(wb_len_, kFooterSize - length);
            if (keep > 0) {
                const size_t src_off = (wb_len_ >= kFooterSize)
                    ? (kFooterSize - keep)
                    : (wb_len_ - keep);
                std::memmove(tail_buf_, tail_buf_ + src_off, keep);
            }
            std::memcpy(tail_buf_ + keep, buffer, length);
        }

        const size_t total = wb_len_ + length;
        if (total == kSubPacketTotalBytes) {
            wb_len_ = 0;
            RawDepthSubPacketFooter footer{};
            std::memcpy(&footer, tail_buf_, sizeof(footer));
            if (footer.length != kSubPacketImageBytes) {
                return false;
            }

            if (!has_sequence_ || current_sequence_ != footer.sequence) {
                const bool emitted_prev = has_sequence_ && (current_subsequence_ == kAllSubsequencesMask);
                if (out_emitted_prev_frame) *out_emitted_prev_frame = emitted_prev;
                has_sequence_ = true;
                current_sequence_ = footer.sequence;
                current_subsequence_ = 0;
                if (footer.subsequence < 10u) {
                    current_subsequence_ |= (1u << footer.subsequence);
                }
                if (out_timestamp)   *out_timestamp   = footer.timestamp;
                if (out_sequence)    *out_sequence    = footer.sequence;
                if (out_subsequence) *out_subsequence = footer.subsequence;
                return true;
            }

            if (footer.subsequence < 10u) {
                current_subsequence_ |= (1u << footer.subsequence);
            }
            return false;
        }

        if (total > kSubPacketTotalBytes) {
            wb_len_ = 0;
            return false;
        }

        wb_len_ = total;
        return false;
    }

private:
    size_t        wb_len_ = 0;
    bool          has_sequence_ = false;
    uint32_t      current_sequence_ = 0;
    uint32_t      current_subsequence_ = 0;
    unsigned char tail_buf_[sizeof(RawDepthSubPacketFooter)]{};
};

/*
 * Thread-safe sliding-window lower-convex-hull clock synchronizer (Option B).
 *
 * Models the one-sided arrival process:
 *   t_host_mono(i) = t_ref_mono + x(i) + intercept + skew * x(i) + jitter(i),  jitter(i) >= 0
 * where x(i) = (unwrapped_ticks(i) - ref_ticks) * 0.000125 s.
 *
 * Uses Moon/Skelly/Towsley lower convex hull over sliding 1-second minimum-residual buckets
 * to jointly reject asymmetric USB/OS scheduling jitter and track crystal clock drift, while
 * bridging monotonic host time to real calendar Unix epoch time (CLOCK_REALTIME) cleanly
 * across NTP slews and step jumps.
 */
class SensorClockSync {
public:
    explicit SensorClockSync(const ClockSyncConfig& cfg = ClockSyncConfig{}) : cfg_(cfg) {}

    void reset() {
        std::lock_guard<std::mutex> lk(mtx_);
        reset_locked(/*keep_wall_offset=*/false);
    }

    void observe(uint32_t raw_ticks, double host_mono_sec, double host_real_sec) {
        if (!std::isfinite(host_mono_sec) || !std::isfinite(host_real_sec)) {
            return;
        }
        std::lock_guard<std::mutex> lk(mtx_);
        update_wall_offset_locked(host_mono_sec, host_real_sec);

        if (!initialized_) {
            init_locked(raw_ticks, host_mono_sec);
            return;
        }

        const int32_t delta_ticks = static_cast<int32_t>(raw_ticks - last_raw_ticks_);
        if (delta_ticks == 0) {
            /* Duplicate timestamp (e.g., IR and Depth from the same hardware frame). */
            return;
        }

        const double max_small_backward_ticks = 5.0 / cfg_.tick_period_sec;
        if (delta_ticks < 0) {
            if (-static_cast<double>(delta_ticks) < max_small_backward_ticks) {
                /* Slightly out-of-order late callback; ignore for model fitting. */
                return;
            }
            /* Large negative delta indicates either a corrupted packet or hardware clock reset. */
            handle_reset_candidate_locked(raw_ticks, host_mono_sec);
            return;
        }

        const int64_t cand_unwrapped = unwrapped_ticks_ + static_cast<int64_t>(delta_ticks);
        const double x = static_cast<double>(cand_unwrapped) * cfg_.tick_period_sec;
        const double d = (host_mono_sec - ref_mono_sec_) - x;

        if (locked_) {
            const double d_pred = intercept_ + skew_ * x;
            const double err = d - d_pred;

            if (err < -cfg_.outlier_step_sec) {
                /* Physically impossible early arrival unless glitch or hardware clock reset. */
                handle_reset_candidate_locked(raw_ticks, host_mono_sec);
                return;
            }

            if (err > cfg_.high_step_sec) {
                if (handle_high_shift_candidate_locked(raw_ticks, host_mono_sec)) {
                    return;
                }
            } else {
                high_streak_ = 0;
            }
        }

        outlier_streak_ = 0;
        last_raw_ticks_ = raw_ticks;
        unwrapped_ticks_ = cand_unwrapped;
        ++sample_count_;

        insert_bucket_locked(x, d);
        refit_lower_envelope_locked();
        locked_ = (sample_count_ >= cfg_.min_lock_samples);
    }

    void observe(uint32_t raw_ticks, const HostClockSample& sample) {
        observe(raw_ticks, sample.mono_sec, sample.real_sec);
    }

    /* Raw synchronized host wall-clock arrival floor (without physical readout offset). */
    double map_to_wall_sec(uint32_t raw_ticks) const {
        std::lock_guard<std::mutex> lk(mtx_);
        double wall = 0.0;
        return try_map_to_wall_locked(raw_ticks, wall) ? wall : 0.0;
    }

    /* Depth/IR optical capture midpoint in host wall-clock Unix epoch seconds. */
    double map_depth_capture_sec(uint32_t raw_ticks) const {
        std::lock_guard<std::mutex> lk(mtx_);
        double base_wall = 0.0;
        if (!try_map_to_wall_locked(raw_ticks, base_wall)) {
            return 0.0;
        }
        return base_wall - cfg_.capture_readout_offset_sec;
    }

    /* RGB optical capture point (center-row exposure anchor) in host wall-clock Unix epoch seconds. */
    double map_rgb_capture_sec(
        uint32_t raw_ticks,
        float color_exposure_ms,
        int32_t exposure_anchor,
        double rgb_latency_offset_sec
    ) const {
        std::lock_guard<std::mutex> lk(mtx_);
        double base_wall = 0.0;
        if (!try_map_to_wall_locked(raw_ticks, base_wall)) {
            return 0.0;
        }
        const double exp_ms = (std::isfinite(color_exposure_ms) && color_exposure_ms > 0.0f)
            ? static_cast<double>(color_exposure_ms)
            : 0.0;
        const double factor = exposure_anchor_factor(exposure_anchor);
        const double extra = std::isfinite(rgb_latency_offset_sec) ? rgb_latency_offset_sec : 0.0;
        return base_wall - cfg_.capture_readout_offset_sec - factor * (exp_ms * 1e-3) + extra;
    }

    double capture_readout_offset_sec() const {
        return cfg_.capture_readout_offset_sec;
    }

    bool is_initialized() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return initialized_;
    }

    bool is_locked() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return locked_;
    }

    double skew() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return skew_;
    }

    size_t sample_count() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return sample_count_;
    }

private:
    struct Bucket {
        int64_t id    = 0;
        double  x     = 0.0;
        double  d     = 0.0;
        size_t  count = 0;
    };

    bool try_map_to_wall_locked(uint32_t raw_ticks, double& out_wall_sec) const {
        if (!initialized_ || !has_wall_offset_) {
            return false;
        }
        const int32_t rel_ticks = static_cast<int32_t>(raw_ticks - last_raw_ticks_);
        const int64_t query_unwrapped = unwrapped_ticks_ + static_cast<int64_t>(rel_ticks);
        const double x = static_cast<double>(query_unwrapped) * cfg_.tick_period_sec;
        const double t_mono = ref_mono_sec_ + x + intercept_ + skew_ * x;
        out_wall_sec = t_mono + wall_minus_mono_sec_;
        return true;
    }

    void reset_locked(bool keep_wall_offset) {
        initialized_ = false;
        locked_ = false;
        last_raw_ticks_ = 0;
        unwrapped_ticks_ = 0;
        ref_mono_sec_ = 0.0;
        intercept_ = 0.0;
        skew_ = 0.0;
        sample_count_ = 0;
        outlier_streak_ = 0;
        pending_reset_ticks_ = 0;
        pending_reset_mono_ = 0.0;
        high_streak_ = 0;
        pending_high_ticks_ = 0;
        pending_high_mono_ = 0.0;
        buckets_.clear();
        if (!keep_wall_offset) {
            has_wall_offset_ = false;
            wall_minus_mono_sec_ = 0.0;
        }
    }

    void init_locked(uint32_t raw_ticks, double host_mono_sec) {
        initialized_ = true;
        last_raw_ticks_ = raw_ticks;
        unwrapped_ticks_ = 0;
        ref_mono_sec_ = host_mono_sec;
        intercept_ = 0.0;
        skew_ = 0.0;
        sample_count_ = 1;
        outlier_streak_ = 0;
        high_streak_ = 0;
        buckets_.clear();
        buckets_.push_back(Bucket{0, 0.0, 0.0, 1});
        locked_ = (sample_count_ >= cfg_.min_lock_samples);
    }

    void update_wall_offset_locked(double host_mono_sec, double host_real_sec) {
        const double raw_offset = host_real_sec - host_mono_sec;
        if (!has_wall_offset_) {
            wall_minus_mono_sec_ = raw_offset;
            has_wall_offset_ = true;
            return;
        }
        const double diff = raw_offset - wall_minus_mono_sec_;
        if (std::fabs(diff) > cfg_.wall_step_snap_sec) {
            wall_minus_mono_sec_ = raw_offset;
        } else {
            wall_minus_mono_sec_ += cfg_.wall_ema_alpha * diff;
        }
    }

    void handle_reset_candidate_locked(uint32_t raw_ticks, double host_mono_sec) {
        if (outlier_streak_ == 0) {
            outlier_streak_ = 1;
            pending_reset_ticks_ = raw_ticks;
            pending_reset_mono_ = host_mono_sec;
        } else {
            const int32_t pair_dt_ticks = static_cast<int32_t>(raw_ticks - pending_reset_ticks_);
            const double pair_dt_hw = static_cast<double>(pair_dt_ticks) * cfg_.tick_period_sec;
            const double pair_dt_mono = host_mono_sec - pending_reset_mono_;
            if (pair_dt_ticks > 0 && std::fabs(pair_dt_mono - pair_dt_hw) < cfg_.outlier_step_sec) {
                ++outlier_streak_;
                pending_reset_ticks_ = raw_ticks;
                pending_reset_mono_ = host_mono_sec;
            } else {
                outlier_streak_ = 1;
                pending_reset_ticks_ = raw_ticks;
                pending_reset_mono_ = host_mono_sec;
            }
        }

        if (outlier_streak_ >= cfg_.reset_confirm_frames) {
            reset_locked(/*keep_wall_offset=*/true);
            init_locked(raw_ticks, host_mono_sec);
        }
    }

    bool handle_high_shift_candidate_locked(uint32_t raw_ticks, double host_mono_sec) {
        if (high_streak_ == 0) {
            high_streak_ = 1;
            pending_high_ticks_ = raw_ticks;
            pending_high_mono_ = host_mono_sec;
            return false;
        }
        const int32_t pair_dt_ticks = static_cast<int32_t>(raw_ticks - pending_high_ticks_);
        const double pair_dt_hw = static_cast<double>(pair_dt_ticks) * cfg_.tick_period_sec;
        const double pair_dt_mono = host_mono_sec - pending_high_mono_;
        if (pair_dt_ticks > 0 && std::fabs(pair_dt_mono - pair_dt_hw) < cfg_.high_pair_tol_sec) {
            ++high_streak_;
            pending_high_ticks_ = raw_ticks;
            pending_high_mono_ = host_mono_sec;
            if (high_streak_ >= cfg_.high_confirm_frames) {
                reset_locked(/*keep_wall_offset=*/true);
                init_locked(raw_ticks, host_mono_sec);
                return true;
            }
        } else {
            high_streak_ = 1;
            pending_high_ticks_ = raw_ticks;
            pending_high_mono_ = host_mono_sec;
        }
        return false;
    }

    void insert_bucket_locked(double x, double d) {
        const int64_t bid = static_cast<int64_t>(std::floor(x / cfg_.bucket_sec));
        if (buckets_.empty() || bid > buckets_.back().id) {
            buckets_.push_back(Bucket{bid, x, d, 1});
        } else if (bid == buckets_.back().id) {
            ++buckets_.back().count;
            const double cur_adj = d - skew_ * x;
            const double prev_adj = buckets_.back().d - skew_ * buckets_.back().x;
            if (cur_adj < prev_adj) {
                buckets_.back().x = x;
                buckets_.back().d = d;
            }
        }
        while (buckets_.size() > 3 && (x - buckets_.front().x) > cfg_.window_sec) {
            buckets_.pop_front();
        }
    }

    void refit_lower_envelope_locked() {
        if (buckets_.empty()) {
            intercept_ = 0.0;
            skew_ = 0.0;
            return;
        }

        /* Exclude a freshly opened immature trailing bucket (< 10 samples) from hull slope
         * estimation so an initial jitter spike on a new second cannot tilt the right edge,
         * while still allowing it to tighten the lower-bound intercept below. */
        size_t fit_count = buckets_.size();
        if (fit_count >= 3 && buckets_.back().count < 10) {
            --fit_count;
        }

        const double span = buckets_[fit_count - 1].x - buckets_[0].x;
        if (fit_count < 2 || span < cfg_.min_skew_span_sec) {
            skew_ = 0.0;
            double min_d = buckets_[0].d;
            for (const auto& b : buckets_) {
                if (b.d < min_d) min_d = b.d;
            }
            intercept_ = min_d;
            return;
        }

        /* Mean hardware x across active fit buckets (Moon/Skelly/Towsley optimality point). */
        double x_sum = 0.0;
        for (size_t i = 0; i < fit_count; ++i) {
            x_sum += buckets_[i].x;
        }
        const double x_bar = x_sum / static_cast<double>(fit_count);

        /* Andrew's monotone chain for the lower convex hull of (b.x, b.d). */
        hull_scratch_.clear();
        for (size_t i = 0; i < fit_count; ++i) {
            const Bucket& p = buckets_[i];
            while (hull_scratch_.size() >= 2) {
                const Bucket& a = hull_scratch_[hull_scratch_.size() - 2];
                const Bucket& b = hull_scratch_[hull_scratch_.size() - 1];
                const double cross = (b.x - a.x) * (p.d - a.d) - (b.d - a.d) * (p.x - a.x);
                if (cross <= 0.0) {
                    hull_scratch_.pop_back();
                } else {
                    break;
                }
            }
            hull_scratch_.push_back(p);
        }

        if (hull_scratch_.size() < 2) {
            skew_ = 0.0;
            double min_d = hull_scratch_[0].d;
            for (const auto& b : buckets_) {
                if (b.d < min_d) min_d = b.d;
            }
            intercept_ = min_d;
            return;
        }

        /* Select the hull edge straddling x_bar. */
        size_t edge_idx = 0;
        for (size_t i = 0; i + 1 < hull_scratch_.size(); ++i) {
            if (hull_scratch_[i].x <= x_bar) {
                edge_idx = i;
            } else {
                break;
            }
        }

        const Bucket& h0 = hull_scratch_[edge_idx];
        const Bucket& h1 = hull_scratch_[edge_idx + 1];
        const double dx = h1.x - h0.x;
        double est_skew = (dx > 1e-9) ? ((h1.d - h0.d) / dx) : 0.0;
        est_skew = std::clamp(est_skew, -cfg_.max_abs_skew, cfg_.max_abs_skew);

        /* Compute the tightest lower-bound intercept supporting all hull vertices and the trailing bucket. */
        double est_intercept = std::numeric_limits<double>::infinity();
        for (const auto& h : hull_scratch_) {
            const double candidate = h.d - est_skew * h.x;
            if (candidate < est_intercept) {
                est_intercept = candidate;
            }
        }
        if (fit_count < buckets_.size()) {
            const Bucket& tail = buckets_.back();
            const double candidate = tail.d - est_skew * tail.x;
            if (candidate < est_intercept) {
                est_intercept = candidate;
            }
        }

        skew_ = est_skew;
        intercept_ = est_intercept;
    }

    ClockSyncConfig cfg_;
    mutable std::mutex mtx_;

    bool     initialized_ = false;
    bool     locked_ = false;
    uint32_t last_raw_ticks_ = 0;
    int64_t  unwrapped_ticks_ = 0;
    double   ref_mono_sec_ = 0.0;
    double   intercept_ = 0.0;
    double   skew_ = 0.0;
    size_t   sample_count_ = 0;

    bool     has_wall_offset_ = false;
    double   wall_minus_mono_sec_ = 0.0;

    size_t   outlier_streak_ = 0;
    uint32_t pending_reset_ticks_ = 0;
    double   pending_reset_mono_ = 0.0;

    size_t   high_streak_ = 0;
    uint32_t pending_high_ticks_ = 0;
    double   pending_high_mono_ = 0.0;

    std::deque<Bucket>  buckets_;
    std::vector<Bucket> hull_scratch_;
};

} /* namespace detail */
} /* namespace kv2 */

#endif /* KINECTV2_CLOCK_SYNC_HPP_ */
