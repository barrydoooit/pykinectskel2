#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#  include <psapi.h>
#  ifdef interface
#    undef interface
#  endif
#else
#  include <dlfcn.h>
#  include <errno.h>
#  include <fcntl.h>
#  include <glob.h>
#  include <signal.h>
#  include <sys/prctl.h>
#  include <sys/stat.h>
#  include <sys/uio.h>
#  include <sys/wait.h>
#  include <unistd.h>
#endif

#include "kinectv2_sdk.h"
#include "clock_sync.hpp"
#include "orientation.hpp"

#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/led_settings.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/registration.h>

namespace libfreenect2 {
/* Exact ABI mirror of internal libfreenect2/data_callback.h:
 * single virtual entry at vtable slot 0 with no virtual destructor. */
class DataCallback {
public:
    virtual void onDataReceived(unsigned char* buffer, size_t n) = 0;
};
} // namespace libfreenect2

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr uint32_t KV2_REQ_MAGIC  = 0x4B563242u;
constexpr uint32_t KV2_RESP_MAGIC = 0x4B563252u;

constexpr uint32_t KV2_CMD_RESET          = 1u;
constexpr uint32_t KV2_CMD_SET_INTRINSICS = 2u;
constexpr uint32_t KV2_CMD_PROCESS_FRAME  = 3u;
constexpr uint32_t KV2_CMD_QUIT           = 9u;

constexpr uint32_t KV2_FLAG_WANT_BODY_INDEX = 0x1u;
constexpr uint32_t KV2_FLAG_HAS_IR_FRAME    = 0x2u;

constexpr size_t kColorBytes = (size_t)KV2_COLOR_WIDTH * KV2_COLOR_HEIGHT * 4u;
constexpr size_t kDepthCount = (size_t)KV2_DEPTH_WIDTH * KV2_DEPTH_HEIGHT;
constexpr size_t kRegBytes   = kDepthCount * 4u;
constexpr int    kNumSlots   = 4;

#pragma pack(push, 1)
struct WireHeader {
    uint32_t magic;
    uint32_t code;
    uint32_t payload_len;
    uint32_t flags;
};

struct WireIntrinsics {
    float fx, fy, cx, cy, k1, k2, k3;
};

struct WireFramePrefix {
    uint32_t frame_index;
    float    gravity[4];
};
#pragma pack(pop)

const char* kJointNames[KV2_JOINT_COUNT] = {
    "SpineBase", "SpineMid", "Neck", "Head",
    "ShoulderLeft", "ElbowLeft", "WristLeft", "HandLeft",
    "ShoulderRight", "ElbowRight", "WristRight", "HandRight",
    "HipLeft", "KneeLeft", "AnkleLeft", "FootLeft",
    "HipRight", "KneeRight", "AnkleRight", "FootRight",
    "SpineShoulder", "HandTipLeft", "ThumbLeft", "HandTipRight", "ThumbRight"
};

void set_err(char* buf, size_t cap, const std::string& msg) {
    if (buf && cap > 0) {
        snprintf(buf, cap, "%s", msg.c_str());
    }
}

#ifdef _WIN32

std::wstring utf8_to_wide(const std::string& s) {
    if (s.empty()) return std::wstring();
    int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
    if (n <= 0) return std::wstring();
    std::wstring w((size_t)n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), &w[0], n);
    return w;
}

std::string wide_to_utf8(const std::wstring& w) {
    if (w.empty()) return std::string();
    int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    if (n <= 0) return std::string();
    std::string s((size_t)n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), &s[0], n, nullptr, nullptr);
    return s;
}

std::wstring quote_win32_arg(const std::wstring& arg) {
    if (!arg.empty() && arg.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
        return arg;
    }
    std::wstring out = L"\"";
    for (size_t i = 0; ; ++i) {
        size_t num_backslashes = 0;
        while (i < arg.size() && arg[i] == L'\\') {
            ++i;
            ++num_backslashes;
        }
        if (i == arg.size()) {
            out.append(num_backslashes * 2, L'\\');
            break;
        } else if (arg[i] == L'"') {
            out.append(num_backslashes * 2 + 1, L'\\');
            out.push_back(L'"');
        } else {
            out.append(num_backslashes, L'\\');
            out.push_back(arg[i]);
        }
    }
    out.push_back(L'"');
    return out;
}

float read_handle_rss_mb(HANDLE hproc) {
    if (!hproc) return 0.0f;
    PROCESS_MEMORY_COUNTERS pmc{};
    pmc.cb = sizeof(pmc);
    if (!GetProcessMemoryInfo(hproc, &pmc, sizeof(pmc))) return 0.0f;
    return (float)((double)pmc.WorkingSetSize / (1024.0 * 1024.0));
}

bool file_exists(const std::string& p) {
    if (p.empty()) return false;
    DWORD attr = GetFileAttributesW(utf8_to_wide(p).c_str());
    return attr != INVALID_FILE_ATTRIBUTES;
}

std::string canonical_path(const std::string& p) {
    if (p.empty()) return p;
    wchar_t full_buf[4096] = {0};
    std::wstring wp = utf8_to_wide(p);
    if (!wp.empty() && _wfullpath(full_buf, wp.c_str(), 4095) != nullptr) {
        return wide_to_utf8(full_buf);
    }
    return p;
}

std::string dirname_of(const std::string& p) {
    size_t pos = p.find_last_of("\\/");
    if (pos == std::string::npos) return ".";
    if (pos == 2 && p.size() >= 3 && p[1] == ':') {
        return p.substr(0, 3);
    }
    return (pos == 0) ? p.substr(0, 1) : p.substr(0, pos);
}

std::string shared_lib_dir() {
    HMODULE hmod = nullptr;
    if (GetModuleHandleExW(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            reinterpret_cast<LPCWSTR>(&kv2_default_config),
            &hmod) && hmod != nullptr) {
        wchar_t mod_path[4096] = {0};
        DWORD n = GetModuleFileNameW(hmod, mod_path, 4095);
        if (n > 0 && n < 4095) {
            wchar_t full_buf[4096] = {0};
            std::string utf8 = (_wfullpath(full_buf, mod_path, 4095) != nullptr)
                ? wide_to_utf8(full_buf)
                : wide_to_utf8(mod_path);
            return dirname_of(utf8);
        }
    }
    return ".";
}

bool write_exact_handle(HANDLE h, const void* buf, size_t len) {
    if (h == NULL || h == INVALID_HANDLE_VALUE) return false;
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    size_t rem = len;
    while (rem > 0) {
        DWORD chunk = (rem > 0x40000000u) ? 0x40000000u : (DWORD)rem;
        DWORD put = 0;
        if (!WriteFile(h, p, chunk, &put, NULL) || put == 0) {
            return false;
        }
        p += put;
        rem -= (size_t)put;
    }
    return true;
}

bool read_exact_handle(HANDLE h, void* buf, size_t len) {
    if (h == NULL || h == INVALID_HANDLE_VALUE) return false;
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t rem = len;
    while (rem > 0) {
        DWORD chunk = (rem > 0x40000000u) ? 0x40000000u : (DWORD)rem;
        DWORD got = 0;
        if (!ReadFile(h, p, chunk, &got, NULL) || got == 0) {
            return false;
        }
        p += got;
        rem -= (size_t)got;
    }
    return true;
}

void ignore_sigpipe_once() {}

#else /* POSIX / Linux */

float read_pid_rss_mb(pid_t pid) {
    char path[64];
    if (pid <= 0) {
        snprintf(path, sizeof(path), "/proc/self/statm");
    } else {
        snprintf(path, sizeof(path), "/proc/%d/statm", (int)pid);
    }
    FILE* fp = fopen(path, "r");
    if (!fp) return 0.0f;
    unsigned long vmsize = 0, rss_pages = 0;
    int got = fscanf(fp, "%lu %lu", &vmsize, &rss_pages);
    fclose(fp);
    if (got != 2) return 0.0f;
    long page_sz = sysconf(_SC_PAGESIZE);
    return (float)((double)rss_pages * (double)(page_sz > 0 ? page_sz : 4096) / (1024.0 * 1024.0));
}

std::once_flag g_sigpipe_once;

void ignore_sigpipe_once() {
    std::call_once(g_sigpipe_once, []() {
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_handler = SIG_IGN;
        sigaction(SIGPIPE, &sa, nullptr);
    });
}

bool file_exists(const std::string& p) {
    struct stat st;
    return !p.empty() && stat(p.c_str(), &st) == 0;
}

std::string canonical_path(const std::string& p) {
    char rb[4096];
    return realpath(p.c_str(), rb) ? std::string(rb) : p;
}

std::string dirname_of(const std::string& p) {
    size_t pos = p.find_last_of('/');
    return (pos == std::string::npos) ? "." : p.substr(0, pos);
}

std::string shared_lib_dir() {
    Dl_info info{};
    if (dladdr((void*)&kv2_default_config, &info) != 0 && info.dli_fname) {
        char real_buf[4096];
        if (realpath(info.dli_fname, real_buf)) {
            return dirname_of(real_buf);
        }
        return dirname_of(info.dli_fname);
    }
    return ".";
}

std::string find_user_x11_display() {
    uid_t uid = getuid();
    glob_t g{};
    std::string chosen;
    if (glob("/tmp/.X11-unix/X*", 0, nullptr, &g) == 0) {
        for (size_t i = 0; i < g.gl_pathc; ++i) {
            struct stat st{};
            if (stat(g.gl_pathv[i], &st) == 0 && st.st_uid == uid) {
                const char* base = strrchr(g.gl_pathv[i], 'X');
                if (base && base[1] >= '0' && base[1] <= '9') {
                    chosen = std::string(":") + (base + 1);
                    break;
                }
            }
        }
        globfree(&g);
    }
    return chosen.empty() ? ":0" : chosen;
}

bool write_exact_fd(int fd, const void* buf, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    size_t rem = len;
    while (rem > 0) {
        ssize_t n = ::write(fd, p, rem);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += (size_t)n;
        rem -= (size_t)n;
    }
    return true;
}

bool read_exact_fd(int fd, void* buf, size_t len) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t rem = len;
    while (rem > 0) {
        ssize_t n = ::read(fd, p, rem);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        p += (size_t)n;
        rem -= (size_t)n;
    }
    return true;
}

#endif /* _WIN32 */

class FpsMeter {
public:
    float tick(double now_sec) {
        stamps_.push_back(now_sec);
        while (stamps_.size() > 31) {
            stamps_.pop_front();
        }
        if (stamps_.size() < 2) return 0.0f;
        double dt = stamps_.back() - stamps_.front();
        return (dt > 1e-6) ? (float)((stamps_.size() - 1) / dt) : 0.0f;
    }
    void clear() { stamps_.clear(); }
private:
    std::deque<double> stamps_;
};

struct FrameSlot {
    std::vector<uint8_t>  color_bgrx;
    std::vector<uint16_t> depth_mm;
    std::vector<uint16_t> ir;
    std::vector<uint8_t>  registered_bgrx;
    std::vector<float>    undistorted_mm;
    std::vector<uint8_t>  body_index;

    uint64_t frame_seq = 0;
    double   timestamp_sec = 0.0;
    float    sensor_fps = 0.0f;
    float    skeleton_fps = 0.0f;
    float    skeleton_infer_ms = 0.0f;
    uint32_t stream_flags = 0;

    float    floor_clip_plane[4]{};
    float    up_vector[4]{};
    uint32_t body_count = 0;
    Kv2Body  bodies[KV2_MAX_BODIES]{};

    int  readers = 0;
    bool busy_capture = false;
    bool busy_skel = false;

    double   rgb_capture_timestamp_sec = 0.0;
    double   depth_capture_timestamp_sec = 0.0;
    float    color_exposure_ms = 0.0f;
    uint32_t color_raw_timestamp_ticks = 0;
    uint32_t depth_raw_timestamp_ticks = 0;
    uint32_t clock_sync_locked = 0;
};

class RgbParserTap final : public libfreenect2::DataCallback {
public:
    RgbParserTap(libfreenect2::DataCallback* downstream, kv2::detail::SensorClockSync* sync)
        : downstream_(downstream), sync_(sync) {}

    void reset() { tap_.reset(); }

    void onDataReceived(unsigned char* buffer, size_t length) override {
        uint32_t ts = 0;
        if (tap_.feed(buffer, length, &ts) && sync_) {
            sync_->observe(ts, kv2::detail::sample_host_clocks());
        }
        if (downstream_) {
            downstream_->onDataReceived(buffer, length);
        }
    }

private:
    libfreenect2::DataCallback*   downstream_;
    kv2::detail::SensorClockSync* sync_;
    kv2::detail::RgbPacketTapCore tap_;
};

class IrParserTap final : public libfreenect2::DataCallback {
public:
    IrParserTap(libfreenect2::DataCallback* downstream, kv2::detail::SensorClockSync* sync)
        : downstream_(downstream), sync_(sync) {}

    void reset() { tap_.reset(); }

    void onDataReceived(unsigned char* buffer, size_t length) override {
        uint32_t ts = 0;
        if (tap_.feed(buffer, length, &ts) && sync_) {
            sync_->observe(ts, kv2::detail::sample_host_clocks());
        }
        if (downstream_) {
            downstream_->onDataReceived(buffer, length);
        }
    }

private:
    libfreenect2::DataCallback*   downstream_;
    kv2::detail::SensorClockSync* sync_;
    kv2::detail::IrPacketTapCore  tap_;
};

class TimestampedPipeline final : public libfreenect2::PacketPipeline {
public:
    TimestampedPipeline(
        std::unique_ptr<libfreenect2::PacketPipeline> inner,
        kv2::detail::SensorClockSync* color_sync,
        kv2::detail::SensorClockSync* depth_sync
    ) : inner_(std::move(inner)),
        rgb_tap_(inner_ ? inner_->getRgbPacketParser() : nullptr, color_sync),
        ir_tap_(inner_ ? inner_->getIrPacketParser() : nullptr, depth_sync) {}

    ~TimestampedPipeline() override = default;

    void reset_taps() {
        rgb_tap_.reset();
        ir_tap_.reset();
    }

    PacketParser* getRgbPacketParser() const override {
        return &rgb_tap_;
    }

    PacketParser* getIrPacketParser() const override {
        return &ir_tap_;
    }

    libfreenect2::RgbPacketProcessor* getRgbPacketProcessor() const override {
        return inner_ ? inner_->getRgbPacketProcessor() : nullptr;
    }

    libfreenect2::DepthPacketProcessor* getDepthPacketProcessor() const override {
        return inner_ ? inner_->getDepthPacketProcessor() : nullptr;
    }

private:
    std::unique_ptr<libfreenect2::PacketPipeline> inner_;
    mutable RgbParserTap rgb_tap_;
    mutable IrParserTap  ir_tap_;
};

} // namespace

struct Kv2Device {
    Kv2Config cfg{};
    std::string serial_str;
    std::string pipeline_name;
    std::string worker_exe_path;
    std::string dll_dir_path;
    std::string wine_bin_path;
    std::string wineprefix_path;

    libfreenect2::Freenect2 freenect2;
    libfreenect2::PacketPipeline* pipeline = nullptr; // owned by f2_dev after openDevice
    TimestampedPipeline* ts_pipeline = nullptr;       // non-owning alias to pipeline
    libfreenect2::Freenect2Device* f2_dev = nullptr;
    kv2::detail::SensorClockSync color_clock_sync{kv2::detail::make_rgb_clock_sync_config()};
    kv2::detail::SensorClockSync depth_clock_sync{kv2::detail::make_depth_clock_sync_config()};
    std::unique_ptr<libfreenect2::SyncMultiFrameListener> listener;
    std::unique_ptr<libfreenect2::Registration> registration;

    libfreenect2::Freenect2Device::IrCameraParams ir_params{};
    libfreenect2::Freenect2Device::ColorCameraParams color_params{};
    bool has_calib = false;

    /* Child vvtechs_worker process (native Win32 process on Windows, Wine64 on Linux) */
#ifdef _WIN32
    HANDLE worker_proc = NULL;
    HANDLE worker_job = NULL;
    HANDLE worker_stdin_wr = INVALID_HANDLE_VALUE;
    HANDLE worker_stdout_rd = INVALID_HANDLE_VALUE;
#else
    pid_t worker_pid = -1;
    int   worker_stdin_fd = -1;
    int   worker_stdout_fd = -1;
#endif
    std::mutex worker_io_mtx;
    uint32_t worker_frame_counter = 0;
    uint64_t frame_seq_counter = 0;

    /* Pre-allocated zero-copy frame pool */
    FrameSlot slots[kNumSlots];
    std::mutex pool_mtx;
    std::condition_variable skel_cv;
    std::condition_variable consumer_cv;
    int pending_skel_slot = -1;
    int latest_published_slot = -1;

    std::atomic<bool> running{false};
    std::atomic<bool> reset_requested{false};
    std::atomic<bool> reg_enabled_atomic{true};
    std::thread capture_thread;
    std::thread skel_thread;

    void set_device_leds(uint16_t level_0_to_1000) {
        if (!f2_dev) return;
        uint16_t lv = (level_0_to_1000 > 1000u) ? 1000u : level_0_to_1000;
        libfreenect2::LedSettings led0{0u, 0u, 0u, 0u, 0u, 0u};
        libfreenect2::LedSettings led1{1u, 0u, lv, lv, 0u, 0u};
        f2_dev->setLedStatus(led0);
        f2_dev->setLedStatus(led1);
    }

    bool rotate_180_enabled() const {
        return kv2::orientation::is_rotated_180(cfg.rotate_180);
    }

    Kv2IrIntrinsics raw_ir_intrinsics() const {
        Kv2IrIntrinsics ir{};
        ir.fx = ir_params.fx;
        ir.fy = ir_params.fy;
        ir.cx = ir_params.cx;
        ir.cy = ir_params.cy;
        ir.k1 = ir_params.k1;
        ir.k2 = ir_params.k2;
        ir.k3 = ir_params.k3;
        ir.p1 = ir_params.p1;
        ir.p2 = ir_params.p2;
        return ir;
    }

    kv2::orientation::ColorExtrinsicsParams raw_color_extrinsics() const {
        kv2::orientation::ColorExtrinsicsParams c{};
        c.fx = color_params.fx;
        c.fy = color_params.fy;
        c.cx = color_params.cx;
        c.cy = color_params.cy;
        c.shift_d = color_params.shift_d;
        c.shift_m = color_params.shift_m;
        c.mx_x3y0 = color_params.mx_x3y0;
        c.mx_x0y3 = color_params.mx_x0y3;
        c.mx_x2y1 = color_params.mx_x2y1;
        c.mx_x1y2 = color_params.mx_x1y2;
        c.mx_x2y0 = color_params.mx_x2y0;
        c.mx_x0y2 = color_params.mx_x0y2;
        c.mx_x1y1 = color_params.mx_x1y1;
        c.mx_x1y0 = color_params.mx_x1y0;
        c.mx_x0y1 = color_params.mx_x0y1;
        c.mx_x0y0 = color_params.mx_x0y0;
        c.my_x3y0 = color_params.my_x3y0;
        c.my_x0y3 = color_params.my_x0y3;
        c.my_x2y1 = color_params.my_x2y1;
        c.my_x1y2 = color_params.my_x1y2;
        c.my_x2y0 = color_params.my_x2y0;
        c.my_x0y2 = color_params.my_x0y2;
        c.my_x1y1 = color_params.my_x1y1;
        c.my_x1y0 = color_params.my_x1y0;
        c.my_x0y1 = color_params.my_x0y1;
        c.my_x0y0 = color_params.my_x0y0;
        return c;
    }

    void project_to_depth(const float xyz[3], float out_uv[2]) const {
        if (!has_calib) {
            out_uv[0] = -1e6f;
            out_uv[1] = -1e6f;
            return;
        }
        kv2::orientation::project_camera_to_depth(
            raw_ir_intrinsics(),
            rotate_180_enabled(),
            cfg.mirror_skeleton != 0,
            xyz,
            out_uv
        );
    }

    void project_to_color(const float xyz[3], float out_uv[2]) const {
        if (!has_calib) {
            out_uv[0] = -1e6f;
            out_uv[1] = -1e6f;
            return;
        }
        kv2::orientation::project_camera_to_color(
            raw_ir_intrinsics(),
            raw_color_extrinsics(),
            rotate_180_enabled(),
            cfg.mirror_skeleton != 0,
            xyz,
            out_uv
        );
    }

    bool worker_pipes_ready() const {
#ifdef _WIN32
        return worker_stdin_wr != INVALID_HANDLE_VALUE && worker_stdout_rd != INVALID_HANDLE_VALUE;
#else
        return worker_stdin_fd >= 0 && worker_stdout_fd >= 0;
#endif
    }

    bool write_worker_bytes(const void* buf, size_t len) {
#ifdef _WIN32
        return write_exact_handle(worker_stdin_wr, buf, len);
#else
        return write_exact_fd(worker_stdin_fd, buf, len);
#endif
    }

    bool read_worker_bytes(void* buf, size_t len) {
#ifdef _WIN32
        return read_exact_handle(worker_stdout_rd, buf, len);
#else
        return read_exact_fd(worker_stdout_fd, buf, len);
#endif
    }

    bool start_worker(std::string& err) {
#ifdef _WIN32
        SECURITY_ATTRIBUTES sa{};
        sa.nLength = sizeof(sa);
        sa.bInheritHandle = TRUE;
        sa.lpSecurityDescriptor = NULL;

        HANDLE h_in_rd = INVALID_HANDLE_VALUE;
        HANDLE h_in_wr = INVALID_HANDLE_VALUE;
        HANDLE h_out_rd = INVALID_HANDLE_VALUE;
        HANDLE h_out_wr = INVALID_HANDLE_VALUE;

        if (!CreatePipe(&h_in_rd, &h_in_wr, &sa, 1048576) ||
            !CreatePipe(&h_out_rd, &h_out_wr, &sa, 1048576)) {
            if (h_in_rd != INVALID_HANDLE_VALUE) CloseHandle(h_in_rd);
            if (h_in_wr != INVALID_HANDLE_VALUE) CloseHandle(h_in_wr);
            if (h_out_rd != INVALID_HANDLE_VALUE) CloseHandle(h_out_rd);
            if (h_out_wr != INVALID_HANDLE_VALUE) CloseHandle(h_out_wr);
            err = "CreatePipe() failed for vvtechs_worker";
            return false;
        }

        SetHandleInformation(h_in_wr, HANDLE_FLAG_INHERIT, 0);
        SetHandleInformation(h_out_rd, HANDLE_FLAG_INHERIT, 0);

        HANDLE h_nul = CreateFileW(
            L"NUL",
            GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            &sa,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            NULL
        );

        std::wstring exe_w = utf8_to_wide(worker_exe_path);
        std::wstring cmd_w = quote_win32_arg(exe_w) + L" --stdio";
        std::wstring dlldir_w;
        if (!dll_dir_path.empty()) {
            dlldir_w = utf8_to_wide(dll_dir_path);
            cmd_w += L" --dll-dir " + quote_win32_arg(dlldir_w);
        }
        std::vector<wchar_t> cmd_buf(cmd_w.begin(), cmd_w.end());
        cmd_buf.push_back(L'\0');

        STARTUPINFOW si{};
        si.cb = sizeof(si);
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdInput = h_in_rd;
        si.hStdOutput = h_out_wr;
        si.hStdError = (h_nul != INVALID_HANDLE_VALUE) ? h_nul : h_out_wr;

        PROCESS_INFORMATION pi{};
        BOOL created = CreateProcessW(
            exe_w.c_str(),
            cmd_buf.data(),
            NULL,
            NULL,
            TRUE,
            CREATE_NO_WINDOW,
            NULL,
            dlldir_w.empty() ? NULL : dlldir_w.c_str(),
            &si,
            &pi
        );

        CloseHandle(h_in_rd);
        CloseHandle(h_out_wr);
        if (h_nul != INVALID_HANDLE_VALUE) {
            CloseHandle(h_nul);
        }

        if (!created) {
            DWORD win_err = GetLastError();
            CloseHandle(h_in_wr);
            CloseHandle(h_out_rd);
            err = "CreateProcessW() failed for vvtechs_worker (err=" + std::to_string((unsigned long)win_err) + ")";
            return false;
        }

        CloseHandle(pi.hThread);

        HANDLE h_job = CreateJobObjectW(NULL, NULL);
        if (h_job != NULL) {
            JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli{};
            jeli.BasicLimitInformation.LimitFlags =
                JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE | JOB_OBJECT_LIMIT_BREAKAWAY_OK;
            if (SetInformationJobObject(h_job, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli)) &&
                AssignProcessToJobObject(h_job, pi.hProcess)) {
                worker_job = h_job;
            } else {
                CloseHandle(h_job);
            }
        }

        worker_proc = pi.hProcess;
        worker_stdin_wr = h_in_wr;
        worker_stdout_rd = h_out_rd;
        worker_frame_counter = 0;

        if (!send_simple_cmd(KV2_CMD_RESET, nullptr, 0)) {
            err = "vvtechs_worker failed initial RESET handshake (check vvtechs.dll + model files in dll_dir and Direct3D 11 runtime)";
            stop_worker();
            return false;
        }
#else
        int in_pipe[2] = {-1, -1};
        int out_pipe[2] = {-1, -1};
        if (pipe(in_pipe) != 0 || pipe(out_pipe) != 0) {
            err = "pipe() failed for vvtechs_worker";
            return false;
        }
        // Increase pipe buffer size to 1 MB on Linux to avoid context-switch stalls on 868 KB writes
        fcntl(in_pipe[1], F_SETPIPE_SZ, 1048576);
        fcntl(out_pipe[0], F_SETPIPE_SZ, 1048576);

        std::string child_display;
        if (!getenv("DISPLAY") && !getenv("WAYLAND_DISPLAY")) {
            child_display = find_user_x11_display();
        }

        pid_t pid = fork();
        if (pid < 0) {
            close(in_pipe[0]); close(in_pipe[1]);
            close(out_pipe[0]); close(out_pipe[1]);
            err = "fork() failed for vvtechs_worker";
            return false;
        }
        if (pid == 0) {
            prctl(PR_SET_PDEATHSIG, SIGTERM);
            dup2(in_pipe[0], STDIN_FILENO);
            dup2(out_pipe[1], STDOUT_FILENO);
            int devnull = open("/dev/null", O_WRONLY);
            if (devnull >= 0) {
                dup2(devnull, STDERR_FILENO);
                close(devnull);
            }
            close(in_pipe[0]); close(in_pipe[1]);
            close(out_pipe[0]); close(out_pipe[1]);
            for (int fd = 3; fd < 1024; ++fd) {
                close(fd);
            }

            if (!child_display.empty()) {
                setenv("DISPLAY", child_display.c_str(), 1);
            }
            setenv("WINEDEBUG", "-all", 0);
            setenv("DXVK_LOG_LEVEL", "none", 0);
            setenv("WINEDLLOVERRIDES", "wineusb.sys,winebus.sys=d;d3d11,dxgi,msvcr110,msvcp110,k4wcll=n,b", 1);
            if (!wineprefix_path.empty()) {
                setenv("WINEPREFIX", wineprefix_path.c_str(), 1);
            }

            std::vector<const char*> argv;
            argv.push_back(wine_bin_path.c_str());
            argv.push_back(worker_exe_path.c_str());
            argv.push_back("--stdio");
            if (!dll_dir_path.empty()) {
                argv.push_back("--dll-dir");
                argv.push_back(dll_dir_path.c_str());
            }
            argv.push_back(nullptr);
            execvp(wine_bin_path.c_str(), const_cast<char* const*>(argv.data()));
            _exit(127);
        }

        close(in_pipe[0]);
        close(out_pipe[1]);
        worker_pid = pid;
        worker_stdin_fd = in_pipe[1];
        worker_stdout_fd = out_pipe[0];
        worker_frame_counter = 0;

        // Synchronous handshake: RESET + SET_INTRINSICS
        if (!send_simple_cmd(KV2_CMD_RESET, nullptr, 0)) {
            err = "vvtechs_worker failed initial RESET handshake (check Wine64 + DXVK setup)";
            stop_worker();
            return false;
        }
#endif
        if (has_calib) {
            WireIntrinsics wi{};
            wi.fx = ir_params.fx;
            wi.fy = ir_params.fy;
            kv2::orientation::worker_principal_point(
                ir_params.cx,
                ir_params.cy,
                rotate_180_enabled(),
                cfg.mirror_skeleton != 0,
                wi.cx,
                wi.cy
            );
            wi.k1 = ir_params.k1;
            wi.k2 = ir_params.k2;
            wi.k3 = ir_params.k3;
            if (!send_simple_cmd(KV2_CMD_SET_INTRINSICS, &wi, sizeof(wi))) {
                err = "vvtechs_worker failed SET_INTRINSICS";
                stop_worker();
                return false;
            }
        }
        return true;
    }

    bool send_simple_cmd(uint32_t code, const void* payload, uint32_t len) {
        std::lock_guard<std::mutex> lk(worker_io_mtx);
        if (!worker_pipes_ready()) return false;
        WireHeader req{KV2_REQ_MAGIC, code, len, 0u};
        if (!write_worker_bytes(&req, sizeof(req))) return false;
        if (len > 0 && !write_worker_bytes(payload, len)) return false;
        WireHeader resp{};
        if (!read_worker_bytes(&resp, sizeof(resp))) return false;
        if (resp.magic != KV2_RESP_MAGIC) return false;
        if (resp.payload_len > 0) {
            std::vector<uint8_t> tmp(resp.payload_len);
            if (!read_worker_bytes(tmp.data(), resp.payload_len)) return false;
        }
        return true;
    }

    void stop_worker() {
#ifdef _WIN32
        if (worker_proc != NULL) {
            send_simple_cmd(KV2_CMD_QUIT, nullptr, 0);
        }
        {
            std::lock_guard<std::mutex> lk(worker_io_mtx);
            if (worker_stdin_wr != INVALID_HANDLE_VALUE) {
                CloseHandle(worker_stdin_wr);
                worker_stdin_wr = INVALID_HANDLE_VALUE;
            }
            if (worker_stdout_rd != INVALID_HANDLE_VALUE) {
                CloseHandle(worker_stdout_rd);
                worker_stdout_rd = INVALID_HANDLE_VALUE;
            }
        }
        if (worker_proc != NULL) {
            if (WaitForSingleObject(worker_proc, 1000) != WAIT_OBJECT_0) {
                TerminateProcess(worker_proc, 0);
                WaitForSingleObject(worker_proc, 1000);
            }
            CloseHandle(worker_proc);
            worker_proc = NULL;
        }
        if (worker_job != NULL) {
            CloseHandle(worker_job);
            worker_job = NULL;
        }
#else
        if (worker_pid > 0) {
            send_simple_cmd(KV2_CMD_QUIT, nullptr, 0);
        }
        {
            std::lock_guard<std::mutex> lk(worker_io_mtx);
            if (worker_stdin_fd >= 0) { close(worker_stdin_fd); worker_stdin_fd = -1; }
            if (worker_stdout_fd >= 0) { close(worker_stdout_fd); worker_stdout_fd = -1; }
        }
        if (worker_pid > 0) {
            int status = 0;
            for (int i = 0; i < 20; ++i) {
                if (waitpid(worker_pid, &status, WNOHANG) == worker_pid) {
                    worker_pid = -1;
                    break;
                }
                usleep(50000);
            }
            if (worker_pid > 0) {
                kill(worker_pid, SIGKILL);
                waitpid(worker_pid, &status, 0);
                worker_pid = -1;
            }
        }
#endif
    }

    int acquire_free_slot_locked() {
        for (int i = 0; i < kNumSlots; ++i) {
            if (i == latest_published_slot || i == pending_skel_slot) continue;
            if (slots[i].readers == 0 && !slots[i].busy_capture && !slots[i].busy_skel) {
                slots[i].busy_capture = true;
                return i;
            }
        }
        return -1;
    }

    void capture_loop() {
        libfreenect2::FrameMap frames;
        libfreenect2::Frame undistorted(512, 424, 4);
        libfreenect2::Frame registered(512, 424, 4);
        FpsMeter fps_meter;

        const bool want_color = (cfg.stream_flags & KV2_STREAM_COLOR) != 0;
        const bool want_reg   = (cfg.stream_flags & KV2_STREAM_REGISTERED_COLOR) != 0;
        const bool want_body  = (cfg.stream_flags & KV2_STREAM_BODY) != 0;
        const bool mirror     = cfg.mirror_skeleton != 0;
        const bool rot180     = rotate_180_enabled();

        while (running.load(std::memory_order_relaxed)) {
            if (!listener->waitForNewFrame(frames, 1000)) {
                continue;
            }
            auto t_now = std::chrono::steady_clock::now();
            double ts_sec = std::chrono::duration<double>(t_now.time_since_epoch()).count();
            float s_fps = fps_meter.tick(ts_sec);

            int slot_idx = -1;
            {
                std::lock_guard<std::mutex> lk(pool_mtx);
                slot_idx = acquire_free_slot_locked();
            }
            if (slot_idx < 0) {
                listener->release(frames);
                continue;
            }

            FrameSlot& slot = slots[slot_idx];
            slot.frame_seq = ++frame_seq_counter;
            slot.timestamp_sec = ts_sec;
            slot.sensor_fps = s_fps;
            slot.stream_flags = cfg.stream_flags;

            auto get_frame = [&](libfreenect2::Frame::Type t) -> libfreenect2::Frame* {
                auto it = frames.find(t);
                return (it != frames.end()) ? it->second : nullptr;
            };
            libfreenect2::Frame* f_depth = get_frame(libfreenect2::Frame::Depth);
            libfreenect2::Frame* f_ir    = get_frame(libfreenect2::Frame::Ir);
            libfreenect2::Frame* f_color = (want_color || want_reg) ? get_frame(libfreenect2::Frame::Color) : nullptr;

            slot.rgb_capture_timestamp_sec = 0.0;
            slot.depth_capture_timestamp_sec = 0.0;
            slot.color_exposure_ms = 0.0f;
            slot.color_raw_timestamp_ticks = 0;
            slot.depth_raw_timestamp_ticks = 0;
            slot.clock_sync_locked = 0;

            if (f_color) {
                if (!color_clock_sync.is_initialized()) {
                    color_clock_sync.observe(f_color->timestamp, kv2::detail::sample_host_clocks());
                }
                float exp_ms = (std::isfinite(f_color->exposure) && f_color->exposure > 0.0f)
                    ? f_color->exposure
                    : 0.0f;
                slot.color_exposure_ms = exp_ms;
                slot.color_raw_timestamp_ticks = f_color->timestamp;
                slot.rgb_capture_timestamp_sec = color_clock_sync.map_rgb_capture_sec(
                    f_color->timestamp,
                    exp_ms,
                    cfg.exposure_anchor,
                    cfg.rgb_latency_offset_sec
                );
                if (color_clock_sync.is_locked()) {
                    slot.clock_sync_locked |= KV2_CLOCK_SYNC_COLOR;
                }
            }

            libfreenect2::Frame* f_depth_meta = f_depth ? f_depth : f_ir;
            if (f_depth_meta) {
                if (!depth_clock_sync.is_initialized()) {
                    depth_clock_sync.observe(f_depth_meta->timestamp, kv2::detail::sample_host_clocks());
                }
                slot.depth_raw_timestamp_ticks = f_depth_meta->timestamp;
                slot.depth_capture_timestamp_sec = depth_clock_sync.map_depth_capture_sec(f_depth_meta->timestamp);
                if (depth_clock_sync.is_locked()) {
                    slot.clock_sync_locked |= KV2_CLOCK_SYNC_DEPTH;
                }
            }

            if (f_depth && f_depth->data) {
                kv2::orientation::convert_float_depth_to_u16(
                    reinterpret_cast<const float*>(f_depth->data),
                    slot.depth_mm.data(),
                    KV2_DEPTH_WIDTH,
                    KV2_DEPTH_HEIGHT,
                    rot180,
                    mirror
                );
            }

            if (f_ir && f_ir->data) {
                kv2::orientation::convert_float_ir_to_u16(
                    reinterpret_cast<const float*>(f_ir->data),
                    slot.ir.data(),
                    KV2_DEPTH_WIDTH,
                    KV2_DEPTH_HEIGHT,
                    rot180,
                    mirror
                );
            }

            if (want_color && f_color && f_color->data) {
                kv2::orientation::copy_bgrx_frame(
                    f_color->data,
                    slot.color_bgrx.data(),
                    static_cast<size_t>(KV2_COLOR_WIDTH) * KV2_COLOR_HEIGHT,
                    rot180
                );
            }

            if (want_reg && reg_enabled_atomic.load(std::memory_order_relaxed) && registration && f_color && f_depth) {
                registration->apply(f_color, f_depth, &undistorted, &registered, true);
                kv2::orientation::copy_bgrx_frame(
                    registered.data,
                    slot.registered_bgrx.data(),
                    kDepthCount,
                    rot180
                );
                kv2::orientation::copy_f32_frame(
                    reinterpret_cast<const float*>(undistorted.data),
                    slot.undistorted_mm.data(),
                    kDepthCount,
                    rot180
                );
            }

            listener->release(frames);

            {
                std::lock_guard<std::mutex> lk(pool_mtx);
                slot.busy_capture = false;
                if (want_body) {
                    pending_skel_slot = slot_idx;
                    skel_cv.notify_one();
                } else {
                    slot.skeleton_fps = 0.0f;
                    slot.skeleton_infer_ms = 0.0f;
                    slot.body_count = 0;
                    latest_published_slot = slot_idx;
                    consumer_cv.notify_all();
                }
            }
        }
    }

    void skel_loop() {
        FpsMeter skel_fps_meter;
        const bool want_bidx = (cfg.stream_flags & KV2_STREAM_BODY_INDEX) != 0;
        const size_t resp_body_bytes = 0x1890u + (want_bidx ? kDepthCount : 0u);
        std::vector<uint8_t> raw_resp(resp_body_bytes);
        const size_t tx_total_bytes = sizeof(WireHeader) + sizeof(WireFramePrefix) + kDepthCount * 4u;
        std::vector<uint8_t> tx_buf(tx_total_bytes);

        while (running.load(std::memory_order_relaxed)) {
            int slot_idx = -1;
            {
                std::unique_lock<std::mutex> lk(pool_mtx);
                skel_cv.wait_for(lk, std::chrono::milliseconds(100), [&]() {
                    return !running.load(std::memory_order_relaxed) || pending_skel_slot >= 0;
                });
                if (!running.load(std::memory_order_relaxed)) break;
                if (pending_skel_slot < 0) continue;
                slot_idx = pending_skel_slot;
                pending_skel_slot = -1;
                slots[slot_idx].busy_skel = true;
            }

            if (reset_requested.exchange(false)) {
                send_simple_cmd(KV2_CMD_RESET, nullptr, 0);
            }

            FrameSlot& slot = slots[slot_idx];
            auto t0 = std::chrono::steady_clock::now();

            bool ok = false;
            {
                std::lock_guard<std::mutex> iolk(worker_io_mtx);
                if (worker_pipes_ready()) {
                    uint32_t fidx = ++worker_frame_counter;
                    uint32_t flags = KV2_FLAG_HAS_IR_FRAME | (want_bidx ? KV2_FLAG_WANT_BODY_INDEX : 0u);
                    uint32_t plen = (uint32_t)(sizeof(WireFramePrefix) + kDepthCount * 2u + kDepthCount * 2u);

                    WireHeader hdr{KV2_REQ_MAGIC, KV2_CMD_PROCESS_FRAME, plen, flags};
                    WireFramePrefix pfx{fidx, {0.0f, -1.0f, 0.0f, 0.0f}};

                    bool write_ok = false;
#ifdef _WIN32
                    size_t off = 0;
                    memcpy(tx_buf.data() + off, &hdr, sizeof(hdr)); off += sizeof(hdr);
                    memcpy(tx_buf.data() + off, &pfx, sizeof(pfx)); off += sizeof(pfx);
                    memcpy(tx_buf.data() + off, slot.depth_mm.data(), kDepthCount * sizeof(uint16_t)); off += kDepthCount * sizeof(uint16_t);
                    memcpy(tx_buf.data() + off, slot.ir.data(), kDepthCount * sizeof(uint16_t)); off += kDepthCount * sizeof(uint16_t);
                    write_ok = write_exact_handle(worker_stdin_wr, tx_buf.data(), off);
#else
                    struct iovec iov[4];
                    iov[0].iov_base = &hdr;                 iov[0].iov_len = sizeof(hdr);
                    iov[1].iov_base = &pfx;                 iov[1].iov_len = sizeof(pfx);
                    iov[2].iov_base = slot.depth_mm.data(); iov[2].iov_len = kDepthCount * sizeof(uint16_t);
                    iov[3].iov_base = slot.ir.data();       iov[3].iov_len = kDepthCount * sizeof(uint16_t);

                    size_t total_to_write = sizeof(hdr) + plen;
                    ssize_t w = ::writev(worker_stdin_fd, iov, 4);
                    if (w == (ssize_t)total_to_write) {
                        write_ok = true;
                    } else if (w >= 0) {
                        size_t off = 0;
                        for (int k = 0; k < 4; ++k) {
                            memcpy(tx_buf.data() + off, iov[k].iov_base, iov[k].iov_len);
                            off += iov[k].iov_len;
                        }
                        write_ok = write_exact_fd(worker_stdin_fd, tx_buf.data() + w, total_to_write - (size_t)w);
                    }
#endif

                    WireHeader rhdr{};
                    if (write_ok &&
                        read_worker_bytes(&rhdr, sizeof(rhdr)) &&
                        rhdr.magic == KV2_RESP_MAGIC &&
                        rhdr.payload_len == resp_body_bytes &&
                        read_worker_bytes(raw_resp.data(), resp_body_bytes)) {
                        ok = true;
                    }
                }
            }

            auto t1 = std::chrono::steady_clock::now();
            float infer_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
            double now_sec = std::chrono::duration<double>(t1.time_since_epoch()).count();
            slot.skeleton_infer_ms = infer_ms;
            slot.skeleton_fps = ok ? skel_fps_meter.tick(now_sec) : 0.0f;

            slot.body_count = 0;
            if (ok) {
                memcpy(slot.floor_clip_plane, raw_resp.data() + 0x00, 16);
                memcpy(slot.up_vector, raw_resp.data() + 0x10, 16);
                for (uint8_t s = 0; s < KV2_MAX_BODIES; ++s) {
                    const uint8_t* bptr = raw_resp.data() + 0x20 + (size_t)s * 0x410u;
                    uint32_t is_tracked = 0;
                    memcpy(&is_tracked, bptr + 0x3F8u, 4);
                    if (is_tracked == 0) continue;

                    Kv2Body& dst_b = slot.bodies[slot.body_count++];
                    dst_b.slot_index = s;
                    dst_b.is_tracked = 1;
                    dst_b.reserved = 0;
                    memcpy(&dst_b.tracking_id, bptr + 0x3F0u, 8);
                    memcpy(&dst_b.clipped_edges, bptr + 0x40Cu, 4);

                    for (int j = 0; j < KV2_JOINT_COUNT; ++j) {
                        Kv2Joint& dj = dst_b.joints[j];
                        const float* p4 = reinterpret_cast<const float*>(bptr + 0x000u + (size_t)j * 16u);
                        const float* q4 = reinterpret_cast<const float*>(bptr + 0x190u + (size_t)j * 16u);
                        const uint32_t* st_ptr = reinterpret_cast<const uint32_t*>(bptr + 0x320u + (size_t)j * 4u);

                        dj.pos[0] = p4[0];
                        dj.pos[1] = p4[1];
                        dj.pos[2] = p4[2];
                        if (cfg.mirror_skeleton) {
                            dj.pos[0] = -dj.pos[0];
                        }
                        dj.quat[0] = q4[0];
                        dj.quat[1] = q4[1];
                        dj.quat[2] = q4[2];
                        dj.quat[3] = q4[3];
                        dj.tracking_state = *st_ptr;

                        if (dj.tracking_state != KV2_TRACKING_NOT_TRACKED && dj.pos[2] > 0.05f) {
                            project_to_depth(dj.pos, dj.depth_uv);
                            project_to_color(dj.pos, dj.color_uv);
                        } else {
                            dj.depth_uv[0] = dj.depth_uv[1] = -1e6f;
                            dj.color_uv[0] = dj.color_uv[1] = -1e6f;
                        }
                    }
                }
                if (want_bidx) {
                    memcpy(slot.body_index.data(), raw_resp.data() + 0x1890u, kDepthCount);
                }
            }

            {
                std::lock_guard<std::mutex> lk(pool_mtx);
                slot.busy_skel = false;
                latest_published_slot = slot_idx;
                consumer_cv.notify_all();
            }
        }
    }

    void fill_view_locked(int idx, Kv2FrameView* out) {
        FrameSlot& s = slots[idx];
        s.readers++;
        memset(out, 0, sizeof(*out));
        out->frame_seq = s.frame_seq;
        out->timestamp_sec = s.timestamp_sec;
        out->sensor_fps = s.sensor_fps;
        out->skeleton_fps = s.skeleton_fps;
        out->skeleton_infer_ms = s.skeleton_infer_ms;
        out->stream_flags = s.stream_flags;

        out->color_bgrx = (s.stream_flags & KV2_STREAM_COLOR) ? s.color_bgrx.data() : nullptr;
        out->depth_mm = (s.stream_flags & KV2_STREAM_DEPTH) ? s.depth_mm.data() : nullptr;
        out->ir = (s.stream_flags & KV2_STREAM_IR) ? s.ir.data() : nullptr;
        out->registered_bgrx = (s.stream_flags & KV2_STREAM_REGISTERED_COLOR) ? s.registered_bgrx.data() : nullptr;
        out->undistorted_depth_mm = (s.stream_flags & KV2_STREAM_REGISTERED_COLOR) ? s.undistorted_mm.data() : nullptr;
        out->body_index = (s.stream_flags & KV2_STREAM_BODY_INDEX) ? s.body_index.data() : nullptr;

        memcpy(out->floor_clip_plane, s.floor_clip_plane, 16);
        memcpy(out->up_vector, s.up_vector, 16);
        out->body_count = s.body_count;
        for (uint32_t i = 0; i < s.body_count && i < KV2_MAX_BODIES; ++i) {
            out->bodies[i] = s.bodies[i];
        }
        out->_slot_id = idx;
        out->rgb_capture_timestamp_sec = s.rgb_capture_timestamp_sec;
        out->depth_capture_timestamp_sec = s.depth_capture_timestamp_sec;
        out->color_exposure_ms = s.color_exposure_ms;
        out->color_raw_timestamp_ticks = s.color_raw_timestamp_ticks;
        out->depth_raw_timestamp_ticks = s.depth_raw_timestamp_ticks;
        out->clock_sync_locked = s.clock_sync_locked;
    }
};

extern "C" {

KV2_API void kv2_default_config(Kv2Config* out_cfg) {
    if (!out_cfg) return;
    memset(out_cfg, 0, sizeof(*out_cfg));
    out_cfg->pipeline = KV2_PIPELINE_AUTO;
    out_cfg->stream_flags = KV2_STREAM_DEFAULT;
    out_cfg->mirror_skeleton = 0;
    out_cfg->exposure_anchor = KV2_EXPOSURE_ANCHOR_MID;
    out_cfg->rgb_latency_offset_sec = 0.0;
    out_cfg->rotate_180 = 0;
    out_cfg->_reserved_cfg = 0;
}

KV2_API Kv2Device* kv2_open(const Kv2Config* user_cfg, char* err_buf, size_t err_cap) {
    ignore_sigpipe_once();
#ifndef _WIN32
    // Keep kernel usbfs URB pool (~6.8 MB) safely below Ubuntu's default 16 MB usbfs_memory_mb limit.
    // On Windows, libfreenect2 uses its own 8x64 iso transfer pool tuned for the 64-handle poll() limit.
    setenv("LIBFREENECT2_IR_TRANSFERS", "24", 0);
#endif
    libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(libfreenect2::Logger::Warning));

    auto dev = std::make_unique<Kv2Device>();
    if (user_cfg) {
        dev->cfg = *user_cfg;
        if (dev->cfg.stream_flags == 0) dev->cfg.stream_flags = KV2_STREAM_DEFAULT;
        if (dev->cfg.exposure_anchor != KV2_EXPOSURE_ANCHOR_MID &&
            dev->cfg.exposure_anchor != KV2_EXPOSURE_ANCHOR_START &&
            dev->cfg.exposure_anchor != KV2_EXPOSURE_ANCHOR_END) {
            dev->cfg.exposure_anchor = KV2_EXPOSURE_ANCHOR_MID;
        }
        if (!std::isfinite(dev->cfg.rgb_latency_offset_sec)) {
            dev->cfg.rgb_latency_offset_sec = 0.0;
        }
        dev->cfg.rotate_180 = dev->cfg.rotate_180 ? 1 : 0;
        dev->cfg._reserved_cfg = 0;
    } else {
        kv2_default_config(&dev->cfg);
    }

    std::string lib_dir = shared_lib_dir();
    std::string repo_guess = dirname_of(lib_dir);

    if (dev->cfg.worker_exe && dev->cfg.worker_exe[0]) {
        dev->worker_exe_path = canonical_path(dev->cfg.worker_exe);
    } else if (getenv("KV2_WORKER_EXE")) {
        dev->worker_exe_path = canonical_path(getenv("KV2_WORKER_EXE"));
    } else {
        std::vector<std::string> candidates;
        const char* env_rt = getenv("KINECTV2_RUNTIME_ROOT");
#ifdef _WIN32
        if (env_rt && env_rt[0]) {
            std::string rt(env_rt);
            candidates.push_back(rt + "\\dist\\kinectv2_windows_bundle\\vvtechs_worker.exe");
            candidates.push_back(rt + "\\dist\\kinectv2_linux_bundle\\vvtechs_worker.exe");
            candidates.push_back(rt + "\\bundle\\vvtechs_worker.exe");
        }
        const char* local_appdata = getenv("LOCALAPPDATA");
        if (local_appdata && local_appdata[0]) {
            std::string rt = std::string(local_appdata) + "\\kinectv2-runtime";
            candidates.push_back(rt + "\\dist\\kinectv2_windows_bundle\\vvtechs_worker.exe");
            candidates.push_back(rt + "\\dist\\kinectv2_linux_bundle\\vvtechs_worker.exe");
            candidates.push_back(rt + "\\bundle\\vvtechs_worker.exe");
        }
        candidates.push_back(repo_guess + "\\dist\\kinectv2_windows_bundle\\vvtechs_worker.exe");
        candidates.push_back(repo_guess + "\\dist\\kinectv2_linux_bundle\\vvtechs_worker.exe");
        candidates.push_back(lib_dir + "\\..\\dist\\kinectv2_windows_bundle\\vvtechs_worker.exe");
        candidates.push_back(lib_dir + "\\..\\dist\\kinectv2_linux_bundle\\vvtechs_worker.exe");
        candidates.push_back(".\\dist\\kinectv2_windows_bundle\\vvtechs_worker.exe");
        candidates.push_back(".\\dist\\kinectv2_linux_bundle\\vvtechs_worker.exe");
#else
        const char* home = getenv("HOME");
        std::string home_dir = home ? home : "/root";
        if (env_rt && env_rt[0]) {
            std::string rt(env_rt);
            candidates.push_back(rt + "/dist/kinectv2_linux_bundle/vvtechs_worker.exe");
        }
        candidates.push_back(repo_guess + "/dist/kinectv2_linux_bundle/vvtechs_worker.exe");
        candidates.push_back(lib_dir + "/../dist/kinectv2_linux_bundle/vvtechs_worker.exe");
        candidates.push_back(home_dir + "/.local/share/kinectv2-runtime/dist/kinectv2_linux_bundle/vvtechs_worker.exe");
        candidates.push_back("./dist/kinectv2_linux_bundle/vvtechs_worker.exe");
#endif
        for (const auto& c : candidates) {
            if (file_exists(c)) {
                dev->worker_exe_path = canonical_path(c);
                break;
            }
        }
    }

    if (dev->cfg.dll_dir && dev->cfg.dll_dir[0]) {
        dev->dll_dir_path = canonical_path(dev->cfg.dll_dir);
    } else if (!dev->worker_exe_path.empty()) {
        dev->dll_dir_path = dirname_of(dev->worker_exe_path);
    }

#ifndef _WIN32
    auto find_in_path = [](const char* exe_name) -> std::string {
        const char* path_env = getenv("PATH");
        if (!path_env || !*path_env) return "";
        std::string paths(path_env);
        size_t start = 0;
        while (start <= paths.size()) {
            size_t sep = paths.find(':', start);
            std::string dir = (sep == std::string::npos)
                ? paths.substr(start)
                : paths.substr(start, sep - start);
            if (!dir.empty()) {
                std::string cand = dir + "/" + exe_name;
                if (access(cand.c_str(), X_OK) == 0) {
                    return cand;
                }
            }
            if (sep == std::string::npos) break;
            start = sep + 1;
        }
        return "";
    };

    const char* home = getenv("HOME");
    std::string home_dir = home ? home : "/root";
    if (dev->cfg.wine_binary && dev->cfg.wine_binary[0]) {
        dev->wine_bin_path = dev->cfg.wine_binary;
    } else if (access((home_dir + "/.local/bin/wine64").c_str(), X_OK) == 0) {
        dev->wine_bin_path = home_dir + "/.local/bin/wine64";
    } else {
        std::string w64 = find_in_path("wine64");
        if (!w64.empty()) {
            dev->wine_bin_path = w64;
        } else if (access((home_dir + "/.local/bin/wine").c_str(), X_OK) == 0) {
            dev->wine_bin_path = home_dir + "/.local/bin/wine";
        } else {
            std::string w = find_in_path("wine");
            dev->wine_bin_path = w.empty() ? "wine64" : w;
        }
    }

    const char* env_wineprefix = getenv("WINEPREFIX");
    if (dev->cfg.wineprefix && dev->cfg.wineprefix[0]) {
        dev->wineprefix_path = dev->cfg.wineprefix;
    } else if (env_wineprefix && env_wineprefix[0]) {
        dev->wineprefix_path = env_wineprefix;
    } else if (file_exists(home_dir + "/.wine-kinectv2")) {
        dev->wineprefix_path = home_dir + "/.wine-kinectv2";
    }
#endif

    if ((dev->cfg.stream_flags & KV2_STREAM_BODY) && !file_exists(dev->worker_exe_path)) {
        set_err(err_buf, err_cap, "vvtechs_worker.exe not found (pass Kv2Config.worker_exe or set KV2_WORKER_EXE)");
        return nullptr;
    }

    auto make_pipeline = [&]() -> libfreenect2::PacketPipeline* {
        auto try_pipe = [&](int mode) -> libfreenect2::PacketPipeline* {
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
            if (mode == KV2_PIPELINE_CUDA) {
                dev->pipeline_name = "CUDA";
                return new libfreenect2::CudaPacketPipeline();
            }
#endif
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
            if (mode == KV2_PIPELINE_OPENCL) {
                dev->pipeline_name = "OpenCL";
                return new libfreenect2::OpenCLPacketPipeline();
            }
#endif
            if (mode == KV2_PIPELINE_CPU) {
                dev->pipeline_name = "CPU";
                return new libfreenect2::CpuPacketPipeline();
            }
            return nullptr;
        };

        libfreenect2::PacketPipeline* p = nullptr;
        if (dev->cfg.pipeline == KV2_PIPELINE_AUTO) {
            int order[] = {KV2_PIPELINE_CUDA, KV2_PIPELINE_OPENCL, KV2_PIPELINE_CPU};
            for (int m : order) {
                p = try_pipe(m);
                if (p) break;
            }
        } else {
            p = try_pipe(dev->cfg.pipeline);
        }
        if (!p) {
            dev->pipeline_name = "CPU";
            p = new libfreenect2::CpuPacketPipeline();
        }
        return p;
    };

    for (int attempt = 0; attempt < 3; ++attempt) {
        int n_devs = dev->freenect2.enumerateDevices();
        if (n_devs <= 0) {
            if (attempt < 2) {
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                continue;
            }
#ifdef _WIN32
            set_err(
                err_buf,
                err_cap,
                "No Kinect v2 USB 3.0 sensor detected by libfreenect2 (on Windows, install UsbDk or bind libusbK to Xbox NUI Sensor composite parent VID 045E PID 02C4/02D8 via Zadig)"
            );
#else
            set_err(err_buf, err_cap, "No Kinect v2 USB 3.0 sensor detected by libfreenect2");
#endif
            return nullptr;
        }
        dev->serial_str = (dev->cfg.serial && dev->cfg.serial[0])
            ? std::string(dev->cfg.serial)
            : dev->freenect2.getDefaultDeviceSerialNumber();

        auto* raw_inner = make_pipeline();
        auto* wrapped = new TimestampedPipeline(
            std::unique_ptr<libfreenect2::PacketPipeline>(raw_inner),
            &dev->color_clock_sync,
            &dev->depth_clock_sync
        );
        dev->pipeline = wrapped;
        dev->ts_pipeline = wrapped;
        dev->f2_dev = dev->freenect2.openDevice(dev->serial_str, dev->pipeline);
        if (dev->f2_dev) {
            break;
        }
        dev->pipeline = nullptr; // openDevice deletes pipeline on failure
        dev->ts_pipeline = nullptr;
        if (attempt < 2) {
            std::this_thread::sleep_for(std::chrono::milliseconds(900));
        }
    }
    if (!dev->f2_dev) {
        set_err(err_buf, err_cap, "libfreenect2 failed to open Kinect v2 serial " + dev->serial_str);
        return nullptr;
    }
    // Keep status LEDs OFF until streaming actually starts (kv2_start)
    dev->set_device_leds(0u);

    unsigned int ftypes = 0;
    if (dev->cfg.stream_flags & (KV2_STREAM_DEPTH | KV2_STREAM_BODY | KV2_STREAM_REGISTERED_COLOR)) {
        ftypes |= libfreenect2::Frame::Depth;
    }
    if (dev->cfg.stream_flags & (KV2_STREAM_IR | KV2_STREAM_BODY)) {
        ftypes |= libfreenect2::Frame::Ir;
    }
    if (dev->cfg.stream_flags & (KV2_STREAM_COLOR | KV2_STREAM_REGISTERED_COLOR)) {
        ftypes |= libfreenect2::Frame::Color;
    }
    dev->listener = std::make_unique<libfreenect2::SyncMultiFrameListener>(ftypes);
    if (ftypes & libfreenect2::Frame::Color) {
        dev->f2_dev->setColorFrameListener(dev->listener.get());
    }
    if (ftypes & (libfreenect2::Frame::Depth | libfreenect2::Frame::Ir)) {
        dev->f2_dev->setIrAndDepthFrameListener(dev->listener.get());
    }

    // Pre-allocate all frame slots once (zero runtime malloc)
    for (int i = 0; i < kNumSlots; ++i) {
        if (dev->cfg.stream_flags & KV2_STREAM_COLOR) {
            dev->slots[i].color_bgrx.resize(kColorBytes, 0);
        }
        dev->slots[i].depth_mm.resize(kDepthCount, 0);
        dev->slots[i].ir.resize(kDepthCount, 0);
        if (dev->cfg.stream_flags & KV2_STREAM_REGISTERED_COLOR) {
            dev->slots[i].registered_bgrx.resize(kRegBytes, 0);
            dev->slots[i].undistorted_mm.resize(kDepthCount, 0.0f);
        }
        if (dev->cfg.stream_flags & KV2_STREAM_BODY_INDEX) {
            dev->slots[i].body_index.resize(kDepthCount, 255);
        }
    }

    return dev.release();
}

KV2_API int kv2_start(Kv2Device* dev, char* err_buf, size_t err_cap) {
    if (!dev) return -1;
    if (dev->running.load()) return 0;

    dev->color_clock_sync.reset();
    dev->depth_clock_sync.reset();
    if (dev->ts_pipeline) {
        dev->ts_pipeline->reset_taps();
    }

    bool want_rgb = (dev->cfg.stream_flags & (KV2_STREAM_COLOR | KV2_STREAM_REGISTERED_COLOR)) != 0;
    bool want_depth = (dev->cfg.stream_flags & (KV2_STREAM_DEPTH | KV2_STREAM_IR | KV2_STREAM_BODY | KV2_STREAM_REGISTERED_COLOR)) != 0;
    if (!dev->f2_dev->startStreams(want_rgb, want_depth)) {
        dev->set_device_leds(0u);
        set_err(err_buf, err_cap, "Freenect2Device::startStreams failed");
        return -1;
    }

    dev->ir_params = dev->f2_dev->getIrCameraParams();
    dev->color_params = dev->f2_dev->getColorCameraParams();
    dev->has_calib = true;
    dev->registration = std::make_unique<libfreenect2::Registration>(dev->ir_params, dev->color_params);

    if (dev->cfg.stream_flags & KV2_STREAM_BODY) {
        std::string werr;
        if (!dev->start_worker(werr)) {
            dev->f2_dev->stop();
            dev->set_device_leds(0u);
            set_err(err_buf, err_cap, werr);
            return -1;
        }
    }

    {
        std::lock_guard<std::mutex> lk(dev->pool_mtx);
        dev->pending_skel_slot = -1;
        dev->latest_published_slot = -1;
    }
    dev->running.store(true);
    if (dev->cfg.stream_flags & KV2_STREAM_BODY) {
        dev->skel_thread = std::thread(&Kv2Device::skel_loop, dev);
    }
    dev->capture_thread = std::thread(&Kv2Device::capture_loop, dev);
    return 0;
}

KV2_API void kv2_stop(Kv2Device* dev) {
    if (!dev) return;
    {
        std::lock_guard<std::mutex> lk(dev->pool_mtx);
        if (!dev->running.exchange(false)) return;
    }

    dev->skel_cv.notify_all();
    dev->consumer_cv.notify_all();
    if (dev->capture_thread.joinable()) dev->capture_thread.join();
    if (dev->skel_thread.joinable()) dev->skel_thread.join();

    dev->stop_worker();
    if (dev->f2_dev) {
        dev->f2_dev->stop();
        // Clear libfreenect2's stuck white LED immediately upon stream stop
        dev->set_device_leds(0u);
    }
}

KV2_API void kv2_close(Kv2Device* dev) {
    if (!dev) return;
    kv2_stop(dev);
    if (dev->f2_dev) {
        dev->set_device_leds(0u);
        dev->f2_dev->close();
    }
    // Destroy listener (and any queued CudaFrame/OpenCLFrame inside it) before deleting f2_dev/pipeline.
    dev->registration.reset();
    dev->listener.reset();
    if (dev->f2_dev) {
        delete dev->f2_dev; // Also deletes dev->pipeline (TimestampedPipeline) owned by Freenect2DeviceImpl
        dev->f2_dev = nullptr;
        dev->pipeline = nullptr;
        dev->ts_pipeline = nullptr;
    }
    delete dev;
}

KV2_API int kv2_wait_frame(Kv2Device* dev, uint64_t last_seq, int32_t timeout_ms, Kv2FrameView* out_frame) {
    if (!dev || !out_frame) return -1;
    std::unique_lock<std::mutex> lk(dev->pool_mtx);
    auto pred = [&]() {
        if (!dev->running.load(std::memory_order_relaxed)) return true;
        int idx = dev->latest_published_slot;
        return idx >= 0 && dev->slots[idx].frame_seq > last_seq;
    };
    if (timeout_ms < 0) {
        dev->consumer_cv.wait(lk, pred);
    } else {
        if (!dev->consumer_cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), pred)) {
            return 0;
        }
    }
    int idx = dev->latest_published_slot;
    if (idx < 0 || dev->slots[idx].frame_seq <= last_seq) {
        return dev->running.load() ? 0 : -1;
    }
    dev->fill_view_locked(idx, out_frame);
    return 1;
}

KV2_API int kv2_get_latest_frame(Kv2Device* dev, Kv2FrameView* out_frame) {
    if (!dev || !out_frame) return -1;
    std::lock_guard<std::mutex> lk(dev->pool_mtx);
    int idx = dev->latest_published_slot;
    if (idx < 0) return 0;
    dev->fill_view_locked(idx, out_frame);
    return 1;
}

KV2_API void kv2_release_frame(Kv2Device* dev, Kv2FrameView* frame) {
    if (!dev || !frame) return;
    int idx = frame->_slot_id;
    if (idx >= 0 && idx < kNumSlots) {
        std::lock_guard<std::mutex> lk(dev->pool_mtx);
        if (dev->slots[idx].readers > 0) {
            dev->slots[idx].readers--;
        }
    }
    frame->_slot_id = -1;
    frame->color_bgrx = nullptr;
    frame->depth_mm = nullptr;
    frame->ir = nullptr;
    frame->registered_bgrx = nullptr;
    frame->undistorted_depth_mm = nullptr;
    frame->body_index = nullptr;
}

KV2_API int kv2_reset_skeleton(Kv2Device* dev) {
    if (!dev) return -1;
    dev->reset_requested.store(true);
    return 0;
}

KV2_API void kv2_set_registered_color_enabled(Kv2Device* dev, int enabled) {
    if (!dev) return;
    dev->reg_enabled_atomic.store(enabled != 0, std::memory_order_relaxed);
}

KV2_API void kv2_get_memory_rss_mb(const Kv2Device* dev, float* out_host_rss_mb, float* out_worker_rss_mb) {
#ifdef _WIN32
    if (out_host_rss_mb) *out_host_rss_mb = read_handle_rss_mb(GetCurrentProcess());
    if (out_worker_rss_mb) *out_worker_rss_mb = (dev && dev->worker_proc != NULL) ? read_handle_rss_mb(dev->worker_proc) : 0.0f;
#else
    if (out_host_rss_mb) *out_host_rss_mb = read_pid_rss_mb(0);
    if (out_worker_rss_mb) *out_worker_rss_mb = (dev && dev->worker_pid > 0) ? read_pid_rss_mb(dev->worker_pid) : 0.0f;
#endif
}

KV2_API const char* kv2_get_serial(const Kv2Device* dev) {
    return dev ? dev->serial_str.c_str() : "";
}

KV2_API const char* kv2_get_pipeline_name(const Kv2Device* dev) {
    return dev ? dev->pipeline_name.c_str() : "";
}

KV2_API void kv2_get_intrinsics(const Kv2Device* dev, Kv2IrIntrinsics* out_ir, Kv2ColorIntrinsics* out_color) {
    if (!dev) return;
    if (!dev->has_calib) {
        if (out_ir) memset(out_ir, 0, sizeof(*out_ir));
        if (out_color) memset(out_color, 0, sizeof(*out_color));
        return;
    }
    const bool rot180 = dev->rotate_180_enabled();
    if (out_ir) {
        *out_ir = kv2::orientation::orient_ir_intrinsics(dev->raw_ir_intrinsics(), rot180);
    }
    if (out_color) {
        Kv2ColorIntrinsics raw_col{};
        raw_col.fx = dev->color_params.fx;
        raw_col.fy = dev->color_params.fy;
        raw_col.cx = dev->color_params.cx;
        raw_col.cy = dev->color_params.cy;
        *out_color = kv2::orientation::orient_color_intrinsics(raw_col, rot180);
    }
}

KV2_API void kv2_project_camera_to_depth(const Kv2Device* dev, const float pos_xyz[3], float out_uv[2]) {
    if (!dev || !pos_xyz || !out_uv) return;
    dev->project_to_depth(pos_xyz, out_uv);
}

KV2_API void kv2_project_camera_to_color(const Kv2Device* dev, const float pos_xyz[3], float out_uv[2]) {
    if (!dev || !pos_xyz || !out_uv) return;
    dev->project_to_color(pos_xyz, out_uv);
}

KV2_API int kv2_deproject_depth_to_camera(const Kv2Device* dev, int dx, int dy, float depth_mm, float out_xyz[3]) {
    if (!dev || !dev->has_calib || !out_xyz || depth_mm <= 1.0f) return -1;
    return kv2::orientation::deproject_depth_to_camera(
        dev->raw_ir_intrinsics(),
        dev->rotate_180_enabled(),
        dev->cfg.mirror_skeleton != 0,
        dx,
        dy,
        depth_mm,
        out_xyz
    );
}

KV2_API int kv2_map_depth_to_color(const Kv2Device* dev, int dx, int dy, float depth_mm, float out_color_uv[2]) {
    if (!dev || !dev->has_calib || !out_color_uv) return -1;
    return kv2::orientation::map_depth_to_color(
        dev->raw_ir_intrinsics(),
        dev->raw_color_extrinsics(),
        dev->rotate_180_enabled(),
        dev->cfg.mirror_skeleton != 0,
        dx,
        dy,
        depth_mm,
        out_color_uv
    );
}

KV2_API const char* kv2_joint_name(int joint_index) {
    if (joint_index < 0 || joint_index >= KV2_JOINT_COUNT) return "Unknown";
    return kJointNames[joint_index];
}

} /* extern "C" */
