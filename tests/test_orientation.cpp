#include "kinectv2_sdk.h"
#include "orientation.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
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

/* Realistic Kinect v2 factory calibration with non-zero radial & tangential distortion
 * and full 20-term cubic IR-to-Color warp polynomial + lens baseline shift. */
Kv2IrIntrinsics make_sample_ir_intrinsics() {
    Kv2IrIntrinsics ir{};
    ir.fx = 365.456f;
    ir.fy = 365.456f;
    ir.cx = 254.878f;
    ir.cy = 205.395f;
    ir.k1 = 0.0905474f;
    ir.k2 = -0.26819f;
    ir.k3 = 0.0950862f;
    ir.p1 = 0.00125f;
    ir.p2 = -0.00085f;
    return ir;
}

kv2::orientation::ColorExtrinsicsParams make_sample_color_extrinsics() {
    kv2::orientation::ColorExtrinsicsParams c{};
    c.fx = 1081.37f;
    c.fy = 1081.37f;
    c.cx = 959.5f;
    c.cy = 539.5f;
    c.shift_d = 863.0f;
    c.shift_m = 52.0f;

    c.mx_x3y0 = 0.00018f;
    c.mx_x0y3 = -0.00004f;
    c.mx_x2y1 = 0.00005f;
    c.mx_x1y2 = -0.00011f;
    c.mx_x2y0 = 0.0012f;
    c.mx_x0y2 = -0.0007f;
    c.mx_x1y1 = 0.0003f;
    c.mx_x1y0 = 0.635f;
    c.mx_x0y1 = 0.0031f;
    c.mx_x0y0 = 0.015f;

    c.my_x3y0 = -0.00003f;
    c.my_x0y3 = 0.00014f;
    c.my_x2y1 = -0.00009f;
    c.my_x1y2 = 0.00006f;
    c.my_x2y0 = -0.0005f;
    c.my_x0y2 = 0.0011f;
    c.my_x1y1 = -0.0002f;
    c.my_x1y0 = -0.0029f;
    c.my_x0y1 = 0.635f;
    c.my_x0y0 = -0.022f;
    return c;
}

void test_abi_layout() {
    static_assert(offsetof(Kv2Config, mirror_skeleton) == 48, "mirror_skeleton offset");
    static_assert(offsetof(Kv2Config, exposure_anchor) == 52, "exposure_anchor offset");
    static_assert(offsetof(Kv2Config, rgb_latency_offset_sec) == 56, "rgb_latency_offset_sec offset");
    static_assert(offsetof(Kv2Config, rotate_180) == 64, "rotate_180 offset");
    static_assert(offsetof(Kv2Config, _reserved_cfg) == 68, "_reserved_cfg offset");
    static_assert(sizeof(Kv2Config) == 72, "Kv2Config size must be 72 bytes");
    static_assert(sizeof(Kv2FrameView) == 7456, "Kv2FrameView size must be 7456 bytes");

    CHECK(!kv2::orientation::is_rotated_180(0));
    CHECK(kv2::orientation::is_rotated_180(1));
    CHECK(kv2::orientation::is_rotated_180(-3));
}

void test_bgrx_and_f32_image_rotation() {
    constexpr int W = 8;
    constexpr int H = 5;
    constexpr size_t N = static_cast<size_t>(W) * H;

    std::vector<uint8_t> src_bgrx(N * 4u);
    for (int r = 0; r < H; ++r) {
        for (int c = 0; c < W; ++c) {
            const size_t idx = (static_cast<size_t>(r) * W + c) * 4u;
            src_bgrx[idx + 0] = static_cast<uint8_t>(r * 10 + c);       /* B */
            src_bgrx[idx + 1] = static_cast<uint8_t>(100 + r);          /* G */
            src_bgrx[idx + 2] = static_cast<uint8_t>(200 + c);          /* R */
            src_bgrx[idx + 3] = 255u;                                   /* X */
        }
    }

    std::vector<uint8_t> dst_id(N * 4u, 0u);
    std::vector<uint8_t> dst_rot(N * 4u, 0u);
    std::vector<uint8_t> dst_rot2(N * 4u, 0u);

    kv2::orientation::copy_bgrx_frame(src_bgrx.data(), dst_id.data(), N, false);
    CHECK(dst_id == src_bgrx);

    kv2::orientation::copy_bgrx_frame(src_bgrx.data(), dst_rot.data(), N, true);
    for (int r = 0; r < H; ++r) {
        for (int c = 0; c < W; ++c) {
            const size_t d_idx = (static_cast<size_t>(r) * W + c) * 4u;
            const size_t s_idx = (static_cast<size_t>(H - 1 - r) * W + (W - 1 - c)) * 4u;
            /* Pixel channel order (B, G, R, X) must remain intact */
            CHECK(dst_rot[d_idx + 0] == src_bgrx[s_idx + 0]);
            CHECK(dst_rot[d_idx + 1] == src_bgrx[s_idx + 1]);
            CHECK(dst_rot[d_idx + 2] == src_bgrx[s_idx + 2]);
            CHECK(dst_rot[d_idx + 3] == src_bgrx[s_idx + 3]);
        }
    }

    /* Involution check: rotating twice restores exact original */
    kv2::orientation::copy_bgrx_frame(dst_rot.data(), dst_rot2.data(), N, true);
    CHECK(dst_rot2 == src_bgrx);

    /* Float32 undistorted depth plane */
    std::vector<float> src_f(N);
    for (size_t i = 0; i < N; ++i) src_f[i] = static_cast<float>(i) * 12.5f + 500.0f;
    std::vector<float> dst_f(N, 0.0f);
    std::vector<float> dst_f2(N, 0.0f);
    kv2::orientation::copy_f32_frame(src_f.data(), dst_f.data(), N, true);
    for (size_t i = 0; i < N; ++i) {
        CHECK(dst_f[i] == src_f[N - 1u - i]);
    }
    kv2::orientation::copy_f32_frame(dst_f.data(), dst_f2.data(), N, true);
    CHECK(dst_f2 == src_f);

    /* In-place rotation on odd length */
    std::vector<uint8_t> odd = {1, 2, 3, 4, 5};
    kv2::orientation::rotate_180_inplace(odd.data(), odd.size());
    CHECK(odd[0] == 5 && odd[1] == 4 && odd[2] == 3 && odd[3] == 2 && odd[4] == 1);

    /* In-place aliased copy_bgrx_frame & copy_f32_frame (even and odd counts) */
    std::vector<uint8_t> alias_bgrx = src_bgrx;
    kv2::orientation::copy_bgrx_frame(alias_bgrx.data(), alias_bgrx.data(), N, true);
    CHECK(alias_bgrx == dst_rot);
    kv2::orientation::copy_bgrx_frame(alias_bgrx.data(), alias_bgrx.data(), N, true);
    CHECK(alias_bgrx == src_bgrx);

    std::vector<uint8_t> odd_bgrx(5 * 4);
    for (size_t i = 0; i < 5; ++i) {
        odd_bgrx[i * 4 + 0] = static_cast<uint8_t>(10 + i);
        odd_bgrx[i * 4 + 1] = static_cast<uint8_t>(20 + i);
        odd_bgrx[i * 4 + 2] = static_cast<uint8_t>(30 + i);
        odd_bgrx[i * 4 + 3] = 255u;
    }
    std::vector<uint8_t> odd_bgrx_expected(5 * 4);
    kv2::orientation::copy_bgrx_frame(odd_bgrx.data(), odd_bgrx_expected.data(), 5, true);
    kv2::orientation::copy_bgrx_frame(odd_bgrx.data(), odd_bgrx.data(), 5, true);
    CHECK(odd_bgrx == odd_bgrx_expected);

    std::vector<float> alias_f = src_f;
    kv2::orientation::copy_f32_frame(alias_f.data(), alias_f.data(), N, true);
    CHECK(alias_f == dst_f);
    kv2::orientation::copy_f32_frame(alias_f.data(), alias_f.data(), N, false);
    CHECK(alias_f == dst_f);
}

void test_depth_and_ir_conversion_all_4_modes() {
    constexpr int W = 6;
    constexpr int H = 4;
    constexpr size_t N = static_cast<size_t>(W) * H;

    std::vector<float> raw_depth(N);
    std::vector<float> raw_ir(N);
    for (int r = 0; r < H; ++r) {
        for (int c = 0; c < W; ++c) {
            const size_t idx = static_cast<size_t>(r) * W + c;
            raw_depth[idx] = static_cast<float>((r + 1) * 1000 + (c + 1) * 10) + 0.4f;
            raw_ir[idx]    = static_cast<float>((r + 1) * 5000 + (c + 1) * 100);
        }
    }
    /* Edge values: negative, zero, NaN, +/-inf, max-boundary, overflow */
    raw_depth[0] = -10.0f;
    raw_depth[1] = std::numeric_limits<float>::quiet_NaN();
    raw_depth[2] = 70000.0f;
    raw_depth[3] = 0.0f;
    raw_depth[4] = 65534.9f;
    raw_depth[5] = 65535.0f;
    raw_depth[6] = std::numeric_limits<float>::infinity();
    raw_depth[7] = -std::numeric_limits<float>::infinity();
    raw_ir[0] = -1.0f;
    raw_ir[1] = std::numeric_limits<float>::quiet_NaN();
    raw_ir[2] = 90000.0f;
    raw_ir[3] = 0.0f;
    raw_ir[4] = 65534.9f;
    raw_ir[5] = 65535.0f;
    raw_ir[6] = std::numeric_limits<float>::infinity();
    raw_ir[7] = -std::numeric_limits<float>::infinity();

    const bool combos[4][2] = {
        {false, false},
        {false, true},
        {true,  false},
        {true,  true},
    };

    for (const auto& combo : combos) {
        const bool rot180 = combo[0];
        const bool mirror = combo[1];
        std::vector<uint16_t> out_depth(N, 999u);
        std::vector<uint16_t> out_ir(N, 999u);

        kv2::orientation::convert_float_depth_to_u16(raw_depth.data(), out_depth.data(), W, H, rot180, mirror);
        kv2::orientation::convert_float_ir_to_u16(raw_ir.data(), out_ir.data(), W, H, rot180, mirror);

        for (int r = 0; r < H; ++r) {
            for (int c = 0; c < W; ++c) {
                int sr = 0, sc = 0;
                kv2::orientation::map_output_depth_pixel_to_raw(c, r, W, H, rot180, mirror, sc, sr);
                const float vd = raw_depth[static_cast<size_t>(sr) * W + sc];
                const uint16_t exp_d = (vd > 0.0f && vd < 65535.0f) ? static_cast<uint16_t>(vd + 0.5f) : 0u;
                const float vi = raw_ir[static_cast<size_t>(sr) * W + sc];
                const uint16_t exp_i = (vi > 0.0f) ? ((vi >= 65535.0f) ? 65535u : static_cast<uint16_t>(vi + 0.5f)) : 0u;

                CHECK(out_depth[static_cast<size_t>(r) * W + c] == exp_d);
                CHECK(out_ir[static_cast<size_t>(r) * W + c] == exp_i);
            }
        }
    }
}

void test_intrinsics_and_worker_principal_point() {
    const Kv2IrIntrinsics raw_ir = make_sample_ir_intrinsics();
    const Kv2IrIntrinsics id_ir = kv2::orientation::orient_ir_intrinsics(raw_ir, false);
    CHECK(id_ir.cx == raw_ir.cx && id_ir.cy == raw_ir.cy && id_ir.p1 == raw_ir.p1 && id_ir.p2 == raw_ir.p2);

    const Kv2IrIntrinsics rot_ir = kv2::orientation::orient_ir_intrinsics(raw_ir, true);
    CHECK(std::fabs(rot_ir.fx - raw_ir.fx) < 1e-6f);
    CHECK(std::fabs(rot_ir.fy - raw_ir.fy) < 1e-6f);
    CHECK(std::fabs(rot_ir.cx - (511.0f - raw_ir.cx)) < 1e-5f);
    CHECK(std::fabs(rot_ir.cy - (423.0f - raw_ir.cy)) < 1e-5f);
    CHECK(rot_ir.k1 == raw_ir.k1 && rot_ir.k2 == raw_ir.k2 && rot_ir.k3 == raw_ir.k3);
    CHECK(std::fabs(rot_ir.p1 - (-raw_ir.p1)) < 1e-7f);
    CHECK(std::fabs(rot_ir.p2 - (-raw_ir.p2)) < 1e-7f);

    /* Involution check */
    const Kv2IrIntrinsics rot2_ir = kv2::orientation::orient_ir_intrinsics(rot_ir, true);
    CHECK(std::fabs(rot2_ir.cx - raw_ir.cx) < 1e-4f);
    CHECK(std::fabs(rot2_ir.cy - raw_ir.cy) < 1e-4f);
    CHECK(std::fabs(rot2_ir.p1 - raw_ir.p1) < 1e-7f);
    CHECK(std::fabs(rot2_ir.p2 - raw_ir.p2) < 1e-7f);

    Kv2ColorIntrinsics raw_col{1081.37f, 1081.37f, 959.5f, 539.5f};
    const Kv2ColorIntrinsics rot_col = kv2::orientation::orient_color_intrinsics(raw_col, true);
    CHECK(std::fabs(rot_col.fx - raw_col.fx) < 1e-6f);
    CHECK(std::fabs(rot_col.fy - raw_col.fy) < 1e-6f);
    CHECK(std::fabs(rot_col.cx - (1919.0f - raw_col.cx)) < 1e-5f);
    CHECK(std::fabs(rot_col.cy - (1079.0f - raw_col.cy)) < 1e-5f);

    /* Worker principal point across all 4 (rotate_180, mirror) modes */
    float wcx = 0.0f, wcy = 0.0f;
    kv2::orientation::worker_principal_point(raw_ir.cx, raw_ir.cy, false, false, wcx, wcy);
    CHECK(wcx == raw_ir.cx && wcy == raw_ir.cy);

    kv2::orientation::worker_principal_point(raw_ir.cx, raw_ir.cy, false, true, wcx, wcy);
    CHECK(std::fabs(wcx - (511.0f - raw_ir.cx)) < 1e-5f && wcy == raw_ir.cy);

    kv2::orientation::worker_principal_point(raw_ir.cx, raw_ir.cy, true, false, wcx, wcy);
    CHECK(std::fabs(wcx - (511.0f - raw_ir.cx)) < 1e-5f && std::fabs(wcy - (423.0f - raw_ir.cy)) < 1e-5f);

    kv2::orientation::worker_principal_point(raw_ir.cx, raw_ir.cy, true, true, wcx, wcy);
    CHECK(wcx == raw_ir.cx && std::fabs(wcy - (423.0f - raw_ir.cy)) < 1e-5f);
}

void test_depth_projection_matches_oriented_intrinsics() {
    const Kv2IrIntrinsics raw_ir = make_sample_ir_intrinsics();
    const Kv2IrIntrinsics oriented_ir = kv2::orientation::orient_ir_intrinsics(raw_ir, true);

    const float xs[] = {-0.8f, -0.3f, 0.0f, 0.25f, 0.7f};
    const float ys[] = {-0.6f, -0.2f, 0.0f, 0.35f, 0.6f};
    const float zs[] = {0.8f, 1.8f, 3.2f};

    for (bool mirror : {false, true}) {
        for (float z : zs) {
            for (float y : ys) {
                for (float x : xs) {
                    const float xyz[3] = {x, y, z};
                    float uv_via_raw[2] = {0.0f, 0.0f};
                    float uv_via_oriented[2] = {0.0f, 0.0f};

                    kv2::orientation::project_camera_to_depth(raw_ir, true, mirror, xyz, uv_via_raw);
                    kv2::orientation::project_camera_to_depth(oriented_ir, false, mirror, xyz, uv_via_oriented);

                    CHECK(std::fabs(uv_via_raw[0] - uv_via_oriented[0]) < 1e-4f);
                    CHECK(std::fabs(uv_via_raw[1] - uv_via_oriented[1]) < 1e-4f);
                }
            }
        }
    }
}

void test_deproject_and_project_roundtrip() {
    const Kv2IrIntrinsics raw_ir = make_sample_ir_intrinsics();
    const int dxs[] = {40, 140, 255, 370, 470};
    const int dys[] = {40, 120, 211, 310, 385};
    const float depths_mm[] = {800.0f, 1800.0f, 3500.0f};

    for (bool rot180 : {false, true}) {
        for (float z_mm : depths_mm) {
            for (int dy : dys) {
                for (int dx : dxs) {
                    float xyz[3] = {0.0f, 0.0f, 0.0f};
                    CHECK(kv2::orientation::deproject_depth_to_camera(raw_ir, rot180, false, dx, dy, z_mm, xyz) == 0);
                    CHECK(std::fabs(xyz[2] - z_mm * 0.001f) < 1e-6f);

                    float uv[2] = {0.0f, 0.0f};
                    kv2::orientation::project_camera_to_depth(raw_ir, rot180, false, xyz, uv);
                    CHECK(std::fabs(uv[0] - static_cast<float>(dx)) < 1e-2f);
                    CHECK(std::fabs(uv[1] - static_cast<float>(dy)) < 1e-2f);

                    if (rot180) {
                        /* Verify upright (dx, dy) corresponds to (-X, -Y, +Z) of raw (511-dx, 423-dy) */
                        float xyz_raw[3] = {0.0f, 0.0f, 0.0f};
                        CHECK(kv2::orientation::deproject_depth_to_camera(
                            raw_ir, false, false, 511 - dx, 423 - dy, z_mm, xyz_raw) == 0);
                        CHECK(std::fabs(xyz[0] - (-xyz_raw[0])) < 1e-6f);
                        CHECK(std::fabs(xyz[1] - (-xyz_raw[1])) < 1e-6f);
                        CHECK(std::fabs(xyz[2] - xyz_raw[2]) < 1e-6f);
                    }
                }
            }
        }
    }
}

void test_color_projection_and_map_depth_to_color_parity() {
    const Kv2IrIntrinsics raw_ir = make_sample_ir_intrinsics();
    const kv2::orientation::ColorExtrinsicsParams raw_col = make_sample_color_extrinsics();

    const int dxs[] = {64, 180, 256, 360, 448};
    const int dys[] = {64, 150, 212, 300, 360};
    const float depths_mm[] = {1000.0f, 2200.0f, 3800.0f};

    for (float z_mm : depths_mm) {
        for (int dy : dys) {
            for (int dx : dxs) {
                /* 1. rot180=true, mirror=false vs raw pixel (511-dx, 423-dy) */
                float col_rot[2] = {0.0f, 0.0f};
                float col_raw[2] = {0.0f, 0.0f};
                CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, true, false, dx, dy, z_mm, col_rot) == 0);
                CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, false, false, 511 - dx, 423 - dy, z_mm, col_raw) == 0);
                CHECK(std::fabs(col_rot[0] - (1919.0f - col_raw[0])) < 1e-3f);
                CHECK(std::fabs(col_rot[1] - (1079.0f - col_raw[1])) < 1e-3f);

                /* 2. rot180=true, mirror=true vs raw pixel (dx, 423-dy) */
                float col_rot_mir[2] = {0.0f, 0.0f};
                float col_raw_vflip[2] = {0.0f, 0.0f};
                CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, true, true, dx, dy, z_mm, col_rot_mir) == 0);
                CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, false, false, dx, 423 - dy, z_mm, col_raw_vflip) == 0);
                CHECK(std::fabs(col_rot_mir[0] - (1919.0f - col_raw_vflip[0])) < 1e-3f);
                CHECK(std::fabs(col_rot_mir[1] - (1079.0f - col_raw_vflip[1])) < 1e-3f);
            }
        }
    }
}

void test_invalid_sentinel_guards() {
    const Kv2IrIntrinsics raw_ir = make_sample_ir_intrinsics();
    const kv2::orientation::ColorExtrinsicsParams raw_col = make_sample_color_extrinsics();

    const float bad_xyz[3] = {0.1f, 0.2f, 0.0f};
    float uv_d[2] = {0.0f, 0.0f};
    float uv_c[2] = {0.0f, 0.0f};
    kv2::orientation::project_camera_to_depth(raw_ir, true, false, bad_xyz, uv_d);
    kv2::orientation::project_camera_to_color(raw_ir, raw_col, true, false, bad_xyz, uv_c);
    CHECK(uv_d[0] == -1e6f && uv_d[1] == -1e6f);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);

    /* Non-finite XYZ and non-finite/degenerate intrinsics must fail cleanly */
    const float nan_v = std::numeric_limits<float>::quiet_NaN();
    const float inf_v = std::numeric_limits<float>::infinity();
    const float nan_xyz[3] = {0.1f, 0.2f, nan_v};
    const float inf_xyz[3] = {inf_v, 0.2f, 2.0f};
    kv2::orientation::project_camera_to_depth(raw_ir, true, false, nan_xyz, uv_d);
    kv2::orientation::project_camera_to_color(raw_ir, raw_col, true, false, nan_xyz, uv_c);
    CHECK(uv_d[0] == -1e6f && uv_d[1] == -1e6f);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);
    kv2::orientation::project_camera_to_depth(raw_ir, true, false, inf_xyz, uv_d);
    kv2::orientation::project_camera_to_color(raw_ir, raw_col, true, false, inf_xyz, uv_c);
    CHECK(uv_d[0] == -1e6f && uv_d[1] == -1e6f);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);

    kv2::orientation::ColorExtrinsicsParams zero_col{};
    const float ok_xyz[3] = {0.1f, 0.2f, 2.0f};
    kv2::orientation::project_camera_to_color(raw_ir, zero_col, true, false, ok_xyz, uv_c);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);

    float out_xyz[3] = {0.0f, 0.0f, 0.0f};
    CHECK(kv2::orientation::deproject_depth_to_camera(raw_ir, true, false, 100, 100, 0.5f, out_xyz) == -1);
    CHECK(kv2::orientation::deproject_depth_to_camera(raw_ir, true, false, 100, 100, nan_v, out_xyz) == -1);
    CHECK(kv2::orientation::deproject_depth_to_camera(raw_ir, true, false, 100, 100, inf_v, out_xyz) == -1);
    CHECK(kv2::orientation::deproject_depth_to_camera(raw_ir, true, false, 100, 100, 1500.0f, nullptr) == -1);
    Kv2IrIntrinsics zero_ir{};
    CHECK(kv2::orientation::deproject_depth_to_camera(zero_ir, true, false, 100, 100, 1500.0f, out_xyz) == -1);

    CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, true, false, 100, 100, 0.0f, uv_c) == -1);
    CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, true, false, 100, 100, nan_v, uv_c) == -1);
    CHECK(kv2::orientation::map_depth_to_color(raw_ir, raw_col, true, false, 100, 100, 1500.0f, nullptr) == -1);
    CHECK(kv2::orientation::map_depth_to_color(raw_ir, zero_col, true, false, 100, 100, 1500.0f, uv_c) == -1);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);

    /* Non-finite intrinsics must fail cleanly without propagating NaN/Inf */
    Kv2IrIntrinsics nan_ir = raw_ir;
    nan_ir.fx = nan_v;
    kv2::orientation::project_camera_to_depth(nan_ir, true, false, ok_xyz, uv_d);
    CHECK(uv_d[0] == -1e6f && uv_d[1] == -1e6f);
    CHECK(kv2::orientation::deproject_depth_to_camera(nan_ir, true, false, 100, 100, 1500.0f, out_xyz) == -1);

    kv2::orientation::ColorExtrinsicsParams nan_col = raw_col;
    nan_col.fx = nan_v;
    kv2::orientation::project_camera_to_color(raw_ir, nan_col, true, false, ok_xyz, uv_c);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);
    CHECK(kv2::orientation::map_depth_to_color(raw_ir, nan_col, true, false, 100, 100, 1500.0f, uv_c) == -1);

    kv2::orientation::ColorExtrinsicsParams inf_col = raw_col;
    inf_col.shift_d = inf_v;
    kv2::orientation::project_camera_to_color(raw_ir, inf_col, true, false, ok_xyz, uv_c);
    CHECK(uv_c[0] == -1e6f && uv_c[1] == -1e6f);
    CHECK(kv2::orientation::map_depth_to_color(raw_ir, inf_col, true, false, 100, 100, 1500.0f, uv_c) == -1);

    /* In-place transform_camera_xyz aliasing and null guards */
    for (bool rot180 : {false, true}) {
        for (bool mirror : {false, true}) {
            float p[3] = {0.35f, -0.25f, 1.8f};
            float expected[3] = {0.0f, 0.0f, 0.0f};
            kv2::orientation::transform_camera_xyz(p, rot180, mirror, expected);
            kv2::orientation::transform_camera_xyz(p, rot180, mirror, p);
            CHECK(p[0] == expected[0] && p[1] == expected[1] && p[2] == expected[2]);
            /* Involution */
            kv2::orientation::transform_camera_xyz(p, rot180, mirror, p);
            CHECK(p[0] == 0.35f && p[1] == -0.25f && p[2] == 1.8f);
        }
    }

    /* Null-pointer and zero-dimension buffer guards must not crash */
    kv2::orientation::rotate_180_inplace<uint8_t>(nullptr, 10);
    kv2::orientation::copy_bgrx_frame(nullptr, nullptr, 10, true);
    kv2::orientation::copy_f32_frame(nullptr, nullptr, 10, true);
    kv2::orientation::convert_float_depth_to_u16(nullptr, nullptr, 0, 0, true, false);
    kv2::orientation::convert_float_ir_to_u16(nullptr, nullptr, -1, 4, true, true);
    kv2::orientation::rotate_uv_180(10.0f, 20.0f, 512, 424, true, nullptr);
    kv2::orientation::transform_camera_xyz(nullptr, true, false, out_xyz);
    kv2::orientation::transform_camera_xyz(ok_xyz, true, false, nullptr);
    kv2::orientation::project_camera_to_depth(raw_ir, true, false, nullptr, uv_d);
    kv2::orientation::project_camera_to_color(raw_ir, raw_col, true, false, ok_xyz, nullptr);
}

} /* namespace */

int main() {
    test_abi_layout();
    test_bgrx_and_f32_image_rotation();
    test_depth_and_ir_conversion_all_4_modes();
    test_intrinsics_and_worker_principal_point();
    test_depth_projection_matches_oriented_intrinsics();
    test_deproject_and_project_roundtrip();
    test_color_projection_and_map_depth_to_color_parity();
    test_invalid_sentinel_guards();

    if (g_failures > 0) {
        std::fprintf(stderr, "RESULT: %d ORIENTATION TEST FAILURE(S).\n", g_failures);
        return 1;
    }
    std::printf("RESULT: ALL ORIENTATION UNIT TESTS PASSED.\n");
    return 0;
}
