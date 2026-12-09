#ifndef KINECTV2_ORIENTATION_HPP_
#define KINECTV2_ORIENTATION_HPP_

#include "kinectv2_sdk.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace kv2 {
namespace orientation {

/* Full Kinect v2 color registration polynomial & lens baseline parameters
 * (matches libfreenect2::Freenect2Device::ColorCameraParams without requiring libfreenect2 headers). */
struct ColorExtrinsicsParams {
    float fx = 0.0f, fy = 0.0f;
    float cx = 0.0f, cy = 0.0f;
    float shift_d = 0.0f, shift_m = 0.0f;
    float mx_x3y0 = 0.0f, mx_x0y3 = 0.0f, mx_x2y1 = 0.0f, mx_x1y2 = 0.0f;
    float mx_x2y0 = 0.0f, mx_x0y2 = 0.0f, mx_x1y1 = 0.0f;
    float mx_x1y0 = 0.0f, mx_x0y1 = 0.0f, mx_x0y0 = 0.0f;
    float my_x3y0 = 0.0f, my_x0y3 = 0.0f, my_x2y1 = 0.0f, my_x1y2 = 0.0f;
    float my_x2y0 = 0.0f, my_x0y2 = 0.0f, my_x1y1 = 0.0f;
    float my_x1y0 = 0.0f, my_x0y1 = 0.0f, my_x0y0 = 0.0f;
};

constexpr bool is_rotated_180(int32_t rotate_180_flag) noexcept {
    return rotate_180_flag != 0;
}

/* Rotate a 1D pixel buffer by 180 degrees in-place (reverses element order). */
template <typename T>
inline void rotate_180_inplace(T* buf, size_t pixel_count) {
    if (!buf || pixel_count <= 1u) return;
    std::reverse(buf, buf + pixel_count);
}

/* Copy a contiguous 4-byte-per-pixel BGRX image, optionally rotating 180 degrees
 * while preserving each pixel's B, G, R, X byte ordering intact. */
inline void copy_bgrx_frame(
    const uint8_t* src,
    uint8_t* dst,
    size_t pixel_count,
    bool rotate_180
) {
    if (!src || !dst || pixel_count == 0u) return;
    if (!rotate_180) {
        if (src != dst) {
            std::memcpy(dst, src, pixel_count * 4u);
        }
        return;
    }
    if (src == dst) {
        const size_t half = pixel_count / 2u;
        for (size_t i = 0; i < half; ++i) {
            const size_t a_idx = i * 4u;
            const size_t b_idx = (pixel_count - 1u - i) * 4u;
            uint32_t pa = 0u;
            uint32_t pb = 0u;
            std::memcpy(&pa, dst + a_idx, sizeof(pa));
            std::memcpy(&pb, dst + b_idx, sizeof(pb));
            std::memcpy(dst + a_idx, &pb, sizeof(pb));
            std::memcpy(dst + b_idx, &pa, sizeof(pa));
        }
        return;
    }
    for (size_t i = 0; i < pixel_count; ++i) {
        const size_t s_idx = (pixel_count - 1u - i) * 4u;
        const size_t d_idx = i * 4u;
        uint32_t px = 0u;
        std::memcpy(&px, src + s_idx, sizeof(px));
        std::memcpy(dst + d_idx, &px, sizeof(px));
    }
}

/* Copy a contiguous float32 single-channel image (e.g. undistorted_depth_mm), optionally rotating 180 degrees. */
inline void copy_f32_frame(
    const float* src,
    float* dst,
    size_t pixel_count,
    bool rotate_180
) {
    if (!src || !dst || pixel_count == 0u) return;
    if (!rotate_180) {
        if (src != dst) {
            std::memcpy(dst, src, pixel_count * sizeof(float));
        }
        return;
    }
    if (src == dst) {
        rotate_180_inplace(dst, pixel_count);
        return;
    }
    for (size_t i = 0; i < pixel_count; ++i) {
        dst[i] = src[pixel_count - 1u - i];
    }
}

/* Fused float32 millimeter depth -> uint16_t conversion with optional 180-degree rotation
 * and optional horizontal mirror (applied in the upright output orientation).
 * Row mapping: r_src = rotate_180 ? (height - 1 - r) : r
 * Col mapping: c_src = (rotate_180 != mirror_horizontal) ? (width - 1 - c) : c */
inline void convert_float_depth_to_u16(
    const float* src,
    uint16_t* dst,
    int width,
    int height,
    bool rotate_180,
    bool mirror_horizontal
) {
    if (!src || !dst || width <= 0 || height <= 0) return;
    const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height);
    const bool flip_col = (rotate_180 != mirror_horizontal);

    if (!rotate_180 && !flip_col) {
        for (size_t i = 0; i < count; ++i) {
            const float v = src[i];
            dst[i] = (v > 0.0f && v < 65535.0f) ? static_cast<uint16_t>(v + 0.5f) : 0u;
        }
        return;
    }
    if (rotate_180 && flip_col) {
        /* Pure 180-degree rotation: flat pixel reversal */
        for (size_t i = 0; i < count; ++i) {
            const float v = src[count - 1u - i];
            dst[i] = (v > 0.0f && v < 65535.0f) ? static_cast<uint16_t>(v + 0.5f) : 0u;
        }
        return;
    }

    for (int r = 0; r < height; ++r) {
        const int sr = rotate_180 ? (height - 1 - r) : r;
        const float* srow = src + static_cast<size_t>(sr) * static_cast<size_t>(width);
        uint16_t* drow = dst + static_cast<size_t>(r) * static_cast<size_t>(width);
        if (flip_col) {
            for (int c = 0; c < width; ++c) {
                const float v = srow[width - 1 - c];
                drow[c] = (v > 0.0f && v < 65535.0f) ? static_cast<uint16_t>(v + 0.5f) : 0u;
            }
        } else {
            for (int c = 0; c < width; ++c) {
                const float v = srow[c];
                drow[c] = (v > 0.0f && v < 65535.0f) ? static_cast<uint16_t>(v + 0.5f) : 0u;
            }
        }
    }
}

/* Fused float32 IR amplitude -> uint16_t conversion with optional 180-degree rotation
 * and optional horizontal mirror (applied in the upright output orientation). */
inline void convert_float_ir_to_u16(
    const float* src,
    uint16_t* dst,
    int width,
    int height,
    bool rotate_180,
    bool mirror_horizontal
) {
    if (!src || !dst || width <= 0 || height <= 0) return;
    const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height);
    const bool flip_col = (rotate_180 != mirror_horizontal);

    auto clamp_ir = [](float v) -> uint16_t {
        return (v > 0.0f) ? ((v >= 65535.0f) ? 65535u : static_cast<uint16_t>(v + 0.5f)) : 0u;
    };

    if (!rotate_180 && !flip_col) {
        for (size_t i = 0; i < count; ++i) {
            dst[i] = clamp_ir(src[i]);
        }
        return;
    }
    if (rotate_180 && flip_col) {
        for (size_t i = 0; i < count; ++i) {
            dst[i] = clamp_ir(src[count - 1u - i]);
        }
        return;
    }

    for (int r = 0; r < height; ++r) {
        const int sr = rotate_180 ? (height - 1 - r) : r;
        const float* srow = src + static_cast<size_t>(sr) * static_cast<size_t>(width);
        uint16_t* drow = dst + static_cast<size_t>(r) * static_cast<size_t>(width);
        if (flip_col) {
            for (int c = 0; c < width; ++c) {
                drow[c] = clamp_ir(srow[width - 1 - c]);
            }
        } else {
            for (int c = 0; c < width; ++c) {
                drow[c] = clamp_ir(srow[c]);
            }
        }
    }
}

/* Map an output Depth/IR pixel (dx, dy) back to raw physical sensor pixel (raw_dx, raw_dy). */
inline void map_output_depth_pixel_to_raw(
    int dx,
    int dy,
    int width,
    int height,
    bool rotate_180,
    bool mirror_horizontal,
    int& out_raw_dx,
    int& out_raw_dy
) {
    const bool flip_col = (rotate_180 != mirror_horizontal);
    out_raw_dx = flip_col ? (width - 1 - dx) : dx;
    out_raw_dy = rotate_180 ? (height - 1 - dy) : dy;
}

/* Rotate a valid image pixel coordinate (u, v) by 180 degrees around the image center. */
inline void rotate_uv_180(
    float u,
    float v,
    int width,
    int height,
    bool rotate_180,
    float out_uv[2]
) {
    if (!out_uv) return;
    if (rotate_180) {
        out_uv[0] = static_cast<float>(width - 1) - u;
        out_uv[1] = static_cast<float>(height - 1) - v;
    } else {
        out_uv[0] = u;
        out_uv[1] = v;
    }
}

/* Exact involution mapping 3D CameraSpace points between output space and raw sensor space:
 * - rotate_180 rotates by 180 deg around +Z: (x, y, z) -> (-x, -y, z).
 * - mirror_horizontal flips X in output CameraSpace: x -> -x. */
inline void transform_camera_xyz(
    const float in_xyz[3],
    bool rotate_180,
    bool mirror_horizontal,
    float out_xyz[3]
) {
    if (!in_xyz || !out_xyz) return;
    const float sx = (rotate_180 != mirror_horizontal) ? -1.0f : 1.0f;
    const float sy = rotate_180 ? -1.0f : 1.0f;
    out_xyz[0] = sx * in_xyz[0];
    out_xyz[1] = sy * in_xyz[1];
    out_xyz[2] = in_xyz[2];
}

/* Transform raw factory IR/Depth intrinsics into upright 180-deg rotated sensor frame:
 * - Principal point mirrors across both axes: cx' = (W - 1) - cx, cy' = (H - 1) - cy.
 * - Radial distortion (k1, k2, k3) is even in r and invariant.
 * - Tangential distortion (p1, p2) negates: p1' = -p1, p2' = -p2. */
inline Kv2IrIntrinsics orient_ir_intrinsics(
    const Kv2IrIntrinsics& raw,
    bool rotate_180
) {
    Kv2IrIntrinsics out = raw;
    if (rotate_180) {
        out.cx = static_cast<float>(KV2_DEPTH_WIDTH - 1) - raw.cx;
        out.cy = static_cast<float>(KV2_DEPTH_HEIGHT - 1) - raw.cy;
        out.p1 = -raw.p1;
        out.p2 = -raw.p2;
    }
    return out;
}

/* Transform raw factory Color intrinsics into upright 180-deg rotated sensor frame. */
inline Kv2ColorIntrinsics orient_color_intrinsics(
    const Kv2ColorIntrinsics& raw,
    bool rotate_180
) {
    Kv2ColorIntrinsics out = raw;
    if (rotate_180) {
        out.cx = static_cast<float>(KV2_COLOR_WIDTH - 1) - raw.cx;
        out.cy = static_cast<float>(KV2_COLOR_HEIGHT - 1) - raw.cy;
    }
    return out;
}

/* Principal point of the depth/IR buffer passed to vvtechs_worker (SET_INTRINSICS). */
inline void worker_principal_point(
    float raw_cx,
    float raw_cy,
    bool rotate_180,
    bool mirror_horizontal,
    float& out_cx,
    float& out_cy
) {
    const bool flip_col = (rotate_180 != mirror_horizontal);
    out_cx = flip_col ? (static_cast<float>(KV2_DEPTH_WIDTH - 1) - raw_cx) : raw_cx;
    out_cy = rotate_180 ? (static_cast<float>(KV2_DEPTH_HEIGHT - 1) - raw_cy) : raw_cy;
}

/* Project a 3D CameraSpace point onto the 512x424 Depth/IR image (respecting rotate_180 & mirror). */
inline void project_camera_to_depth(
    const Kv2IrIntrinsics& raw_ir,
    bool rotate_180,
    bool mirror_horizontal,
    const float pos_xyz[3],
    float out_uv[2]
) {
    if (!pos_xyz || !out_uv) return;
    if (!std::isfinite(pos_xyz[0]) || !std::isfinite(pos_xyz[1]) ||
        !std::isfinite(pos_xyz[2]) || pos_xyz[2] <= 1e-4f ||
        !std::isfinite(raw_ir.fx) || !std::isfinite(raw_ir.fy) ||
        !std::isfinite(raw_ir.cx) || !std::isfinite(raw_ir.cy)) {
        out_uv[0] = -1e6f;
        out_uv[1] = -1e6f;
        return;
    }
    float raw_xyz[3];
    transform_camera_xyz(pos_xyz, rotate_180, mirror_horizontal, raw_xyz);

    const float nx = raw_xyz[0] / raw_xyz[2];
    const float ny = (-raw_xyz[1]) / raw_xyz[2];
    const float r2 = nx * nx + ny * ny;
    const float dxdy2 = 2.0f * nx * ny;
    const float kr = 1.0f + ((raw_ir.k3 * r2 + raw_ir.k2) * r2 + raw_ir.k1) * r2;
    const float u_raw =
        raw_ir.fx * (nx * kr + raw_ir.p2 * (r2 + 2.0f * nx * nx) + raw_ir.p1 * dxdy2) + raw_ir.cx;
    const float v_raw =
        raw_ir.fy * (ny * kr + raw_ir.p1 * (r2 + 2.0f * ny * ny) + raw_ir.p2 * dxdy2) + raw_ir.cy;
    if (!std::isfinite(u_raw) || !std::isfinite(v_raw)) {
        out_uv[0] = -1e6f;
        out_uv[1] = -1e6f;
        return;
    }

    rotate_uv_180(u_raw, v_raw, KV2_DEPTH_WIDTH, KV2_DEPTH_HEIGHT, rotate_180, out_uv);
}

/* Project a 3D CameraSpace point onto the 1920x1080 Color image using exact raw factory
 * cubic polynomial warp and IR-to-Color baseline parallax, then rotating UV by 180 deg if enabled. */
inline void project_camera_to_color(
    const Kv2IrIntrinsics& raw_ir,
    const ColorExtrinsicsParams& raw_color,
    bool rotate_180,
    bool mirror_horizontal,
    const float pos_xyz[3],
    float out_uv[2]
) {
    if (!pos_xyz || !out_uv) return;
    if (!std::isfinite(pos_xyz[0]) || !std::isfinite(pos_xyz[1]) ||
        !std::isfinite(pos_xyz[2]) || pos_xyz[2] <= 1e-4f ||
        !std::isfinite(raw_ir.fx) || !std::isfinite(raw_ir.fy) ||
        !std::isfinite(raw_color.fx) || std::fabs(raw_color.fx) <= 1e-6f ||
        !std::isfinite(raw_color.shift_d) || std::fabs(raw_color.shift_d) <= 1e-6f ||
        !std::isfinite(raw_color.shift_m) ||
        !std::isfinite(raw_color.cx) || !std::isfinite(raw_color.cy)) {
        out_uv[0] = -1e6f;
        out_uv[1] = -1e6f;
        return;
    }
    constexpr float depth_q = 0.01f;
    constexpr float color_q = 0.002199f;

    float raw_xyz[3];
    transform_camera_xyz(pos_xyz, rotate_180, mirror_horizontal, raw_xyz);

    const float nx = raw_xyz[0] / raw_xyz[2];
    const float ny = (-raw_xyz[1]) / raw_xyz[2];
    const float ux = nx * raw_ir.fx + raw_ir.cx;
    const float uy = ny * raw_ir.fy + raw_ir.cy;

    const float mx = (ux - raw_ir.cx) * depth_q;
    const float my = (uy - raw_ir.cy) * depth_q;

    const float wx =
        (mx * mx * mx * raw_color.mx_x3y0) + (my * my * my * raw_color.mx_x0y3) +
        (mx * mx * my * raw_color.mx_x2y1) + (my * my * mx * raw_color.mx_x1y2) +
        (mx * mx * raw_color.mx_x2y0) + (my * my * raw_color.mx_x0y2) + (mx * my * raw_color.mx_x1y1) +
        (mx * raw_color.mx_x1y0) + (my * raw_color.mx_x0y1) + raw_color.mx_x0y0;

    const float wy =
        (mx * mx * mx * raw_color.my_x3y0) + (my * my * my * raw_color.my_x0y3) +
        (mx * mx * my * raw_color.my_x2y1) + (my * my * mx * raw_color.my_x1y2) +
        (mx * mx * raw_color.my_x2y0) + (my * my * raw_color.my_x0y2) + (mx * my * raw_color.my_x1y1) +
        (mx * raw_color.my_x1y0) + (my * raw_color.my_x0y1) + raw_color.my_x0y0;

    const float dz_mm = raw_xyz[2] * 1000.0f;
    const float rx =
        (wx / (raw_color.fx * color_q)) - (raw_color.shift_m / raw_color.shift_d) + (raw_color.shift_m / dz_mm);
    const float u_raw = rx * raw_color.fx + raw_color.cx;
    const float v_raw = (wy / color_q) + raw_color.cy;
    if (!std::isfinite(u_raw) || !std::isfinite(v_raw)) {
        out_uv[0] = -1e6f;
        out_uv[1] = -1e6f;
        return;
    }

    rotate_uv_180(u_raw, v_raw, KV2_COLOR_WIDTH, KV2_COLOR_HEIGHT, rotate_180, out_uv);
}

/* Back-project a 512x424 output Depth pixel (dx, dy, depth_mm) into 3D CameraSpace meters. */
inline int deproject_depth_to_camera(
    const Kv2IrIntrinsics& raw_ir,
    bool rotate_180,
    bool mirror_horizontal,
    int dx,
    int dy,
    float depth_mm,
    float out_xyz[3]
) {
    if (!out_xyz || !std::isfinite(depth_mm) || depth_mm <= 1.0f ||
        !std::isfinite(raw_ir.fx) || std::fabs(raw_ir.fx) <= 1e-6f ||
        !std::isfinite(raw_ir.fy) || std::fabs(raw_ir.fy) <= 1e-6f ||
        !std::isfinite(raw_ir.cx) || !std::isfinite(raw_ir.cy)) {
        return -1;
    }

    int raw_dx = 0;
    int raw_dy = 0;
    map_output_depth_pixel_to_raw(
        dx, dy, KV2_DEPTH_WIDTH, KV2_DEPTH_HEIGHT, rotate_180, mirror_horizontal, raw_dx, raw_dy
    );

    const float xd = (static_cast<float>(raw_dx) - raw_ir.cx) / raw_ir.fx;
    const float yd = (static_cast<float>(raw_dy) - raw_ir.cy) / raw_ir.fy;
    float nx = xd;
    float ny = yd;
    for (int it = 0; it < 5; ++it) {
        const float r2 = nx * nx + ny * ny;
        const float dxdy2 = 2.0f * nx * ny;
        const float kr = 1.0f + ((raw_ir.k3 * r2 + raw_ir.k2) * r2 + raw_ir.k1) * r2;
        const float tx = raw_ir.p2 * (r2 + 2.0f * nx * nx) + raw_ir.p1 * dxdy2;
        const float ty = raw_ir.p1 * (r2 + 2.0f * ny * ny) + raw_ir.p2 * dxdy2;
        if (std::isfinite(kr) && std::fabs(kr) > 1e-6f) {
            nx = (xd - tx) / kr;
            ny = (yd - ty) / kr;
        }
    }
    if (!std::isfinite(nx) || !std::isfinite(ny)) {
        return -1;
    }
    const float z_m = depth_mm * 0.001f;
    const float raw_xyz[3] = {nx * z_m, -ny * z_m, z_m};
    transform_camera_xyz(raw_xyz, rotate_180, mirror_horizontal, out_xyz);
    return 0;
}

/* Map a 512x424 output Depth pixel (dx, dy, depth_mm) onto the 1920x1080 output Color pixel. */
inline int map_depth_to_color(
    const Kv2IrIntrinsics& raw_ir,
    const ColorExtrinsicsParams& raw_color,
    bool rotate_180,
    bool mirror_horizontal,
    int dx,
    int dy,
    float depth_mm,
    float out_color_uv[2]
) {
    if (!out_color_uv) return -1;
    if (!std::isfinite(raw_color.fx) || std::fabs(raw_color.fx) <= 1e-6f ||
        !std::isfinite(raw_color.shift_d) || std::fabs(raw_color.shift_d) <= 1e-6f ||
        !std::isfinite(raw_color.shift_m) ||
        !std::isfinite(raw_color.cx) || !std::isfinite(raw_color.cy)) {
        out_color_uv[0] = -1e6f;
        out_color_uv[1] = -1e6f;
        return -1;
    }
    float xyz[3];
    if (deproject_depth_to_camera(raw_ir, rotate_180, mirror_horizontal, dx, dy, depth_mm, xyz) != 0) {
        return -1;
    }
    project_camera_to_color(raw_ir, raw_color, rotate_180, mirror_horizontal, xyz, out_color_uv);
    if (!std::isfinite(out_color_uv[0]) || !std::isfinite(out_color_uv[1]) ||
        (out_color_uv[0] <= -9.9e5f && out_color_uv[1] <= -9.9e5f)) {
        return -1;
    }
    return 0;
}

} /* namespace orientation */
} /* namespace kv2 */

#endif /* KINECTV2_ORIENTATION_HPP_ */
