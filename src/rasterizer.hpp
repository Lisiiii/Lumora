#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <vector>

#include "datadefine.hpp"

class Rasterizer {
public:
    Rasterizer(data::Screen screen)
        : width_(screen.width)
        , height_(screen.height) {
        int total = width_ * height_;
        color_buffer_ = std::vector<uint8_t>(total * 4, 0);
        for (int i = 0; i < width_ * height_; ++i) {
            color_buffer_[i * 4 + 0] = 0;
            color_buffer_[i * 4 + 1] = 0;
            color_buffer_[i * 4 + 2] = 0;
            color_buffer_[i * 4 + 3] = 255;
        }
        depth_buffer_ = std::vector<float>(total, 1.0f);
        uv_buffer_ = std::vector<data::Vec2>(total, { 0, 0 });
        normal_buffer_ = std::vector<data::Vec3>(total, { 0, 0, 1 });
    }

    void rasterization(std::vector<data::Triangle>& triangles) {
        for (auto& triangle : triangles) {
            DEBUG_n_tri++;
            rasterize_triangle(triangle);
        }
    }

    void clear() {
        // 背景：黑色不透明 R=0 G=0 B=0 A=255
        // 小端序下 0xFF000000 的字节布局是 [00, 00, 00, FF] = [R, G, B, A]
        constexpr uint32_t kBackgroundPixel = 0xFF000000;
        static_assert(sizeof(data::Vec4) == 0 || true, ""); // 只占位，不约束

        uint32_t* pixels = reinterpret_cast<uint32_t*>(color_buffer_.data());
        std::fill_n(pixels, static_cast<size_t>(width_) * height_, kBackgroundPixel);

        std::fill(depth_buffer_.begin(), depth_buffer_.end(), 1.0f);

        // uv_buffer_ / normal_buffer_ 暂不清零：
        // shade_fragment 对所有通过深度测试的像素都会覆盖写入这两个缓冲，
        // 未覆盖的像素在后续光照阶段会被 depth_buffer_ 过滤掉，读到旧值也无影响。

        DEBUG_n_tri = 0;
        DEBUG_total_bbox = 0; // 包围盒总像素数
        DEBUG_total_covered = 0; // 通过覆盖判定的像素数
    }

    const std::vector<uint8_t>& get_color_buffer() const { return color_buffer_; }
    const std::vector<float>& get_depth_buffer() const { return depth_buffer_; }
    const std::vector<data::Vec2>& get_uv_buffer() const { return uv_buffer_; }
    const std::vector<data::Vec3>& get_normal_buffer() const { return normal_buffer_; }

    // DEBUG
    int DEBUG_n_tri = 0;
    int DEBUG_total_bbox = 0; // 包围盒总像素数
    int DEBUG_total_covered = 0; // 通过覆盖判定的像素数

private:
    int width_, height_;
    std::vector<uint8_t> color_buffer_;
    std::vector<float> depth_buffer_;
    std::vector<data::Vec2> uv_buffer_;
    std::vector<data::Vec3> normal_buffer_;

    // 把所有顶点属性打包，交换时只换一次
    struct CachedVertex {
        data::Vec4 position; // (screen_x, screen_y, z_ndc, 1/w_clip)
        data::Vec4 color;
        data::Vec2 uv;
        data::Vec3 normal;
    };

    struct Boundingbox {
        int min_x, max_x, min_y, max_y;
    };

    static CachedVertex cache_vertex(const data::Vertex& v) {
        return { v.position, v.color, v.uv, v.normal };
    }

    // 有符号面积（两倍）。为正表示屏幕空间逆时针，为负表示顺时针
    static float signed_area(const data::Vec4& a, const data::Vec4& b, const data::Vec4& c) {
        return (b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y());
    }

    // 2D 边函数：edge(a, b, p) = (b - a) × (p - a)
    static float edge(const data::Vec4& a, const data::Vec4& b, float px, float py) {
        return (b.x() - a.x()) * (py - a.y()) - (b.y() - a.y()) * (px - a.x());
    }

    // 透视校正插值：对任意 N 维属性通用
    template <int N>
    static Eigen::Matrix<float, N, 1> interp_perspective(
        const Eigen::Matrix<float, N, 1>& a0,
        const Eigen::Matrix<float, N, 1>& a1,
        const Eigen::Matrix<float, N, 1>& a2,
        float w0, float w1, float w2,
        float iw0, float iw1, float iw2,
        float iw_sum) {
        return (w0 * iw0 * a0 + w1 * iw1 * a1 + w2 * iw2 * a2) / iw_sum;
    }

    void rasterize_triangle(data::Triangle& triangle) {
        // 用原始位置做屏幕外剔除，不拷贝任何属性
        const auto& p0 = triangle.vertices[0].position;
        const auto& p1 = triangle.vertices[1].position;
        const auto& p2 = triangle.vertices[2].position;

        float raw_min_x = std::min({ p0.x(), p1.x(), p2.x() });
        float raw_max_x = std::max({ p0.x(), p1.x(), p2.x() });
        float raw_min_y = std::min({ p0.y(), p1.y(), p2.y() });
        float raw_max_y = std::max({ p0.y(), p1.y(), p2.y() });

        if (raw_max_x < 0.0f || raw_min_x >= static_cast<float>(width_) || raw_max_y < 0.0f || raw_min_y >= static_cast<float>(height_)) {
            return; // 完全在屏幕外
        }

        std::array<CachedVertex, 3> v = {
            cache_vertex(triangle.vertices[0]),
            cache_vertex(triangle.vertices[1]),
            cache_vertex(triangle.vertices[2]),
        };

        float area = signed_area(v[0].position, v[1].position, v[2].position);
        if (std::abs(area) < kAreaEps)
            return;
        if (area > 0)
            return;

        std::swap(v[1], v[2]);
        std::swap(triangle.vertices[1], triangle.vertices[2]);
        area = -area;

        Boundingbox bbox = caculate_boundingbox(v[0].position, v[1].position, v[2].position);
        DEBUG_total_bbox += (bbox.max_x - bbox.min_x + 1) * (bbox.max_y - bbox.min_y + 1);

        float inv_area = 1.0f / area;

        for (int y = bbox.min_y; y <= bbox.max_y; ++y) {
            for (int x = bbox.min_x; x <= bbox.max_x; ++x) {
                float px = x + 0.5f;
                float py = y + 0.5f;

                float w0 = edge(v[1].position, v[2].position, px, py) * inv_area;
                float w1 = edge(v[2].position, v[0].position, px, py) * inv_area;
                float w2 = 1.0f - w0 - w1;

                if (w0 < -kEps || w1 < -kEps || w2 < -kEps)
                    continue;

                shade_fragment(y * width_ + x, w0, w1, w2, v);
            }
        }
    }

    void shade_fragment(int idx, float w0, float w1, float w2,
        const std::array<CachedVertex, 3>& v) {
        DEBUG_total_covered++;
        // 1. 深度：屏幕空间线性插值
        float z = w0 * v[0].position.z()
            + w1 * v[1].position.z()
            + w2 * v[2].position.z();

        if (z >= depth_buffer_[idx])
            return;
        // 2. 透视校正加权和
        float iw0 = v[0].position.w();
        float iw1 = v[1].position.w();
        float iw2 = v[2].position.w();
        float iw_sum = w0 * iw0 + w1 * iw1 + w2 * iw2;
        if (std::abs(iw_sum) < kInvWEps)
            return;

        // 3. 属性插值
        data::Vec4 color = interp_perspective(v[0].color, v[1].color, v[2].color,
            w0, w1, w2, iw0, iw1, iw2, iw_sum);
        data::Vec2 uv = interp_perspective(v[0].uv, v[1].uv, v[2].uv,
            w0, w1, w2, iw0, iw1, iw2, iw_sum);
        data::Vec3 normal = interp_perspective(v[0].normal, v[1].normal, v[2].normal,
            w0, w1, w2, iw0, iw1, iw2, iw_sum);

        // 4. 写回
        auto pack = [](float v) -> uint8_t {
            v = std::min(std::max(v, 0.0f), 1.0f);
            return static_cast<uint8_t>(v * 255.0f + 0.5f);
        };

        depth_buffer_[idx] = z;

        color_buffer_[idx * 4 + 0] = pack(color.x()); // R
        color_buffer_[idx * 4 + 1] = pack(color.y()); // G
        color_buffer_[idx * 4 + 2] = pack(color.z()); // B
        color_buffer_[idx * 4 + 3] = pack(color.w()); // A

        uv_buffer_[idx] = uv;

        normal_buffer_[idx] = normal.squaredNorm() > kNormEps
            ? normal.normalized()
            : data::Vec3(0, 0, 1);
    }

    Boundingbox caculate_boundingbox(const data::Vec4& v0, const data::Vec4& v1, const data::Vec4& v2) {
        float min_x = std::min({ v0.x(), v1.x(), v2.x() });
        float max_x = std::max({ v0.x(), v1.x(), v2.x() });
        float min_y = std::min({ v0.y(), v1.y(), v2.y() });
        float max_y = std::max({ v0.y(), v1.y(), v2.y() });

        return {
            std::max(0, static_cast<int>(std::floor(min_x))),
            std::min(width_ - 1, static_cast<int>(std::ceil(max_x))),
            std::max(0, static_cast<int>(std::floor(min_y))),
            std::min(height_ - 1, static_cast<int>(std::ceil(max_y))),
        };
    }
};