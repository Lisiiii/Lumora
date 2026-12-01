#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <eigen3/Eigen/Eigen>
#include <vector>

#include "datadefine.hpp"

class MVPTransformer {
public:
    MVPTransformer() { }

    // model → clip (未做裁剪剔除和透视除法)
    std::vector<data::Triangle> transform(std::vector<data::Vertex> vertex_positions,
        std::vector<std::array<int, 3>> indices,
        const data::Camera& camera) {

        Eigen::Matrix4f M = model_transform_matrix();
        Eigen::Matrix4f V = view_transform_matrix(camera.position, camera.up, camera.forward);
        Eigen::Matrix4f Pm = projection_transform_matrix(camera.perspective_type,
            camera.fov,
            camera.aspect,
            camera.near,
            camera.far,
            camera.ortho_size);

        // 列向量约定：p_clip = P * V * M * p
        Eigen::Matrix4f MVP = Pm * V * M;

        // 先用原始位置做背面剔除，筛出正面三角形的索引
        std::vector<std::array<int, 3>> front_indices;
        front_indices.reserve(indices.size());
        for (const auto& idx : indices) {
            const auto& p0 = vertex_positions[idx[0]].position;
            const auto& p1 = vertex_positions[idx[1]].position;
            const auto& p2 = vertex_positions[idx[2]].position;
            data::Vec3 a { p0.x(), p0.y(), p0.z() };
            data::Vec3 b { p1.x(), p1.y(), p1.z() };
            data::Vec3 c { p2.x(), p2.y(), p2.z() };
            data::Vec3 n = (b - a).cross(c - a);
            data::Vec3 view = camera.position - a;
            if (n.dot(view) < 0.0f)
                continue; // 背面
            front_indices.push_back(idx);
        }

        for (auto& vertex : vertex_positions) {
            vertex.position = MVP * vertex.position;
        }

        return indices2triangle(vertex_positions, front_indices);
    };

    // 统一的相机参数校验, True为通过
    static bool validate_camera(const data::Camera& camera) {
        // forward 必须是非零向量，否则归一化会出 NaN
        if (camera.forward.squaredNorm() < 1e-12f)
            return false;

        // aspect 必须为正，否则 r - l = 0
        if (!(camera.aspect > 0.0f))
            return false;

        // far 必须 > near，否则 f - n = 0
        if (!(camera.far > camera.near))
            return false;

        if (camera.perspective_type == data::PerspectiveType::Perspective) {
            // 透视：near 必须 > 0；fov 必须在 (0, 180) 度
            if (!(camera.near > 0.0f))
                return false;
            if (!(camera.fov > 0.0f && camera.fov < 180.0f))
                return false;
        } else {
            // 正交：near 允许为 0，但 ortho_size 必须 > 0
            if (!(camera.near >= 0.0f))
                return false;
            if (!(camera.ortho_size > 0.0f))
                return false;
        }
        return true;
    }

private:
    // TODO: 模型变换矩阵
    Eigen::Matrix<float, 4, 4> model_transform_matrix() {
        return Eigen::Matrix<float, 4, 4>::Identity();
    }

    // 约定：相机看向 -Z（OpenGL 风格）
    Eigen::Matrix<float, 4, 4> view_transform_matrix(data::Vec3 camera_pos,
        data::Vec3 camera_up,
        data::Vec3 camera_front) {
        camera_front = camera_front.normalized();

        data::Vec3 r = camera_front.cross(camera_up);
        if (r.squaredNorm() < 1e-12f) {
            // up 与 front 平行，换一个参考轴
            data::Vec3 fallback = std::abs(camera_front.y()) < 0.99f
                ? data::Vec3(0, 1, 0)
                : data::Vec3(1, 0, 0);
            r = camera_front.cross(fallback);
        }
        data::Vec3 camera_right = r.normalized();
        camera_up = camera_right.cross(camera_front).normalized();

        Eigen::Matrix<float, 4, 4> view_matrix = Eigen::Matrix<float, 4, 4> {
            { camera_right.x(), camera_right.y(), camera_right.z(), -camera_right.dot(camera_pos) },
            { camera_up.x(), camera_up.y(), camera_up.z(), -camera_up.dot(camera_pos) },
            { -camera_front.x(), -camera_front.y(), -camera_front.z(), camera_front.dot(camera_pos) },
            { 0, 0, 0, 1 }
        };
        return view_matrix;
    }

    // 约定：view 空间相机前方 z_cam < 0，透视 w_clip = -z_cam > 0，NDC z ∈ [-1, 1]
    Eigen::Matrix<float, 4, 4> projection_transform_matrix(data::PerspectiveType perspective_type,
        float fov_D,
        float aspect,
        float near,
        float far,
        float ortho_size) {
        float n = near;
        float f = far;
        float t, b, r, l;

        if (perspective_type == data::PerspectiveType::Perspective) {
            t = n * std::tan((fov_D * kPi / 180.0f) * 0.5f);
            b = -t;
            r = t * aspect;
            l = -r;

            Eigen::Matrix4f P = Eigen::Matrix4f::Zero();
            P(0, 0) = 2.0f * n / (r - l);
            P(1, 1) = 2.0f * n / (t - b);
            P(0, 2) = (r + l) / (r - l);
            P(1, 2) = (t + b) / (t - b);
            P(2, 2) = -(f + n) / (f - n);
            P(2, 3) = -2.0f * f * n / (f - n);
            P(3, 2) = -1.0f;
            return P;
        } else {
            t = ortho_size;
            b = -t;
            r = t * aspect;
            l = -r;

            Eigen::Matrix4f P = Eigen::Matrix4f::Identity();
            P(0, 0) = 2.0f / (r - l);
            P(1, 1) = 2.0f / (t - b);
            P(2, 2) = -2.0f / (f - n);
            P(0, 3) = -(r + l) / (r - l);
            P(1, 3) = -(t + b) / (t - b);
            P(2, 3) = -(f + n) / (f - n);
            return P;
        }
    }
    std::vector<data::Triangle> indices2triangle(const std::vector<data::Vertex>& vertices, const std::vector<std::array<int, 3>>& indices) {
        std::vector<data::Triangle> triangles {};
        triangles.reserve(indices.size());
        for (auto& indice : indices) {
            triangles.push_back({ { vertices[indice[0]], vertices[indice[1]], vertices[indice[2]] } });
        }
        return triangles;
    };
};

class Clipper {
public:
    Clipper() { };

    std::vector<data::Triangle> clip(const std::vector<data::Triangle>& triangles, float screen_width, float screen_height) {
        std::vector<data::Triangle> results;
        for (auto& triangle : triangles) {
            auto clipped_triangles = clip_triangle(triangle);

            for (auto& clipped_triangle : clipped_triangles) {
                results.push_back(clipped_triangle);
            }
        }

        for (auto& triangle : results) {
            perspective_divide(triangle, screen_width, screen_height);
        }
        return results;
    }

private:
    void perspective_divide(data::Triangle& triangle, float screen_width, float screen_height) {
        for (auto& vertex : triangle.vertices) {
            data::Vec4 ndc = vertex.position;
            data::Vec4 screen;
            float w = ndc.w();
            // 保留原始 w，光栅化插值时做透视校正
            ndc = {
                ndc.x() / w,
                ndc.y() / w,
                ndc.z() / w,
                1.0f,
            };
            // 屏幕 y 轴向下
            screen = {
                (ndc.x() * 0.5f + 0.5f) * screen_width,
                (1.0f - (ndc.y() * 0.5f + 0.5f)) * screen_height,
                ndc.z(),
                1.0f / w
            };
            vertex.position = screen;
        }
    }
    // 三角形级快速判定:
    // 1. 三角形完全在视锥体内，返回 1
    // 2. 三角形完全在视锥体外，返回 -1
    // 3. 三角形部分在视锥体内，返回 0
    std::vector<data::Triangle> clip_triangle(const data::Triangle& triangle) {
        uint8_t outcode0 = outcode(triangle.vertices[0]);
        uint8_t outcode1 = outcode(triangle.vertices[1]);
        uint8_t outcode2 = outcode(triangle.vertices[2]);

        std::vector<data::Triangle> results;

        if ((outcode0 | outcode1 | outcode2) == 0) {
            results.push_back(triangle);
            return results;
        } else if ((outcode0 & outcode1 & outcode2) != 0) {
            return results;
        } else {
            return sutherland_hodgman_clip(triangle);
        }
    }

    uint8_t outcode(const data::Vertex& vertex) {
        using namespace data;
        float x = vertex.position.x(), y = vertex.position.y(), z = vertex.position.z(), w = vertex.position.w();
        if (w <= 0.0f) {
            return static_cast<uint8_t>(PlaneCode::NEAR);
        }
        uint8_t out = 0;

        if (x + w < 0)
            out |= static_cast<uint8_t>(PlaneCode::LEFT);
        if (w - x < 0)
            out |= static_cast<uint8_t>(PlaneCode::RIGHT);
        if (y + w < 0)
            out |= static_cast<uint8_t>(PlaneCode::BOTTOM);
        if (w - y < 0)
            out |= static_cast<uint8_t>(PlaneCode::TOP);
        if (z + w < 0)
            out |= static_cast<uint8_t>(PlaneCode::NEAR);
        if (w - z < 0)
            out |= static_cast<uint8_t>(PlaneCode::FAR);
        return out;
    }

    std::vector<data::Triangle> sutherland_hodgman_clip(const data::Triangle& triangle) {
        std::vector<data::Vertex> input_list = triangle.vertices;
        std::vector<data::Vertex> output_list {};
        std::vector<data::PlaneCode> plane_codes {
            data::PlaneCode::NEAR, // 必须第一个
            data::PlaneCode::LEFT,
            data::PlaneCode::RIGHT,
            data::PlaneCode::BOTTOM,
            data::PlaneCode::TOP,
            data::PlaneCode::FAR
        };

        for (auto plane_code : plane_codes) {
            output_list.clear();
            for (size_t i = 0; i < input_list.size(); i++) {
                const auto& S = input_list[i];
                const auto& E = input_list[(i + 1) % input_list.size()];
                float fS = f_function(S, plane_code);
                float fE = f_function(E, plane_code);
                bool S_in = (fS >= 0);
                bool E_in = (fE >= 0);

                if (S_in && E_in) {
                    output_list.push_back(E);
                } else if (!S_in && E_in) {
                    auto P = caculate_P(fS, fE, S, E);
                    output_list.push_back(P);
                    output_list.push_back(E);
                } else if (S_in && !E_in) {
                    auto P = caculate_P(fS, fE, S, E);
                    output_list.push_back(P);
                } else if (!S_in && !E_in) {
                    // do nothing
                }
            }

            if (output_list.empty()) {
                return std::vector<data::Triangle> {};
            } else {
                input_list = output_list;
            }
        }
        std::vector<data::Triangle> output_triangles = re_triangle(input_list);
        return output_triangles;
    }

    float f_function(const data::Vertex& v, data::PlaneCode plane_code) {
        if (plane_code == data::PlaneCode::LEFT) {
            return v.position.x() + v.position.w();
        } else if (plane_code == data::PlaneCode::RIGHT) {
            return v.position.w() - v.position.x();
        } else if (plane_code == data::PlaneCode::BOTTOM) {
            return v.position.y() + v.position.w();
        } else if (plane_code == data::PlaneCode::TOP) {
            return v.position.w() - v.position.y();
        } else if (plane_code == data::PlaneCode::NEAR) {
            return v.position.z() + v.position.w();
        } else if (plane_code == data::PlaneCode::FAR) {
            return v.position.w() - v.position.z();
        } else {
            return 0;
        }
    }

    data::Vertex caculate_P(float fS, float fE, const data::Vertex& S, const data::Vertex& E) {
        float denom = fS - fE;
        float t = fS / denom;
        data::Vertex P;
        // 对P的每一个属性都进行插值
        P.position.x() = S.position.x() + t * (E.position.x() - S.position.x());
        P.position.y() = S.position.y() + t * (E.position.y() - S.position.y());
        P.position.z() = S.position.z() + t * (E.position.z() - S.position.z());
        P.position.w() = S.position.w() + t * (E.position.w() - S.position.w());

        P.normal.x() = S.normal.x() + t * (E.normal.x() - S.normal.x());
        P.normal.y() = S.normal.y() + t * (E.normal.y() - S.normal.y());
        P.normal.z() = S.normal.z() + t * (E.normal.z() - S.normal.z());

        P.color.x() = S.color.x() + t * (E.color.x() - S.color.x());
        P.color.y() = S.color.y() + t * (E.color.y() - S.color.y());
        P.color.z() = S.color.z() + t * (E.color.z() - S.color.z());
        P.color.w() = S.color.w() + t * (E.color.w() - S.color.w());

        P.uv.x() = S.uv.x() + t * (E.uv.x() - S.uv.x());
        P.uv.y() = S.uv.y() + t * (E.uv.y() - S.uv.y());
        return P;
    }

    std::vector<data::Triangle> re_triangle(const std::vector<data::Vertex>& vertices) {
        std::vector<data::Triangle> triangles;
        if (vertices.size() < 3) {
            return triangles;
        }
        for (size_t i = 0; i + 2 < vertices.size(); i++) {
            triangles.push_back(
                data::Triangle(std::vector<data::Vertex> { vertices[0], vertices[i + 1], vertices[i + 2] }));
        }
        return triangles;
    }
};
