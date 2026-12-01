#pragma once

#include <eigen3/Eigen/Eigen>
#include <vector>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kEps = 1e-6f; // 覆盖判定
constexpr float kAreaEps = 1e-8f; // 退化三角形
constexpr float kInvWEps = 1e-8f; // 透视校正除零保护
constexpr float kNormEps = 1e-12f; // 法线零向量保护
}

namespace data {
using Vec2 = Eigen::Matrix<float, 2, 1>;
using Vec3 = Eigen::Matrix<float, 3, 1>;
using Vec4 = Eigen::Matrix<float, 4, 1>;
enum class PerspectiveType {
    Perspective,
    Orthographic,
};
struct Camera {
    Vec3 position;
    Vec3 forward;
    Vec3 up;
    float fov;
    float aspect; // 高/宽
    float near;
    float far;
    float ortho_size;
    PerspectiveType perspective_type;
};
struct Screen {
    float width, height;
};
struct Vertex {
    Vec4 position;
    Vec3 normal;
    Vec2 uv;
    Vec4 color;
};
struct Triangle {
    std::vector<Vertex> vertices { 3 };
};
enum class PlaneCode {
    LEFT = 0x01,
    RIGHT = 0x02,
    BOTTOM = 0x04,
    TOP = 0x08,
    NEAR = 0x10,
    FAR = 0x20,
};
}