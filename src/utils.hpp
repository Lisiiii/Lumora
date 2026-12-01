#include "datadefine.hpp"
#include "imgui.h"
#include <SDL2/SDL.h>

class FpsCounter {
public:
    FpsCounter() { reset(); }

    // 每帧调用一次
    void tick() {
        ++frame_count_;
        Uint64 now = SDL_GetPerformanceCounter();
        // 每帧：
        float frame_time_ms = static_cast<float>(now - prev_counter_) / SDL_GetPerformanceFrequency() * 1000.0f;
        fps_ = 1000.0f / frame_time_ms;
        prev_counter_ = now;
    }

    float get_fps() const { return fps_; }

private:
    void reset() {
        window_start_ = SDL_GetPerformanceCounter();
        prev_counter_ = SDL_GetPerformanceCounter();
        frame_count_ = 0;
        fps_ = 0.0f;
    }

    Uint64 window_start_;
    int frame_count_;
    float fps_;
    Uint64 prev_counter_;
};

void draw_camera_ui(data::Camera& camera) {
    ImGui::Begin("Camera");

    // 位置
    ImGui::Text("Position");
    ImGui::DragFloat3("##pos", camera.position.data(), 0.05f, -100.0f, 100.0f);

    // 朝向：直接调 forward 也可以，但归一化必须做
    ImGui::Text("Forward");
    ImGui::DragFloat3("##forward", camera.forward.data(), 0.01f, -1.0f, 1.0f);

    ImGui::Text("Up");
    ImGui::DragFloat3("##up", camera.up.data(), 0.01f, -1.0f, 1.0f);

    ImGui::Separator();

    // 透视 / 正交切换
    int type = (camera.perspective_type == data::PerspectiveType::Perspective) ? 0 : 1;
    ImGui::RadioButton("Perspective", &type, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Orthographic", &type, 1);
    camera.perspective_type = (type == 0)
        ? data::PerspectiveType::Perspective
        : data::PerspectiveType::Orthographic;

    if (camera.perspective_type == data::PerspectiveType::Perspective) {
        ImGui::SliderFloat("FOV", &camera.fov, 10.0f, 150.0f, "%.1f deg");
    } else {
        ImGui::DragFloat("Ortho Size", &camera.ortho_size, 0.05f, 0.1f, 50.0f);
    }

    ImGui::DragFloat("Near", &camera.near, 0.005f, 0.001f, camera.far - 0.001f);
    ImGui::DragFloat("Far", &camera.far, 0.1f, camera.near + 0.001f, 1000.0f);

    ImGui::Separator();
    ImGui::Text("Aspect: %.3f (auto)", camera.aspect);

    ImGui::End();

    // 归一化放 UI 外面也行，但在这里统一处理更集中
    if (camera.forward.squaredNorm() > 1e-12f) {
        camera.forward.normalize();
    }
    if (camera.up.squaredNorm() > 1e-12f) {
        camera.up.normalize();
    }
}