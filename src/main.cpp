#include "datadefine.hpp"
#include "modelloader.hpp"
#include "rasterizer.hpp"
#include "transformation.hpp"
#include "utils.hpp"

#include <iostream>
#include <vector>

#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"
#include <SDL2/SDL.h>

int main() {
    // --- 配置 ---
    data::Camera camera {
        { 0, 0, 5 },
        { 0, 0, -1 },
        { 0, 1, 0 },
        90.0f,
        1.0f,
        0.1f,
        100.0f,
        1.0f,
        data::PerspectiveType::Perspective
    };
    data::Screen screen { 1920, 1080 };
    camera.aspect = static_cast<float>(screen.height) / static_cast<float>(screen.width);

    MVPTransformer mvptransformer;
    Clipper clipper;
    Rasterizer rasterizer(screen);
    FpsCounter fpscounter;

    auto meshes = OBJLoader::load("/workspaces/software_render/resources/yangmi.obj");

    // --- 测试数据 ---
    // std::vector<data::Vertex> original_vertices = {
    //     { { 1, 0, -3, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 0, 1, 1 } },
    //     { { 0, 2, -1, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 0, 1 } },
    //     { { -3, -1, 0, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 0, 0, 1 } },
    //     { { 1, -5, -15, 1 }, { 0, 0, 0 }, { 0, 0 }, { 0, 0, 1, 1 } },
    //     { { 0, 2, 1, 1 }, { 0, 0, 0 }, { 0, 0 }, { 0, 1, 1, 1 } },
    //     { { -1, 1, 0, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 0, 1, 1 } },

    //     { { 0.01f, 0, 1000, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 1, 1 } },
    //     { { -0.01f, 0, 1000, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 1, 1 } },
    //     { { -0.01f, 0, 0, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 1, 1 } },

    //     { { 0.01f, 0, 1000, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 1, 1 } },
    //     { { -0.01f, 0, 0, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 1, 1 } },
    //     { { 0.01f, 0, 0, 1 }, { 0, 0, 0 }, { 0, 0 }, { 1, 1, 1, 1 } },
    // };
    // std::vector<std::array<int, 3>> original_indices = {
    //     { 0, 1, 2 },
    //     { 3, 4, 5 },
    //     { 6, 7, 8 },
    //     { 9, 10, 11 }
    // };

    // --- 初始化 SDL2 ---
    SDL_Init(SDL_INIT_VIDEO);
    SDL_Window* window = SDL_CreateWindow("Soft Rasterizer", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, screen.width, screen.height, 0);
    SDL_Renderer* renderer = SDL_CreateRenderer(window, -1,
        SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    // SDL_Renderer* renderer = SDL_CreateRenderer(window, -1,
    //     SDL_RENDERER_ACCELERATED);
    // 创建流式纹理
    SDL_Texture* texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, screen.width, screen.height);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark(); // 或 StyleColorsLight()

    ImGui_ImplSDL2_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer2_Init(renderer);

    // --- 主循环 ---
    bool running = true;
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            ImGui_ImplSDL2_ProcessEvent(&event);
            if (event.type == SDL_QUIT)
                running = false;
        }

        Uint64 t0 = SDL_GetPerformanceCounter();

        ImGui_ImplSDL2_NewFrame();
        ImGui_ImplSDLRenderer2_NewFrame();
        ImGui::NewFrame();

        ImGui::Begin("debug");
        ImGui::Text("FPS: %.1f", fpscounter.get_fps());
        draw_camera_ui(camera);
        camera.aspect = static_cast<float>(screen.width) / static_cast<float>(screen.height);
        ImGui::End();

        Uint64 t1 = SDL_GetPerformanceCounter();

        // --- 坐标变换 ---
        if (!mvptransformer.validate_camera(camera)) {
            std::cout << "Failed" << std::endl;
            continue;
        }
        auto verts = meshes.vertices;
        auto idx = meshes.indices;
        Uint64 t2 = SDL_GetPerformanceCounter();
        std::vector<data::Triangle> clip_triangles = mvptransformer.transform(std::move(verts), std::move(idx), camera);
        std::vector<data::Triangle> screen_triangles = clipper.clip(clip_triangles, screen.width, screen.height);

        // --- 光栅化 ---
        rasterizer.clear();

        Uint64 t3 = SDL_GetPerformanceCounter();

        rasterizer.rasterization(screen_triangles);

        Uint64 t4 = SDL_GetPerformanceCounter();

        // 更新纹理并显示
        SDL_UpdateTexture(texture, nullptr, rasterizer.get_color_buffer().data(), screen.width * 4);

        ImGui::Render();
        SDL_RenderClear(renderer);
        SDL_RenderCopy(renderer, texture, nullptr, nullptr); // 你的光栅化结果
        ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer);

        SDL_RenderPresent(renderer);

        Uint64 t5 = SDL_GetPerformanceCounter();

        fpscounter.tick();
        std::cout << "FPS: " << fpscounter.get_fps() << "\n";

        double freq = SDL_GetPerformanceFrequency();

        printf("tris=%d  avg_bbox=%.1f  cover_ratio=%.2f%%\n",
            rasterizer.DEBUG_n_tri,
            rasterizer.DEBUG_total_bbox / (float)rasterizer.DEBUG_n_tri,
            rasterizer.DEBUG_total_covered * 100.0f / rasterizer.DEBUG_total_bbox);
        printf("Ini: %.3fms  MVP: %.3fms  Clear: %.3fms  Raster: %.3fms  Upload: %.3fms\n",
            (t1 - t0) * 1000.0 / freq, (t2 - t1) * 1000.0 / freq, (t3 - t2) * 1000.0 / freq,
            (t4 - t3) * 1000.0 / freq, (t5 - t4) * 1000.0 / freq);
    }

    // 清理
    ImGui_ImplSDLRenderer2_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImGui::DestroyContext();

    SDL_DestroyTexture(texture);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
