#include <algorithm>
#include <iostream>
#include <imgui_internal.h>
#include "Cloth/App.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

namespace VCX::Cloth {
    namespace {
        // Inspect the actual viewer draw list, including the sidebar and image offsets.
        // Only interior vertices have the full fill color on antialiased circles.
        std::vector<glm::vec2> MarkerCenters(ImU32 color) {
            struct Bounds { glm::vec2 lo, hi; };
            std::vector<Bounds> groups;
            const auto &data = *ImGui::GetDrawData();
            for (int i = 0; i < data.CmdListsCount; ++i) {
                for (const auto &v : data.CmdLists[i]->VtxBuffer) {
                    if (v.col != color) continue;
                    const glm::vec2 p{v.pos.x, v.pos.y};
                    auto group = std::find_if(groups.begin(), groups.end(), [&](const Bounds &b) {
                        return glm::distance(p, (b.lo + b.hi) * 0.5f) < 24.f;
                    });
                    if (group == groups.end()) groups.push_back({p, p});
                    else { group->lo = glm::min(group->lo, p); group->hi = glm::max(group->hi, p); }
                }
            }
            std::vector<glm::vec2> centers;
            for (const auto &b : groups) centers.push_back((b.lo + b.hi) * 0.5f);
            return centers;
        }
        // Read the scene texture used by ImGui::Image, before overlays or text.
        struct MapPixels { int cold = 0, hot = 0; };
        MapPixels ReadMapPixels() {
            const auto &data = *ImGui::GetDrawData();
            MapPixels result;
            for (int i = 0; i < data.CmdListsCount; ++i) {
                for (const auto &cmd : data.CmdLists[i]->CmdBuffer) {
                    if (!cmd.TextureId || cmd.TextureId == ImGui::GetIO().Fonts->TexID) continue;
                    GLint previous, width, height;
                    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous);
                    glBindTexture(GL_TEXTURE_2D, GLuint(reinterpret_cast<std::uintptr_t>(cmd.TextureId)));
                    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &width);
                    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &height);
                    std::vector<unsigned char> rgba(std::size_t(width) * height * 4);
                    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
                    glBindTexture(GL_TEXTURE_2D, previous);
                    for (std::size_t j = 0; j < rgba.size(); j += 4) {
                        const auto r = rgba[j], g = rgba[j+1], b = rgba[j+2];
                        if (std::abs(r-31) <= 1 && std::abs(g-82) <= 1 && std::abs(b-184) <= 1)
                            ++result.cold;
                        if (std::abs(r-230) <= 1 && std::abs(g-31) <= 1 && std::abs(b-51) <= 1)
                            ++result.hot;
                    }
                    return result;
                }
            }
            return result;
        }
    }

    bool CheckDragUI(bool checkMap) {
        App app;
        auto &io = ImGui::GetIO();
        ImGui_ImplGlfw_NewFrame();
        auto frame = [&]() {
            ImGui_ImplOpenGL3_NewFrame();
            ImGui::NewFrame();
            app.OnFrame();
            ImGui::Render();
        };
        constexpr auto yellow = IM_COL32(255, 218, 77, 255);
        constexpr auto green = IM_COL32(100, 255, 165, 255);
        frame();
        frame();
        ImGuiID toggle = 0;
        if (checkMap) {
            for (auto *window : ImGui::GetCurrentContext()->Windows)
                if (std::string_view(window->Name).find("/User Child") != std::string_view::npos)
                    toggle = window->GetID("Triangle stretch");
            if (!toggle) return false;
            ImGui::ActivateItemByID(toggle);
            frame();
            const auto flat = ReadMapPixels();
            std::cout << "Rest image: blue=" << flat.cold << " red=" << flat.hot << '\n';
            if (flat.cold < 100 || flat.hot != 0) return false;
        }
        auto pins = MarkerCenters(yellow);
        if (pins.size() != 2) return false;
        for (int i : {0, 1}) {
            const auto mouse = glm::round(pins[i]) + glm::vec2(3, 2);
            io.AddMousePosEvent(mouse.x, mouse.y);
            frame();
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
            frame();
            const glm::vec2 pull(i == 0 ? 40.f : -40.f, -30.f);
            io.AddMousePosEvent(mouse.x + pull.x, mouse.y + pull.y);
            frame();
            frame();
            const auto active = MarkerCenters(green), idle = MarkerCenters(yellow);
            if (active.size() != 1 || idle.size() != 1 ||
                glm::distance(active[0], pins[i] + pull) > 1.f ||
                glm::distance(idle[0], pins[1-i]) > 1.f) return false;
            if (checkMap) {
                const auto pulled = ReadMapPixels();
                std::cout << "Drag " << i + 1 << ": blue=" << pulled.cold << " red=" << pulled.hot << '\n';
                if (pulled.cold < 100 || pulled.hot == 0) return false;
            }
            pins[i] += pull;
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
            frame();
            io.AddMousePosEvent(20, 20);
            frame();
            const auto released = MarkerCenters(yellow);
            if (released.size() != 2 || !MarkerCenters(green).empty()) return false;
            for (int j : {0, 1})
                if (glm::distance(released[j], pins[j]) > 1.f) return false;
        }
        if (checkMap) {
            ImGui::ActivateItemByID(toggle);
            frame();
            const auto plain = ReadMapPixels();
            if (plain.cold || plain.hot) return false;
        }
        return true;
    }
}
