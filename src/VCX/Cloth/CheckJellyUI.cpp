#include "Cloth/App.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <algorithm>
#include <iostream>

namespace VCX::Cloth {
    namespace {
        // Recover both top-face outlines in actual window coordinates, after the UI layout.
        std::vector<glm::vec2> PlateCenters() {
            const auto &           data = *ImGui::GetDrawData();
            std::vector<glm::vec2> points;
            for (int i = 0; i < data.CmdListsCount; ++i)
                for (const auto & v : data.CmdLists[i]->VtxBuffer)
                    if (v.col == IM_COL32(245, 235, 188, 210)) points.emplace_back(v.pos.x, v.pos.y);
            if (points.empty()) return {};
            std::sort(points.begin(), points.end(), [](auto a, auto b) { return a.x < b.x; });
            // Both quadrilaterals have the same draw-list topology.
            const auto             split = points.size() / 2;
            std::vector<glm::vec2> centers;
            for (auto first : { std::size_t(0), split }) {
                const auto last = first ? points.size() : split;
                glm::vec2  sum(0);
                for (auto i = first; i < last; ++i) sum += points[i];
                centers.push_back(sum / float(last - first));
            }
            return centers;
        }

        bool Activate(const char * child, const char * label) {
            for (auto * window : ImGui::GetCurrentContext()->Windows)
                if (std::string_view(window->Name).find(child) != std::string_view::npos) {
                    ImGui::ActivateItemByID(window->GetID(label));
                    return true;
                }
            return false;
        }

        bool BothBlocksRendered() {
            const auto & data = *ImGui::GetDrawData();
            for (int i = 0; i < data.CmdListsCount; ++i)
                for (const auto & cmd : data.CmdLists[i]->CmdBuffer) {
                    if (! cmd.TextureId || cmd.TextureId == ImGui::GetIO().Fonts->TexID) continue;
                    GLint previous, width, height;
                    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous);
                    glBindTexture(GL_TEXTURE_2D, GLuint(reinterpret_cast<std::uintptr_t>(cmd.TextureId)));
                    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &width);
                    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &height);
                    std::vector<unsigned char> pixels(std::size_t(width) * height * 4);
                    glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
                    glBindTexture(GL_TEXTURE_2D, previous);
                    int blue = 0, orange = 0;
                    for (std::size_t k = 0; k < pixels.size(); k += 4) {
                        blue += pixels[k + 2] > 2 * pixels[k] && pixels[k + 2] > 30;
                        orange += pixels[k] > 2 * pixels[k + 2] && pixels[k] > 30;
                    }
                    return blue > 100 && orange > 100;
                }
            return false;
        }
    } // namespace

    bool CheckJellyUI() {
        App app;
        ImGui_ImplGlfw_NewFrame();
        auto & io    = ImGui::GetIO();
        io.DeltaTime = TimeStep;
        auto frame   = [&]() {
            ImGui_ImplOpenGL3_NewFrame();
            ImGui::NewFrame();
            app.OnFrame();
            ImGui::Render();
        };
        frame();
        frame();
        if (! Activate("/Case Child", "     Case 2: Jelly compression")) return false;
        frame();
        frame();
        const auto rest = PlateCenters();
        if (rest.size() != 2 || ! BothBlocksRendered()) return false;
        for (int block : { 0, 1 }) {
            io.AddMousePosEvent(rest[block].x, rest[block].y);
            frame();
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
            frame();
            io.AddMousePosEvent(rest[block].x, rest[block].y + 28);
            frame();
            for (int i = 0; i < 24; ++i) frame();
            io.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
            frame();
            io.AddMousePosEvent(10, 10);
            frame();
            const auto pressed = PlateCenters();
            if (pressed.size() != 2 || ! BothBlocksRendered()) return false;
            std::cout << "Drag top " << block + 1 << ": screen displacement "
                      << pressed[0].y - rest[0].y << ", " << pressed[1].y - rest[1].y << " px\n";
            for (int i : { 0, 1 })
                if (pressed[i].y - rest[i].y < 12) return false;
            if (! Activate("/User Child", "Reset press")) return false;
            frame();
            frame();
            const auto reset = PlateCenters();
            if (reset.size() != 2 || glm::distance(reset[0], rest[0]) > 1 || glm::distance(reset[1], rest[1]) > 1)
                return false;
        }
        return true;
    }
} // namespace VCX::Cloth
