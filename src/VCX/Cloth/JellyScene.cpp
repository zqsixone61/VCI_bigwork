#include "Cloth/JellyScene.h"
#include <algorithm>

namespace VCX::Cloth {
    namespace GL = Engine::GL;
    namespace {
        constexpr float Offset = .86f;
    }

    JellyScene::JellyScene():
        shader({ GL::SharedShader("assets/shaders/cloth.vert"), GL::SharedShader("assets/shaders/cloth.frag") }),
        triangles(GL::VertexLayout().Add<glm::vec3>("position", GL::DrawFrequency::Stream, 0).Add<glm::vec3>("normal", GL::DrawFrequency::Stream, 1)) {}

    void JellyScene::OnSetupPropsUI() {
        ImGui::TextWrapped("Drag either top face down or up. Both blocks follow the same press.");
        float compression = float((1 - target) * 100);
        if (ImGui::SliderFloat("Compression", &compression, 0, 35, "%.0f%%"))
            target = 1 - compression / 100.;
        if (ImGui::Button("Reset press")) {
            weak.Reset();
            strong.Reset();
            height = target = 1;
            accumulated     = 0;
            settleSteps     = 0;
            grab.reset();
        }
        ImGui::Separator();
        ImGui::Text("Weak     V/V0   %.4f", weak.VolumeRatio());
        ImGui::Text("Strong   V/V0   %.4f", strong.VolumeRatio());
    }

    void JellyScene::DrawBlock(const Jelly & block, float offset, glm::vec3 color) {
        const auto &           ids = block.Surface();
        std::vector<glm::vec3> p(ids.size()), normals(ids.size());
        for (std::size_t k = 0; k < ids.size(); k += 3) {
            for (int i = 0; i < 3; ++i) {
                const auto v = block.Positions().row(ids[k + i]);
                p[k + i]     = { float(v.x()) + offset, float(v.y()), float(v.z()) };
            }
            const auto n = glm::normalize(glm::cross(p[k + 1] - p[k], p[k + 2] - p[k]));
            normals[k] = normals[k + 1] = normals[k + 2] = n;
        }
        triangles.UpdateVertexBuffer("position", Engine::make_span_bytes<glm::vec3>(p));
        triangles.UpdateVertexBuffer("normal", Engine::make_span_bytes<glm::vec3>(normals));
        shader.GetUniforms().SetByName("u_BaseColor", color);
        triangles.Draw({ shader.Use() });
    }

    Labs::Common::CaseRenderResult JellyScene::OnRender(std::pair<std::uint32_t, std::uint32_t> size) {
        size.first  = std::max(1u, size.first);
        size.second = std::max(1u, size.second);
        accumulated += std::clamp(double(ImGui::GetIO().DeltaTime), 0., 3. * TimeStep);
        while (accumulated >= TimeStep) {
            if (target != height) {
                height += std::clamp(target - height, -.015, .015);
                settleSteps = 120;
            }
            if (settleSteps > 0) {
                weak.Step(height);
                strong.Step(height);
                --settleSteps;
            }
            accumulated -= TimeStep;
        }
        const float aspect = float(size.first) / size.second;
        camera.Target      = { 0, .45f, 0 };
        camera.Fovy        = 32.f;
        camera.Eye         = camera.Target + glm::normalize(glm::vec3(.22f, .52f, 1.f)) * std::max(3.35f, 6.0f / aspect);
        view.Set(camera, { size.first, size.second });
        frame.Resize(size);
        shader.GetUniforms().SetByName("u_View", camera.GetViewMatrix());
        shader.GetUniforms().SetByName("u_Projection", camera.GetProjectionMatrix(aspect));
        shader.GetUniforms().SetByName("u_Eye", camera.Eye);
        shader.GetUniforms().SetByName("u_StretchMap", 0);
        gl_using(frame);
        glEnable(GL_DEPTH_TEST);
        DrawBlock(weak, -Offset, { .23f, .70f, .84f });
        DrawBlock(strong, Offset, { .90f, .48f, .23f });
        glDisable(GL_DEPTH_TEST);
        return { .Fixed = false, .Flipped = true, .Image = frame.GetColorAttachment(), .ImageSize = size };
    }

    std::optional<glm::dvec3> JellyScene::PickTop(glm::dvec2 pixel) const {
        const auto origin = view.Unproject(pixel, -1);
        const auto ray    = view.Unproject(pixel, 1) - origin;
        if (ray.y >= -1e-9) return {};
        const auto p = origin + ((height - origin.y) / ray.y) * ray;
        if (std::abs(p.z) <= .5 && std::abs(std::abs(p.x) - Offset) <= .5) return p;
        return {};
    }

    void JellyScene::OnProcessInput(ImVec2 const & pos) {
        const glm::dvec2 mouse { pos.x, pos.y };
        const auto       hit = ImGui::IsItemHovered() ? PickTop(mouse) : std::nullopt;
        if (hit || grab) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        if (hit && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) grab = hit;
        if (grab && ImGui::IsMousePosValid()) {
            // Invert the projected screen y on the vertical line through the grabbed point.
            const auto   a   = view.viewProjection * glm::dvec4(grab->x, 0, grab->z, 1);
            const auto   b   = view.viewProjection[1];
            const double ndc = 1 - 2 * mouse.y / view.size.y;
            const double den = ndc * b.w - b.y;
            if (std::abs(den) > 1e-9) target = std::clamp((a.y - ndc * a.w) / den, Jelly::MinHeight, 1.);
        }
        if (! ImGui::IsMouseDown(ImGuiMouseButton_Left)) grab.reset();

        const auto origin = ImGui::GetItemRectMin();
        auto *     draw   = ImGui::GetWindowDrawList();
        for (float center : { -Offset, Offset }) {
            auto screen = [&](float x, float y, float z) -> std::optional<ImVec2> {
                const auto p = view.Project({ center + x, y, z });
                if (! p) return {};
                return ImVec2(origin.x + float(p->x), origin.y + float(p->y));
            };
            if (auto label = screen(0, -.12f, .5f)) {
                const char * name = center < 0 ? "Weak" : "Strong";
                label->x -= ImGui::CalcTextSize(name).x * .5f;
                draw->AddText(*label, IM_COL32_WHITE, name);
            }
            std::array<ImVec2, 4> corners;
            bool                  visible = true;
            for (int i = 0; i < 4; ++i) {
                auto p = screen((i == 1 || i == 2) ? .5f : -.5f, float(height), i >= 2 ? .5f : -.5f);
                if (p) corners[i] = *p;
                else visible = false;
            }
            if (visible) draw->AddPolyline(corners.data(), 4, IM_COL32(245, 235, 188, 210), ImDrawFlags_Closed, 1.5f);
        }
    }
} // namespace VCX::Cloth
