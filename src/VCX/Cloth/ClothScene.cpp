#include <algorithm>
#include <cstdio>
#include "Cloth/ClothScene.h"
#include "Engine/app.h"

namespace VCX::Cloth {
    namespace GL = Engine::GL;

    ClothScene::ClothScene()
        : shader({GL::SharedShader("assets/shaders/cloth.vert"), GL::SharedShader("assets/shaders/cloth.frag")}),
          triangles(GL::VertexLayout()
              .Add<glm::vec3>("position", GL::DrawFrequency::Stream, 0)
              .Add<glm::vec3>("normal", GL::DrawFrequency::Stream, 1)),
          heatTriangles(GL::VertexLayout()
              .Add<glm::vec3>("position", GL::DrawFrequency::Stream, 0)
              .Add<glm::vec3>("color", GL::DrawFrequency::Stream, 2)),
          sphereItem(GL::VertexLayout()
              .Add<glm::vec3>("position", GL::DrawFrequency::Static, 0)
              .Add<glm::vec3>("normal", GL::DrawFrequency::Static, 1)) {
        const auto mesh = MakeSphereMesh(sphere);
        sphereItem.UpdateElementBuffer(mesh.Indices);
        sphereItem.UpdateVertexBuffer("position", Engine::make_span_bytes<glm::vec3>(mesh.Positions));
        sphereItem.UpdateVertexBuffer("normal", Engine::make_span_bytes<glm::vec3>(mesh.Normals));
        orbit.AutoRotate = false;
        orbit.Save(camera);
        Reset();
    }

    void ClothScene::Reset() {
        drag.End();
        stretchDirty = true;
        model = MakeGrid(10);
        if (startFolded) SetFoldedPose(model);
        pd.Build(model, strainStiffness, bendStiffness);
        triangles.UpdateElementBuffer(model.surface.Indices);
        paused = true;
        accumulated = 0.f;
    }

    void ClothScene::OnSetupPropsUI() {
        if (ImGui::Button(paused ? "Start" : "Pause")) paused = !paused;
        ImGui::SameLine();
        if (ImGui::Button("Reset")) Reset();
        if (ImGui::Checkbox("Projective Dynamics", &usePD)) Reset();
        if (ImGui::Checkbox("Start folded (90 deg)", &startFolded)) Reset();
        if (ImGui::Checkbox("Static sphere", &sphereEnabled)) Reset();
        ImGui::Checkbox("Wireframe", &wireframe);
        ImGui::Checkbox("Triangle stretch", &showStretch);
        ImGui::TextWrapped("Drag a yellow pin with the left mouse button. Drag empty space to orbit.");
        if (ImGui::SliderFloat("Stiffness", &model.physics.Stiffness, 10.f, 300.f))
            pd.Build(model, strainStiffness, bendStiffness);
        if (usePD && ImGui::SliderFloat("Triangle stiffness", &strainStiffness, 0.f, 3000.f))
            pd.Build(model, strainStiffness, bendStiffness);
        if (usePD && ImGui::SliderFloat("Bending stiffness", &bendStiffness, 0.f, 5.f))
            pd.Build(model, strainStiffness, bendStiffness);
        ImGui::SliderFloat("Gravity", &model.physics.Gravity, 0.f, 9.8f);
        ImGui::Text("%zu vertices / %zu triangles", model.physics.Positions.size(), model.surface.Indices.size() / 3);
        ImGui::Text("%zu boundary vertices", model.boundaryVertices);
    }

    Labs::Common::CaseRenderResult ClothScene::OnRender(std::pair<std::uint32_t, std::uint32_t> size) {
        if (!paused) {
            accumulated += std::clamp(Engine::GetDeltaTime(), 0.f, 0.1f);
            std::vector<glm::vec3> previous;
            while (accumulated >= TimeStep) {
                if (sphereEnabled) previous = model.physics.Positions;
                if (usePD) pd.Step(model);
                else AdvanceMassSpringSystem(model.physics, TimeStep);
                if (sphereEnabled) ResolveSphereContact(model, previous, sphere);
                stretchDirty = true;
                accumulated -= TimeStep;
            }
            UpdateSurface(model);
        }
        if (showStretch) {
            if (stretchDirty) {
                stretch.Update(model);
                heatTriangles.UpdateVertexBuffer("position", Engine::make_span_bytes<glm::vec3>(stretch.positions));
                heatTriangles.UpdateVertexBuffer("color", Engine::make_span_bytes<glm::vec3>(stretch.colors));
                stretchDirty = false;
            }
        } else {
            triangles.UpdateVertexBuffer("position", Engine::make_span_bytes<glm::vec3>(model.surface.Positions));
            triangles.UpdateVertexBuffer("normal", Engine::make_span_bytes<glm::vec3>(model.surface.Normals));
        }
        size.first = std::max(1u, size.first);
        size.second = std::max(1u, size.second);
        frame.Resize(size);
        if (drag.selected < 0) orbit.Update(camera);
        pinView.Set(camera, {size.first, size.second});
        shader.GetUniforms().SetByName("u_Projection", camera.GetProjectionMatrix(float(size.first) / size.second));
        shader.GetUniforms().SetByName("u_View", camera.GetViewMatrix());
        shader.GetUniforms().SetByName("u_Eye", camera.Eye);
        gl_using(frame);
        glEnable(GL_DEPTH_TEST);
        shader.GetUniforms().SetByName("u_StretchMap", 0);
        if (sphereEnabled) {
            shader.GetUniforms().SetByName("u_BaseColor", glm::vec3(0.88f, 0.39f, 0.14f));
            sphereItem.Draw({shader.Use()});
        }
        shader.GetUniforms().SetByName("u_BaseColor", glm::vec3(0.16f, 0.58f, 0.68f));
        glPolygonMode(GL_FRONT_AND_BACK, wireframe ? GL_LINE : GL_FILL);
        if (showStretch) {
            shader.GetUniforms().SetByName("u_StretchMap", 1);
            heatTriangles.Draw({shader.Use()});
        } else {
            triangles.Draw({shader.Use()});
        }
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glDisable(GL_DEPTH_TEST);
        return {.Fixed = false, .Flipped = true, .Image = frame.GetColorAttachment(), .ImageSize = size};
    }

    void ClothScene::OnProcessInput(ImVec2 const &pos) {
        const glm::dvec2 mouse{pos.x, pos.y};
        const bool hovered = ImGui::IsItemHovered();
        const bool leftDown = ImGui::IsMouseDown(ImGuiMouseButton_Left);
        const bool captured = drag.selected >= 0;
        if (!captured && hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            drag.Begin(model.physics, pinView, mouse);
        const int underMouse = hovered ? drag.Pick(model.physics, pinView, mouse) : -1;
        if (underMouse >= 0 || captured) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);

        // Overlay the same vertex positions that produced the current framebuffer.
        const ImVec2 origin = ImGui::GetItemRectMin();
        auto *draw = ImGui::GetWindowDrawList();
        draw->PushClipRect(origin, ImGui::GetItemRectMax(), true);
        if (showStretch) {
            const float line = ImGui::GetTextLineHeight();
            const ImVec2 a(origin.x + 8.f, origin.y + 8.f);
            char title[80], end[40];
            std::snprintf(title, sizeof(title), "Peak stretch  %.2f%%", 100.0 * stretch.peak);
            std::snprintf(end, sizeof(end), "%.2f%%", 100.0 * stretch.scale);
            const float width = std::max(8.f * line, ImGui::CalcTextSize(title).x);
            const float x = a.x + 8.f, y = a.y + line + 9.f;
            draw->AddRectFilled(a, {x + width + 8.f, y + line + 14.f}, IM_COL32(20, 24, 32, 225), 4.f);
            draw->AddText({x, a.y + 4.f}, IM_COL32_WHITE, title);
            auto colorAt = [](double u) {
                const auto c = StretchMap::Color(u);
                return ImGui::ColorConvertFloat4ToU32({c.r, c.g, c.b, 1.f});
            };
            for (int k = 0; k < 2; ++k) {
                const auto left = colorAt(k * 0.5), right = colorAt((k + 1) * 0.5);
                draw->AddRectFilledMultiColor({x + k * width / 2, y}, {x + (k + 1) * width / 2, y + 7.f},
                                              left, right, right, left);
            }
            draw->AddText({x, y + 9.f}, IM_COL32_WHITE, "0%");
            draw->AddText({x + width - ImGui::CalcTextSize(end).x, y + 9.f}, IM_COL32_WHITE, end);
        }
        for (int i = 0; i < int(model.physics.Fixed.size()); ++i) {
            if (!model.physics.Fixed[i]) continue;
            const auto p = pinView.Project(model.surface.Positions[i]);
            if (!p) continue;
            const ImVec2 center(origin.x + float(p->x), origin.y + float(p->y));
            const bool active = drag.selected == i && leftDown;
            const auto color = active ? IM_COL32(100, 255, 165, 255) : IM_COL32(255, 218, 77, 255);
            draw->AddCircleFilled(center, 7.f, IM_COL32(33, 35, 38, 255));
            draw->AddCircleFilled(center, 5.f, color);
            if (active || underMouse == i) draw->AddCircle(center, float(PinDrag::HitRadius), color);
        }
        draw->PopClipRect();

        if (drag.selected >= 0) {
            if (ImGui::IsMousePosValid() && (leftDown || ImGui::IsMouseReleased(ImGuiMouseButton_Left))) {
                const auto oldPin = model.physics.Positions[drag.selected];
                std::vector<glm::vec3> beforeDrag;
                if (sphereEnabled) beforeDrag = model.physics.Positions;
                drag.Move(model.physics, pinView, mouse, sphereEnabled ? &sphere : nullptr);
                if (sphereEnabled && model.physics.Positions[drag.selected] != oldPin)
                    ResolveSphereContact(model, beforeDrag, sphere);
                if (paused) UpdateSurface(model);
                stretchDirty = true;
            }
            if (!leftDown) drag.End();
        } else {
            orbit.ProcessInput(camera, pos);
        }
    }
}
