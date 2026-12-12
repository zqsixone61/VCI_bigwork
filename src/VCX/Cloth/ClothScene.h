#pragma once

#include "Cloth/ClothModel.h"
#include "Cloth/PinDrag.h"
#include "Cloth/ProjectiveDynamics.h"
#include "Cloth/SphereContact.h"
#include "Cloth/StretchMap.h"
#include "Engine/GL/Frame.hpp"
#include "Engine/GL/Program.h"
#include "Engine/GL/RenderItem.h"
#include "Labs/Common/ICase.h"
#include "Labs/Common/OrbitCameraManager.h"

namespace VCX::Cloth {
    class ClothScene : public Labs::Common::ICase {
    public:
        ClothScene();
        std::string_view const GetName() override { return "Cloth simulation"; }
        void OnSetupPropsUI() override;
        Labs::Common::CaseRenderResult OnRender(std::pair<std::uint32_t, std::uint32_t> size) override;
        void OnProcessInput(ImVec2 const &pos) override;

    private:
        void Reset();
        ClothModel model;
        EdgePD pd;
        bool usePD = true;
        float strainStiffness = 1200.f;
        float bendStiffness = 0.5f;
        bool startFolded = false;
        Engine::GL::UniqueProgram shader;
        Engine::GL::UniqueIndexedRenderItem triangles;
        Engine::GL::UniqueRenderItem heatTriangles;
        StretchMap stretch;
        bool showStretch = false;
        bool stretchDirty = true;
        StaticSphere sphere;
        bool sphereEnabled = true;
        Engine::GL::UniqueIndexedRenderItem sphereItem;
        Engine::GL::UniqueRenderFrame frame;
        Engine::Camera camera{.Eye = {3.f, 2.3f, 3.f}, .Target = {0.f, 0.4f, 0.f}};
        Labs::Common::OrbitCameraManager orbit;
        PinView pinView;
        PinDrag drag;
        bool paused = true;
        bool wireframe = false;
        float accumulated = 0.f;
    };
}
