#pragma once
#include "Cloth/Jelly.h"
#include "Cloth/PinDrag.h"
#include "Engine/GL/Frame.hpp"
#include "Engine/GL/Program.h"
#include "Engine/GL/RenderItem.h"
#include "Labs/Common/ICase.h"

namespace VCX::Cloth {
    class JellyScene : public Labs::Common::ICase {
    public:
        JellyScene();
        std::string_view const         GetName() override { return "Jelly compression"; }
        void                           OnSetupPropsUI() override;
        Labs::Common::CaseRenderResult OnRender(std::pair<std::uint32_t, std::uint32_t> size) override;
        void                           OnProcessInput(ImVec2 const & pos) override;

    private:
        void                          DrawBlock(const Jelly & block, float offset, glm::vec3 color);
        std::optional<glm::dvec3>     PickTop(glm::dvec2 pixel) const;
        Jelly                         weak { Jelly::WeakVolume }, strong { Jelly::StrongVolume };
        Engine::GL::UniqueProgram     shader;
        Engine::GL::UniqueRenderItem  triangles;
        Engine::GL::UniqueRenderFrame frame;
        Engine::Camera                camera;
        PinView                       view;
        std::optional<glm::dvec3>     grab;
        double                        height = 1, target = 1, accumulated = 0;
        int                           settleSteps = 0;
    };
} // namespace VCX::Cloth
