#pragma once

#include <vector>

#include "Engine/app.h"
#include "Cloth/ClothScene.h"
#include "Cloth/JellyScene.h"
#include "Labs/Common/UI.h"

namespace VCX::Cloth {

    class App : public Engine::IApp {
    private:
        Labs::Common::UI             _ui;

        ClothScene         _scene;
        JellyScene         _jelly;

        std::size_t        _caseId = 0;

        std::vector<std::reference_wrapper<Labs::Common::ICase>> _cases = {
            _scene, _jelly
        };

    public:
        App();
        void OnFrame() override;
    };
}
