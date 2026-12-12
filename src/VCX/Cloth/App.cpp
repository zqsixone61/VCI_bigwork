#include "Cloth/App.h"

namespace VCX::Cloth {
    App::App() : _ui(Labs::Common::UIOptions { }) {
    }

    void App::OnFrame() {
        _ui.Setup(_cases, _caseId);
    }
}
