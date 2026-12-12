#pragma once

#include "Cloth/ClothModel.h"

namespace VCX::Cloth {
    struct StretchMap {
        std::vector<double> tension;
        std::vector<glm::vec3> positions, colors;
        double peak = 0.0;
        double scale = 0.01;

        void Update(const ClothModel &model);
        static glm::vec3 Color(double fraction);
    };
}
