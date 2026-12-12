#pragma once
#include "Cloth/ClothModel.h"

namespace VCX::Cloth {
    constexpr int ExperimentSteps = 60;
    glm::vec3 ExperimentPin(glm::vec3 rest, int step);
    double UnitBendEnergy(const ClothModel &grid);
    int CompareConstraints();
}
