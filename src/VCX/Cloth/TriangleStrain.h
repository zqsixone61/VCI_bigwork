#pragma once
#include <Eigen/Core>
#include <glm/glm.hpp>

namespace VCX::Cloth {
    using GradMap = Eigen::Matrix<double, 2, 3>;
    using Gradient = Eigen::Matrix<double, 3, 2>;

    GradMap MakeGradMap(const glm::mat2 &invDm);
    Gradient ProjectStrain(const Gradient &F, Eigen::Vector2d *measured = nullptr);
}
