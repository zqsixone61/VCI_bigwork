#include <algorithm>
#include <Eigen/SVD>
#include "Cloth/StretchMap.h"
#include "Cloth/TriangleStrain.h"

namespace VCX::Cloth {
    glm::vec3 StretchMap::Color(double fraction) {
        const glm::vec3 blue{0.12f, 0.32f, 0.72f};
        const glm::vec3 yellow{1.00f, 0.86f, 0.32f};
        const glm::vec3 red{0.90f, 0.12f, 0.20f};
        const float u = float(std::clamp(fraction, 0.0, 1.0));
        return u <= 0.5f ? glm::mix(blue, yellow, 2.f * u)
                         : glm::mix(yellow, red, 2.f * u - 1.f);
    }

    void StretchMap::Update(const ClothModel &model) {
        const auto &indices = model.surface.Indices;
        tension.resize(model.restTriangles.size());
        positions.resize(indices.size());
        colors.resize(indices.size());
        peak = 0.0;
        for (std::size_t t = 0; t < tension.size(); ++t) {
            Eigen::Matrix3d X;
            for (int k = 0; k < 3; ++k) {
                const auto &p = model.surface.Positions[indices[3*t + k]];
                positions[3*t + k] = p;
                X.row(k) << p.x, p.y, p.z;
            }
            const Gradient F = (MakeGradMap(model.restTriangles[t].invDm) * X).transpose();
            // Same singular values as the PD local step, evaluated on the rendered mesh.
            // A values-only SVD skips computing U and V.
            const Eigen::JacobiSVD<Gradient> svd(F);
            tension[t] = std::max(0.0, svd.singularValues()[0] - 1.0);
            peak = std::max(peak, tension[t]);
        }
        scale = std::max(0.01, peak);
        for (std::size_t t = 0; t < tension.size(); ++t)
            std::fill_n(colors.begin() + 3*t, 3, Color(tension[t] / scale));
    }
}
