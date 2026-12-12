#include "Cloth/TriangleStrain.h"
#include <Eigen/SVD>

namespace VCX::Cloth {
    GradMap MakeGradMap(const glm::mat2 &invDm) {
        Eigen::Matrix2d B;
        for (int r = 0; r < 2; ++r)
            for (int c = 0; c < 2; ++c)
                B(r, c) = invDm[c][r];

        GradMap D;
        D << -1, 1, 0,
             -1, 0, 1;
        return B.transpose() * D;
    }

    Gradient ProjectStrain(const Gradient &F, Eigen::Vector2d *measured) {
        Eigen::JacobiSVD<Gradient, Eigen::ComputeFullU | Eigen::ComputeFullV> svd(F);
        const Eigen::Vector2d sigma = svd.singularValues();
        if (measured) *measured = sigma;
        const Eigen::Vector2d limited = sigma.cwiseMax(0.90).cwiseMin(1.10);
        return svd.matrixU().leftCols<2>() * limited.asDiagonal()
             * svd.matrixV().transpose();
    }
}
