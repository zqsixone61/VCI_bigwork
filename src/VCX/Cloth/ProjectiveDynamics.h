#pragma once

#include "Cloth/PDSystem.h"
#include <array>
#include <vector>
#include "Cloth/TriangleStrain.h"
#include "Cloth/ClothModel.h"

namespace VCX::Cloth {
    class EdgePD {
    public:
        void Build(const ClothModel &grid, double strainStiffness = 0.0, double bendStiffness = 0.0);
        void Step(ClothModel &grid, int iterations = 5) const;

        int EdgeCount() const { return static_cast<int>(edges.size()); }
        int Builds() const { return system.Builds(); }
        double FactorMilliseconds() const { return system.FactorMilliseconds(); }

    private:
        struct Edge {
            int a, b;
            Eigen::RowVector3d rest;
        };

        struct Face {
            std::array<int, 3> id;
            GradMap G;
            Eigen::Matrix3d H;
            double w;
        };
        struct FixedBendTerm {
            int freeRow, fixedVertex;
            double coefficient;
        };
        std::vector<FixedBendTerm> fixedBendTerms;
        std::vector<Face> faces;
        std::vector<Edge> edges;
        std::vector<int> row;
        int freeCount = 0;
        double stiffness = 0;
        PDSystem system;
    };
}
