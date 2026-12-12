#pragma once

#include <vector>
#include <Eigen/SparseCore>
#include "Cloth/MassSpringSystem.h"
#include "Engine/SurfaceMesh.h"

namespace VCX::Cloth {
    struct RestTriangle {
        glm::mat2 invDm;
        float area;
    };

    struct ClothModel {
        MassSpringSystem physics;
        Engine::SurfaceMesh surface;
        std::size_t boundaryVertices = 0;

        std::vector<glm::vec3> restPositions;
        std::vector<RestTriangle> restTriangles;
        std::vector<float> vertexMass;
        // Rows are sqrt(rest area) times the interior cotangent Laplacian.
        Eigen::SparseMatrix<double> bendOperator;
    };

    ClothModel MakeGrid(unsigned cells);
    void AdvanceMassSpringSystem(MassSpringSystem &system, float dt);
    void SetFoldedPose(ClothModel &model);
    void UpdateSurface(ClothModel &model);
    constexpr float TimeStep = 1.f / 60.f;
}