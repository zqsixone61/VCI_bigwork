#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include "Cloth/ClothModel.h"
#include "Cloth/DCEL.hpp"

namespace VCX::Cloth {
    static void BuildRestData(ClothModel &model) {
        constexpr float surfaceDensity = 1.f;
        model.restPositions = model.physics.Positions;
        model.vertexMass.assign(model.restPositions.size(), 0.f);

        const auto &indices = model.surface.Indices;
        model.restTriangles.clear();
        model.restTriangles.reserve(indices.size() / 3);

        for (std::size_t k = 0; k < indices.size(); k += 3) {
            const auto a = indices[k], b = indices[k + 1], c = indices[k + 2];
            const glm::vec3 ab = model.restPositions[b] - model.restPositions[a];
            const glm::vec3 ac = model.restPositions[c] - model.restPositions[a];

            // 初始布面平铺在 xz 平面。GLM 用两个列向量构造矩阵。
            const glm::mat2 Dm{glm::vec2{ab.x, ab.z}, glm::vec2{ac.x, ac.z}};
            const float area = 0.5f * std::abs(glm::determinant(Dm));
            if (area == 0.f) throw std::runtime_error("degenerate rest triangle");

            model.restTriangles.push_back({glm::inverse(Dm), area});

            const float share = surfaceDensity * area / 3.f;
            model.vertexMass[a] += share;
            model.vertexMass[b] += share;
            model.vertexMass[c] += share;
        }
    }
    // Opposite angles use rest positions, just as the grid uses rest areas.
    static double Cotangent(glm::dvec3 at, glm::dvec3 a, glm::dvec3 b) {
        const auto u = a - at, v = b - at;
        const double twiceArea = glm::length(glm::cross(u, v));
        if (!(twiceArea > 0.0)) throw std::runtime_error("degenerate bending triangle");
        return glm::dot(u, v) / twiceArea;
    }

    static void BuildBendOperator(ClothModel &model, const Labs::GeometryProcessing::DCEL &topology) {
        const auto &rest = model.restPositions;
        std::vector<double> areas(rest.size(), 0.0);
        const auto &idx = model.surface.Indices;
        for (std::size_t k = 0; k < idx.size(); ++k)
            areas[idx[k]] += model.restTriangles[k / 3].area / 3.0;

        std::vector<Eigen::Triplet<double>> coefficients;
        int ring = 0;
        for (std::uint32_t i = 0; i < rest.size(); ++i) {
            const auto *center = topology.Vertex(i);
            if (center->OnBoundary()) continue;
            const double scale = 0.5 / std::sqrt(areas[i]);
            double sum = 0.0;
            for (auto opposite : center->Ring()) {
                const auto *edge = opposite->PrevEdge();
                const auto j = edge->To();
                const auto a = edge->OppositeVertex(), b = edge->TwinOppositeVertex();
                const double weight = scale * (Cotangent(rest[a], rest[i], rest[j])
                                             + Cotangent(rest[b], rest[i], rest[j]));
                if (weight != 0.0) coefficients.emplace_back(ring, j, weight);
                sum += weight;
            }
            coefficients.emplace_back(ring, i, -sum);
            ++ring;
        }
        model.bendOperator.resize(ring, rest.size());
        model.bendOperator.setFromTriplets(coefficients.begin(), coefficients.end());
    }

    ClothModel MakeGrid(unsigned cells) {
        if (cells == 0) throw std::invalid_argument("grid needs at least one cell");
        ClothModel model;
        auto &system = model.physics;
        const unsigned width = cells + 1;
        auto id = [width](unsigned i, unsigned j) { return i * width + j; };

        // Lab 4 grid and its structural, diagonal, and two-hop springs.
        for (unsigned i = 0; i < width; ++i) {
            for (unsigned j = 0; j < width; ++j) {
                float u = float(i) / cells, v = float(j) / cells;
                system.AddParticle({2.f * u - 1.f, 1.f, 2.f * v - 1.f});
                auto p = id(i, j);
                if (i > 0) system.AddSpring(p, id(i - 1, j));
                if (i > 1) system.AddSpring(p, id(i - 2, j));
                if (j > 0) system.AddSpring(p, id(i, j - 1));
                if (j > 1) system.AddSpring(p, id(i, j - 2));
                if (i > 0 && j > 0) system.AddSpring(p, id(i - 1, j - 1));
                if (i > 0 && j < cells) system.AddSpring(p, id(i - 1, j + 1));
                if (i > 0 && j > 0) {
                    auto a = id(i - 1, j - 1), b = id(i, j - 1), c = id(i - 1, j);
                    // Point the diagonal inward at each corner so both corner
                    // triangles connect the tip to the interior of the cloth.
                    const bool useMainDiagonal =
                        ((i <= cells / 2) == (j <= cells / 2));
                    if (useMainDiagonal)
                        model.surface.Indices.insert(model.surface.Indices.end(), {a, c, p, a, p, b});
                    else
                        model.surface.Indices.insert(model.surface.Indices.end(), {a, c, b, c, p, b});
                }
            }
        }
        system.Fixed[id(0, 0)] = system.Fixed[id(0, cells)] = true;
        BuildRestData(model);
        UpdateSurface(model);
        Labs::GeometryProcessing::DCEL topology(model.surface);
        if (!topology.IsManifold()) throw std::runtime_error("grid topology is not manifold");
        for (unsigned i = 0; i < system.Positions.size(); ++i) {
            if (topology.Vertex(i)->OnBoundary()) ++model.boundaryVertices;
        }
        BuildBendOperator(model, topology);
        return model;
    }

    // Start from the rest grid and rotate its x>0 half about the center line.
    void SetFoldedPose(ClothModel &model) {
        model.physics.Positions = model.restPositions;
        std::fill(model.physics.Velocities.begin(), model.physics.Velocities.end(), glm::vec3(0.f));
        for (auto &p : model.physics.Positions) {
            if (p.x <= 0.f) continue;
            p.y += p.x;
            p.x = 0.f;
        }
        UpdateSurface(model);
    }

    void UpdateSurface(ClothModel &model) {
        model.surface.Positions = model.physics.Positions;
        model.surface.Normals = model.surface.ComputeNormals();
    }
}
