#include <algorithm>
#include <cmath>
#include <Eigen/Sparse>
#include "Cloth/ClothModel.h"

namespace VCX::Cloth {
    constexpr float MinLengthSquared = 1e-12f;

    void AdvanceMassSpringSystem(MassSpringSystem & system, float const dt) {
        if (dt <= 0.f || system.Mass <= 0.f || system.Positions.empty()) return;
        using Matrix = Eigen::SparseMatrix<float>;
        using Block = Eigen::Matrix3f;
        using Vector = Eigen::Vector3f;
        int const count = static_cast<int>(system.Positions.size());
        Eigen::VectorXf rhs = Eigen::VectorXf::Zero(3 * count);
        std::vector<Eigen::Triplet<float>> entries;
        entries.reserve(3 * count + 36 * system.Springs.size());
        for (int i = 0; i < count; ++i) {
            for (int axis = 0; axis < 3; ++axis) entries.emplace_back(3 * i + axis, 3 * i + axis, system.Mass);
            if (system.Fixed[i]) continue;
            auto const & v = system.Velocities[i];
            rhs.segment<3>(3 * i) = system.Mass * Vector(v.x, v.y - dt * system.Gravity, v.z);
        }
        auto const addBlock = [&entries](int i, int j, Block const & block) {
            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) entries.emplace_back(3 * i + row, 3 * j + col, block(row, col));
            }
        };

        for (auto const & spring : system.Springs) {
            int const i = static_cast<int>(spring.AdjIdx.first);
            int const j = static_cast<int>(spring.AdjIdx.second);
            if (system.Fixed[i] && system.Fixed[j]) continue;
            glm::vec3 const separation = system.Positions[j] - system.Positions[i];
            float const lengthSquared = glm::dot(separation, separation);
            Block block;
            Vector force;
            if (lengthSquared > MinLengthSquared) {
                float const length = std::sqrt(lengthSquared);
                Vector const direction = Vector(separation.x, separation.y, separation.z) / length;
                Block const axial = direction * direction.transpose();
                // A compressed spring has negative transverse curvature. Clamp it for LLT.
                float const transverse = std::max(0.f, 1.f - spring.RestLength / length);
                Block const hessian = system.Stiffness * (axial + transverse * (Block::Identity() - axial));
                block = dt * dt * hessian + dt * system.Damping * axial;
                force = system.Stiffness * (length - spring.RestLength) * direction;
            } else if (spring.RestLength == 0.f) {
                block = dt * dt * system.Stiffness * Block::Identity();
                force = system.Stiffness * Vector(separation.x, separation.y, separation.z);
            } else {
                continue;
            }

            if (!system.Fixed[i]) {
                rhs.segment<3>(3 * i) += dt * force;
                addBlock(i, i, block);
            }
            if (!system.Fixed[j]) {
                rhs.segment<3>(3 * j) -= dt * force;
                addBlock(j, j, block);
            }
            if (!system.Fixed[i] && !system.Fixed[j]) {
                addBlock(i, j, -block);
                addBlock(j, i, -block);
            }
        }

        Matrix matrix(3 * count, 3 * count);
        matrix.setFromTriplets(entries.begin(), entries.end());
        Eigen::SimplicialLLT<Matrix> solver(matrix);
        if (solver.info() != Eigen::Success) return;
        Eigen::VectorXf const velocity = solver.solve(rhs);
        if (solver.info() != Eigen::Success || !velocity.allFinite()) return;
        for (int i = 0; i < count; ++i) {
            system.Velocities[i] = glm::vec3(velocity[3 * i], velocity[3 * i + 1], velocity[3 * i + 2]);
            if (!system.Fixed[i]) system.Positions[i] += dt * system.Velocities[i];
        }
    }
}
