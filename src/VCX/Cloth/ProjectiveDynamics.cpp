#include "Cloth/ProjectiveDynamics.h"
#include <algorithm>
#include <set>
#include <stdexcept>
#include <utility>

namespace VCX::Cloth {
    using Vec = Eigen::RowVector3d;

    static Vec ToRow(glm::vec3 v) {
        return {v.x, v.y, v.z};
    }

    void EdgePD::Build(const ClothModel &grid, double strainStiffness, double bendStiffness) {
        const auto &s = grid.physics;
        stiffness = s.Stiffness;
        freeCount = 0;
        row.assign(s.Positions.size(), -1);

        std::vector<Eigen::Triplet<double>> entries;

        // 给自由顶点编号，并加入惯性项 m_i / h²。
        for (int i = 0; i < static_cast<int>(row.size()); ++i) {
            if (s.Fixed[i]) continue;

            row[i] = freeCount++;
            entries.emplace_back(
                row[i], row[i],
                grid.vertexMass[i] / (double(TimeStep) * TimeStep)
            );
        }

        // 从三角形提取真正的网格边。相邻三角形共享的边只加入一次。
        edges.clear();
        std::set<std::pair<int, int>> seen;
        const auto &idx = grid.surface.Indices;

        for (std::size_t t = 0; t < idx.size(); t += 3) {
            for (int k = 0; k < 3; ++k) {
                int a = idx[t + k];
                int b = idx[t + (k + 1) % 3];
                if (a > b) std::swap(a, b);
                if (!seen.emplace(a, b).second) continue;

                edges.push_back({
                    a, b,
                    ToRow(grid.restPositions[a] - grid.restPositions[b])
                });

                const int i = row[a], j = row[b];
                if (i >= 0) entries.emplace_back(i, i, stiffness);
                if (j >= 0) entries.emplace_back(j, j, stiffness);
                if (i >= 0 && j >= 0) {
                    entries.emplace_back(i, j, -stiffness);
                    entries.emplace_back(j, i, -stiffness);
                }
            }
        }

        faces.clear();
        if (strainStiffness > 0.0) {
            for (std::size_t t = 0; t < grid.restTriangles.size(); ++t) {
                const auto &rest = grid.restTriangles[t];
                Face f;
                for (int i = 0; i < 3; ++i)
                    f.id[i] = static_cast<int>(idx[3*t + i]);
                f.G = MakeGradMap(rest.invDm);
                f.w = strainStiffness * rest.area;
                f.H = f.w * f.G.transpose() * f.G;

                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j) {
                        int r = row[f.id[i]], c = row[f.id[j]];
                        if (r >= 0 && c >= 0) entries.emplace_back(r, c, f.H(i,j));
                    }
                faces.push_back(f);
            }
        }
        fixedBendTerms.clear();
        if (bendStiffness > 0.0) {
            const auto &B = grid.bendOperator;
            const Eigen::SparseMatrix<double> K = bendStiffness * (B.transpose() * B);
            for (int col = 0; col < K.outerSize(); ++col) {
                for (Eigen::SparseMatrix<double>::InnerIterator term(K, col); term; ++term) {
                    const int i = row[term.row()], j = row[term.col()];
                    if (i < 0) continue;
                    if (j >= 0) entries.emplace_back(i, j, term.value());
                    else fixedBendTerms.push_back({i, col, term.value()});
                }
            }
        }
        system.Build(freeCount, entries);
    }
    void EdgePD::Step(ClothModel &grid, int iterations) const {
        if (iterations < 1)
            throw std::invalid_argument("PD needs at least one iteration");

        auto &s = grid.physics;
        const double h = TimeStep;
        Eigen::MatrixXd x(row.size(), 3), base(freeCount, 3);

        // 1. 预测每个自由顶点，保存本时间步固定的惯性右端。
        for (int i = 0; i < x.rows(); ++i) {
            x.row(i) = ToRow(s.Positions[i]);
            if (row[i] < 0) continue;

            x.row(i) += h * ToRow(s.Velocities[i])
                      + h*h * Vec(0, -s.Gravity, 0);
            base.row(row[i]) = (grid.vertexMass[i] / (h*h)) * x.row(i);
        }

        // Flat rest cloth has zero target curvature. Only known pin positions
        // contribute to the bending RHS; these stay constant within a step.
        for (const auto &term : fixedBendTerms)
            base.row(term.freeRow) -= term.coefficient * x.row(term.fixedVertex);

        for (int pass = 0; pass < iterations; ++pass) {
            Eigen::MatrixXd rhs = base;

            for (const Edge &e : edges) {
                // 2. 局部投影：当前方向 × 初始长度。
                const Vec d = x.row(e.a) - x.row(e.b);
                const double length = d.norm();
                Vec p = e.rest;
                if (length > 1e-12)
                    p = (e.rest.norm() / length) * d;

                // 3. 把局部目标加入全局右端。
                const int i = row[e.a], j = row[e.b];
                if (i >= 0) {
                    rhs.row(i) += stiffness * p;
                    if (j < 0) rhs.row(i) += stiffness * x.row(e.b);
                }
                if (j >= 0) {
                    rhs.row(j) -= stiffness * p;
                    if (i < 0) rhs.row(j) += stiffness * x.row(e.a);
                }
            }

            // 4. 用已分解的 A 求所有自由顶点的新位置。
            for (const Face &f : faces) {
                Eigen::Matrix3d X;
                for (int i = 0; i < 3; ++i) X.row(i) = x.row(f.id[i]);
                const Gradient F = (f.G * X).transpose();
                const Gradient P = ProjectStrain(F);
                const Eigen::Matrix3d target = f.w * f.G.transpose() * P.transpose();

                for (int i = 0; i < 3; ++i) {
                    int r = row[f.id[i]];
                    if (r < 0) continue;
                    rhs.row(r) += target.row(i);
                    for (int j = 0; j < 3; ++j)
                        if (row[f.id[j]] < 0) rhs.row(r) -= f.H(i,j) * X.row(j);
                }
            }
            const Eigen::MatrixXd next = system.Solve(rhs);

            for (int i = 0; i < x.rows(); ++i)
                if (row[i] >= 0) x.row(i) = next.row(row[i]);
        }

        // 5. 最后一轮结束后，才把结果写回物理状态。
        for (int i = 0; i < x.rows(); ++i) {
            if (row[i] < 0) {
                s.Velocities[i] = glm::vec3(0.f);
                continue;
            }
            glm::vec3 next(x(i, 0), x(i, 1), x(i, 2));
            s.Velocities[i] = (next - s.Positions[i]) / TimeStep;
            s.Positions[i] = next;
        }
    }
}
