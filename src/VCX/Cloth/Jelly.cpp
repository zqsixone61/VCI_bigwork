#include "Cloth/Jelly.h"
#include "Cloth/ClothModel.h"
#include <algorithm>
#include <cmath>
#include <Eigen/Dense>

namespace VCX::Cloth {
    namespace {
        using Mat3              = Eigen::Matrix3d;
        using Vec3              = Eigen::Vector3d;
        constexpr double Shear  = 70;
        constexpr int    Passes = 6;

        Mat3 EdgeMatrix(const Eigen::MatrixXd & x, const std::array<int, 4> & id) {
            Mat3 m;
            for (int i = 0; i < 3; ++i) m.col(i) = (x.row(id[i + 1]) - x.row(id[0])).transpose();
            return m;
        }

        // Minimize ||p-s||^2 on positive stretches with p1*p2*p3=1.
        // Log coordinates keep every line-search candidate on the volume manifold.
        Vec3 VolumeStretches(const Vec3 & s) {
            Vec3 logs = s.cwiseMax(0.1).array().log();
            logs.array() -= logs.mean();
            Vec3 p = logs.array().exp();
            for (int i = 0; i < 10; ++i) {
                const Vec3            g        = p.cwiseProduct(p - s);
                const Eigen::Vector2d gradient = g.head<2>().array() - g.z();
                if (gradient.squaredNorm() < 1e-18) break;
                const Vec3      h = p.cwiseProduct(2 * p - s);
                Eigen::Matrix2d H = Eigen::Matrix2d::Constant(h.z());
                H.diagonal() += h.head<2>();
                Eigen::Vector2d dir = -gradient;
                if (H(0, 0) > 0 && H.determinant() > 1e-12) dir = H.inverse() * dir;
                const Vec3   step(dir.x(), dir.y(), -dir.sum());
                const double energy   = (p - s).squaredNorm();
                bool         accepted = false;
                for (double a = 1; a >= 1.0 / 128; a *= 0.5) {
                    const Vec3 candidate = (logs + a * step).array().exp();
                    if ((candidate - s).squaredNorm() < energy) {
                        logs += a * step;
                        p        = candidate;
                        accepted = true;
                        break;
                    }
                }
                if (! accepted) break;
            }
            return p;
        }
    } // namespace

    Jelly::Jelly(double volumeWeight):
        bulk(volumeWeight) {
        constexpr int n = Cells + 1, count = n * n * n;
        rest.resize(count, 3);
        mass = Eigen::VectorXd::Zero(count);
        row.resize(count, -1);
        int freeCount = 0;
        for (int j = 0; j < n; ++j)
            for (int k = 0; k < n; ++k)
                for (int i = 0; i < n; ++i) {
                    const int v = Id(i, j, k);
                    rest.row(v) << double(i) / Cells - .5, double(j) / Cells, double(k) / Cells - .5;
                    if (j > 0 && j < Cells) row[v] = freeCount++;
                }
        Eigen::Matrix<double, 3, 4> D;
        D.col(0).setConstant(-1);
        D.rightCols<3>().setIdentity();
        std::vector<Eigen::Triplet<double>> entries, coupling;
        for (int j = 0; j < Cells; ++j)
            for (int k = 0; k < Cells; ++k)
                for (int i = 0; i < Cells; ++i) {
                    std::array<int, 3> axes { 0, 1, 2 };
                    do {
                        Eigen::Vector3i corner(i, j, k);
                        Tet             t;
                        t.id[0] = Id(i, j, k);
                        for (int v = 0; v < 3; ++v) {
                            ++corner[axes[v]];
                            t.id[v + 1] = Id(corner.x(), corner.y(), corner.z());
                        }
                        if (EdgeMatrix(rest, t.id).determinant() < 0) std::swap(t.id[1], t.id[2]);
                        const Mat3 dm = EdgeMatrix(rest, t.id);
                        t.volume      = dm.determinant() / 6;
                        t.G           = dm.inverse().transpose() * D;
                        restVolume += t.volume;
                        const Eigen::Matrix4d K = t.volume * (Shear + bulk) * t.G.transpose() * t.G;
                        for (int v = 0; v < 4; ++v) {
                            const int a = t.id[v];
                            mass[a] += t.volume / 4;
                            if (row[a] < 0) continue;
                            for (int w = 0; w < 4; ++w) {
                                const int b = t.id[w];
                                if (row[b] >= 0) entries.emplace_back(row[a], row[b], K(v, w));
                                else coupling.emplace_back(row[a], b, K(v, w));
                            }
                        }
                        // A tet face on a box boundary is an exterior render triangle.
                        for (int v = 0; v < 4; ++v) {
                            int a = t.id[(v + 1) % 4], b = t.id[(v + 2) % 4], c = t.id[(v + 3) % 4];
                            for (int axis = 0; axis < 3; ++axis) {
                                const double lo = axis == 1 ? 0 : -.5;
                                const double q  = rest(a, axis);
                                if ((q != lo && q != lo + 1) || rest(b, axis) != q || rest(c, axis) != q) continue;
                                const Vec3 ab = rest.row(b) - rest.row(a), ac = rest.row(c) - rest.row(a);
                                if (ab.cross(ac).dot(rest.row(t.id[v]) - rest.row(a)) > 0) std::swap(b, c);
                                surface.insert(surface.end(), { unsigned(a), unsigned(b), unsigned(c) });
                                break;
                            }
                        }
                        tets.push_back(t);
                    } while (std::next_permutation(axes.begin(), axes.end()));
                }
        for (int v = 0; v < count; ++v)
            if (row[v] >= 0) entries.emplace_back(row[v], row[v], mass[v] / (double(TimeStep) * TimeStep));
        fixedCoupling.resize(freeCount, count);
        fixedCoupling.setFromTriplets(coupling.begin(), coupling.end());
        system.Build(freeCount, entries);
        Reset();
    }

    void Jelly::Reset() {
        x           = rest;
        velocity    = Eigen::MatrixXd::Zero(x.rows(), 3);
        volumeRatio = minJacobian = 1;
    }

    void Jelly::Step(double height) {
        const Eigen::MatrixXd old = x;
        const double          h   = TimeStep;
        height                    = std::clamp(height, MinHeight, 1.0);
        Eigen::MatrixXd base(fixedCoupling.rows(), 3);
        for (int i = 0; i < x.rows(); ++i) {
            if (row[i] < 0) {
                x(i, 1) = rest(i, 1) * height;
                continue;
            }
            x.row(i) += h * .85 * velocity.row(i);
            base.row(row[i]) = (mass[i] / (h * h)) * x.row(i);
        }
        base -= fixedCoupling * x;
        for (int pass = 0; pass < Passes; ++pass) {
            Eigen::MatrixXd rhs = base;
            for (const auto & t : tets) {
                Eigen::Matrix<double, 4, 3> X;
                for (int i = 0; i < 4; ++i) X.row(i) = x.row(t.id[i]);
                const Mat3             F = (t.G * X).transpose();
                Eigen::JacobiSVD<Mat3> svd(F, Eigen::ComputeFullU | Eigen::ComputeFullV);
                Mat3                   U = svd.matrixU();
                Vec3                   s = svd.singularValues();
                if ((U * svd.matrixV().transpose()).determinant() < 0) {
                    U.col(2) *= -1;
                    s.z() *= -1;
                }
                const Vec3                        weighted = Vec3::Constant(Shear) + bulk * VolumeStretches(s);
                const Mat3                        target   = U * weighted.asDiagonal() * svd.matrixV().transpose();
                const Eigen::Matrix<double, 4, 3> local    = t.volume * t.G.transpose() * target.transpose();
                for (int i = 0; i < 4; ++i)
                    if (row[t.id[i]] >= 0) rhs.row(row[t.id[i]]) += local.row(i);
            }
            const auto next = system.Solve(rhs);
            for (int i = 0; i < x.rows(); ++i)
                if (row[i] >= 0) x.row(i) = next.row(row[i]);
        }
        velocity     = (x - old) / h;
        double total = 0;
        minJacobian  = std::numeric_limits<double>::infinity();
        for (const auto & t : tets) {
            const double volume = EdgeMatrix(x, t.id).determinant() / 6;
            minJacobian         = std::min(minJacobian, volume / t.volume);
            total += volume;
        }
        volumeRatio = total / restVolume;
    }
} // namespace VCX::Cloth
