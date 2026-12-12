#pragma once
#include <chrono>
#include <Eigen/SparseCholesky>
#include <stdexcept>
#include <vector>

namespace VCX::Cloth {
    // Both membrane and solid PD eliminate prescribed vertices before assembling A.
    class PDSystem {
    public:
        void Build(int size, const std::vector<Eigen::Triplet<double>> & entries) {
            Eigen::SparseMatrix<double> matrix(size, size);
            matrix.setFromTriplets(entries.begin(), entries.end());
            const auto start = std::chrono::steady_clock::now();
            factor.compute(matrix);
            milliseconds = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start)
                               .count();
            if (factor.info() != Eigen::Success) throw std::runtime_error("PD factorization failed");
            ++builds;
        }
        Eigen::MatrixXd Solve(const Eigen::MatrixXd & rhs) const {
            Eigen::MatrixXd x = factor.solve(rhs);
            if (! x.allFinite()) throw std::runtime_error("non-finite PD solution");
            return x;
        }
        int    Builds() const { return builds; }
        double FactorMilliseconds() const { return milliseconds; }

    private:
        Eigen::SimplicialLLT<Eigen::SparseMatrix<double>> factor;
        double                                            milliseconds = 0;
        int                                               builds       = 0;
    };
} // namespace VCX::Cloth
