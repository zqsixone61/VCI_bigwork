#pragma once
#include "Cloth/PDSystem.h"
#include <array>

namespace VCX::Cloth {
    class Jelly {
    public:
        static constexpr int    Cells      = 4;
        static constexpr double MinHeight  = 0.65;
        static constexpr double WeakVolume = 12, StrongVolume = 2400;
        explicit Jelly(double volumeWeight);
        void                          Reset();
        void                          Step(double height);
        double                        VolumeRatio() const { return volumeRatio; }
        double                        MinJacobian() const { return minJacobian; }
        int                           Builds() const { return system.Builds(); }
        const Eigen::MatrixXd &       Positions() const { return x; }
        const std::vector<unsigned> & Surface() const { return surface; }
        static int                    Id(int i, int j, int k) { return (j * (Cells + 1) + k) * (Cells + 1) + i; }

    private:
        struct Tet {
            std::array<int, 4>          id;
            Eigen::Matrix<double, 3, 4> G;
            double                      volume;
        };
        double                      bulk, restVolume = 0, volumeRatio = 1, minJacobian = 1;
        Eigen::MatrixXd             rest, x, velocity;
        Eigen::VectorXd             mass;
        std::vector<int>            row;
        std::vector<Tet>            tets;
        std::vector<unsigned>       surface;
        Eigen::SparseMatrix<double> fixedCoupling;
        PDSystem                    system;
    };
} // namespace VCX::Cloth
