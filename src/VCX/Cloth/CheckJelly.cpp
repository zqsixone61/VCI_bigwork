#include "Cloth/Jelly.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace VCX::Cloth {
    int CheckJelly() {
        Jelly                 weak(Jelly::WeakVolume), strong(Jelly::StrongVolume);
        const Eigen::MatrixXd rest = weak.Positions();
        bool                  ok   = weak.Surface().size() == 36 * Jelly::Cells * Jelly::Cells;
        double                minJ = 1, height = 1;
        for (double target : { 1., .8, Jelly::MinHeight, 1. }) {
            for (int step = 0; step < 120; ++step) {
                height += std::clamp(target - height, -.015, .015);
                for (auto * block : { &weak, &strong }) {
                    block->Step(height);
                    minJ = std::min(minJ, block->MinJacobian());
                    ok &= block->Positions().allFinite() && std::isfinite(block->VolumeRatio()) && block->MinJacobian() > 0;
                    for (int j : { 0, Jelly::Cells })
                        for (int k = 0; k <= Jelly::Cells; ++k)
                            for (int i = 0; i <= Jelly::Cells; ++i) {
                                const int          v          = Jelly::Id(i, j, k);
                                Eigen::RowVector3d prescribed = rest.row(v);
                                prescribed.y() *= height;
                                ok &= block->Positions().row(v).isApprox(prescribed, 1e-10);
                            }
                }
            }
            auto midWidth = [](const Jelly & b) {
                const int mid = Jelly::Cells / 2;
                return b.Positions()(Jelly::Id(Jelly::Cells, mid, mid), 0) - b.Positions()(Jelly::Id(0, mid, mid), 0);
            };
            std::cout << "height=" << height << " weak V/V0=" << weak.VolumeRatio() << " width=" << midWidth(weak)
                      << " strong V/V0=" << strong.VolumeRatio() << " width=" << midWidth(strong) << '\n';
            if (target < 1) {
                ok &= std::abs(strong.VolumeRatio() - 1) < std::abs(weak.VolumeRatio() - 1)
                    && strong.VolumeRatio() > weak.VolumeRatio() + .08 && midWidth(strong) > midWidth(weak) + .04;
            } else {
                ok &= (weak.Positions() - rest).cwiseAbs().maxCoeff() < .004
                    && (strong.Positions() - rest).cwiseAbs().maxCoeff() < .004;
            }
        }
        weak.Reset();
        strong.Reset();
        ok &= weak.Builds() == 1 && strong.Builds() == 1 && weak.VolumeRatio() == 1 && strong.VolumeRatio() == 1;
        std::cout << (ok ? "PASS" : "FAIL") << " jelly | min det(F)=" << minJ << '\n';
        return ok ? 0 : 1;
    }
} // namespace VCX::Cloth
