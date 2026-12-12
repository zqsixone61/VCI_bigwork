#include "Cloth/ClothExperiment.h"
#include "Cloth/ProjectiveDynamics.h"
#include "Cloth/SphereContact.h"
#include "Cloth/StretchMap.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace VCX::Cloth {
    glm::vec3 ExperimentPin(glm::vec3 rest, int step) {
        constexpr int half = ExperimentSteps / 2;
        const float u = std::clamp(float(step - half) / half, 0.f, 1.f);
        return rest + (u*u*(3.f - 2.f*u)) * glm::vec3(.48f, .40f, .20f);
    }

    double UnitBendEnergy(const ClothModel &grid) {
        const auto &positions = grid.physics.Positions;
        Eigen::MatrixXd x(positions.size(), 3);
        for (std::size_t v = 0; v < positions.size(); ++v)
            x.row(v) << positions[v].x, positions[v].y, positions[v].z;
        return 0.5 * (grid.bendOperator * x).squaredNorm();
    }

    namespace {
        struct Variant { const char *label; double strain, bend; };

        void Measure(const ClothModel &initial, const Variant &variant) {
            auto grid = initial;
            auto &s = grid.physics;
            EdgePD pd;
            pd.Build(grid, variant.strain, variant.bend);
            const StaticSphere sphere;
            StretchMap map;
            double sumPeak = 0, maxPeak = 0, sumBend = 0;
            int pullSteps = 0, contactSteps = 0;
            for (int step = 1; step <= ExperimentSteps; ++step) {
                const auto before = s.Positions;
                const auto pin = ExperimentPin(initial.restPositions[0], step);
                s.Positions[0] = pin;
                pd.Step(grid, 5);
                contactSteps += ResolveSphereContact(grid, before, sphere) > 0;
                const double gap = MinFaceSphereGap(grid, sphere);
                if (!std::isfinite(gap) || gap < -1e-5 || s.Positions[0] != pin ||
                    s.Positions[10] != initial.restPositions[10])
                    throw std::runtime_error("invalid contact or pin trajectory");
                if (step <= ExperimentSteps/2) continue;
                UpdateSurface(grid);
                map.Update(grid);
                const double bending = UnitBendEnergy(grid);
                if (!std::isfinite(map.peak) || !std::isfinite(bending))
                    throw std::runtime_error("non-finite metric");
                sumPeak += map.peak;
                maxPeak = std::max(maxPeak, map.peak);
                sumBend += bending;
                ++pullSteps;
            }
            if (contactSteps == 0 || pd.Builds() != 1)
                throw std::runtime_error("missing sphere contact or unexpected matrix rebuild");
            std::cout << std::left << std::setw(20) << variant.label << std::right
                      << std::setw(9) << variant.strain << std::setw(9) << variant.bend
                      << std::setw(16) << 100*sumPeak/pullSteps << std::setw(16) << 100*maxPeak
                      << std::setw(15) << sumBend/pullSteps << '\n';
        }
    }

    int CompareConstraints() {
        const Variant variants[] = {
            {"edges", 0, 0}, {"edges+strain", 1200, 0},
            {"edges+bend", 0, .5}, {"edges+strain+bend", 1200, .5}
        };
        auto initial = MakeGrid(10);
        initial.physics.Gravity = 9.8f;
        std::cout << "10x10 cells | edge stiffness 100 | PD 5 iterations | dt=1/60 s | gravity 9.8\n"
                  << "Steps 1-30: drop onto sphere; 31-60: identical smooth corner pull (+.48,+.40,+.20).\n"
                  << "Metrics over steps 31-60, peak = maximum tensile stretch over faces.\n"
                  << "variant                strain     bend     mean_peak_%      max_peak_%      mean_bend\n"
                  << std::fixed << std::setprecision(3);
        for (const auto &variant : variants) {
            try {
                Measure(initial, variant);
            } catch (const std::exception &e) {
                std::cerr << "FAIL comparison (" << variant.label << "): " << e.what() << '\n';
                return 1;
            }
        }
        std::cout << "PASS constraint comparison\n";
        return 0;
    }
}
