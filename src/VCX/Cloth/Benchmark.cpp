#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "Cloth/ProjectiveDynamics.h"
#include "Cloth/ClothExperiment.h"
#include "Cloth/SphereContact.h"

namespace VCX::Cloth {
    namespace {
        using Clock = std::chrono::steady_clock;
        using Milliseconds = std::chrono::duration<double, std::milli>;
        constexpr int Steps = ExperimentSteps;
        constexpr int ReferenceIterations = 40;
        constexpr std::array Iterations{1, 5, 10};

        struct Run {
            double msPerStep;
            std::vector<glm::vec3> finalPositions;
        };

        Run Simulate(const ClothModel &initial, const EdgePD &pd, unsigned cells, int iterations) {
            auto grid = initial;
            auto &s = grid.physics;
            const StaticSphere sphere;
            std::vector<glm::vec3> previous(s.Positions.size());
            Clock::duration elapsed{};
            int contactSteps = 0;
            for (int step = 1; step <= Steps; ++step) {
                // Let the cloth land, then lift and pull the first corner on a repeatable path.
                const auto target = ExperimentPin(grid.restPositions[0], step);
                s.Positions[0] = target;
                const auto start = Clock::now();
                previous = s.Positions;
                pd.Step(grid, iterations);
                const int contacts = ResolveSphereContact(grid, previous, sphere);
                elapsed += Clock::now() - start;

                contactSteps += contacts > 0;
                const double faceGap = MinFaceSphereGap(grid, sphere);
                if (!std::isfinite(faceGap) || faceGap < -1e-5)
                    throw std::runtime_error("triangle penetrated sphere");
                if (s.Positions[0] != target || s.Positions[cells] != grid.restPositions[cells])
                    throw std::runtime_error("pin moved off target");
                for (const auto &p : s.Positions) {
                    const float gap = glm::distance(p, sphere.center) - sphere.radius - sphere.clearance;
                    if (!std::isfinite(gap) || gap < -1e-5f)
                        throw std::runtime_error("non-finite position or sphere penetration");
                }
            }
            if (contactSteps == 0) throw std::runtime_error("cloth never reached sphere");
            return {Milliseconds(elapsed).count() / Steps, std::move(s.Positions)};
        }

        struct Error { double rms, maximum; };
        Error FinalError(const Run &run, const Run &reference, const std::vector<int> &fixed) {
            double sumSquared = 0.0, maximum = 0.0;
            std::size_t count = 0;
            for (std::size_t i = 0; i < fixed.size(); ++i) {
                if (fixed[i]) continue;
                const auto delta = glm::dvec3(run.finalPositions[i]) - glm::dvec3(reference.finalPositions[i]);
                const double squared = glm::dot(delta, delta);
                sumSquared += squared;
                maximum = std::max(maximum, squared);
                ++count;
            }
            return {std::sqrt(sumSquared / count), std::sqrt(maximum)};
        }

        void BenchmarkGrid(unsigned cells) {
            auto grid = MakeGrid(cells);
            grid.physics.Gravity = 9.8f;
            EdgePD pd;
            const auto start = Clock::now();
            pd.Build(grid, 1200.0, 0.5);
            const double buildMs = Milliseconds(Clock::now() - start).count();
            std::cout << "\ngrid=" << cells << 'x' << cells << " cells, vertices=" << grid.restPositions.size()
                      << ", faces=" << grid.restTriangles.size() << ", build_ms=" << buildMs
                      << ", factor_ms=" << pd.FactorMilliseconds() << std::endl;
            const auto reference = Simulate(grid, pd, cells, ReferenceIterations);
            std::array<std::array<double, 3>, Iterations.size()> timings{};
            std::array<Error, Iterations.size()> errors{};
            // Rotate the run order across repeats. Each run starts from the same flat cloth.
            for (std::size_t repeat = 0; repeat < timings[0].size(); ++repeat) {
                for (std::size_t offset = 0; offset < Iterations.size(); ++offset) {
                    const auto i = (repeat + offset) % Iterations.size();
                    const auto run = Simulate(grid, pd, cells, Iterations[i]);
                    timings[i][repeat] = run.msPerStep;
                    errors[i] = FinalError(run, reference, grid.physics.Fixed);
                }
            }
            if (pd.Builds() != 1) throw std::runtime_error("unexpected matrix rebuild");
            std::cout << "  iterations   ms/step     final_RMS     final_max\n";
            for (std::size_t i = 0; i < Iterations.size(); ++i) {
                auto &samples = timings[i];
                std::sort(samples.begin(), samples.end());
                std::cout << std::setw(12) << Iterations[i] << std::setw(10) << samples[1]
                          << std::setw(14) << std::setprecision(6) << errors[i].rms
                          << std::setw(14) << errors[i].maximum << std::setprecision(3) << '\n';
            }
        }
    }

    int RunBenchmark() {
        std::cout << std::fixed << std::setprecision(3)
                  << "CPU PD + sphere contact | 60 steps at 1/60 s | median of 3 run means\n"
                  << "Same-grid reference: 40 iterations/step | final free-vertex errors in world units\n";
        try {
            for (const unsigned cells : {10u, 16u, 24u}) BenchmarkGrid(cells);
        } catch (const std::exception &e) {
            std::cerr << "FAIL bench: " << e.what() << '\n';
            return 1;
        }
        std::cout << "PASS bench\n";
        return 0;
    }
}
