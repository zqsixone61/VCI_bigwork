#include <algorithm>
#include <cmath>
#include <iostream>
#include <string_view>
#include "Assets/bundled.h"
#include "Cloth/App.h"
#include "Cloth/ClothExperiment.h"
#include "Cloth/ProjectiveDynamics.h"

namespace VCX::Cloth { bool CheckDragUI(bool checkMap); }
namespace VCX::Cloth { int RunBenchmark(); }
namespace VCX::Cloth { int CheckJelly(); }
namespace VCX::Cloth { bool CheckJellyUI(); }
namespace VCX::Cloth { int CheckFaceContact(); }

namespace {
    bool CheckStretchValues() {
        using namespace VCX::Cloth;
        auto grid = MakeGrid(10);
        StretchMap map;
        auto uniform = [&](double expected) {
            UpdateSurface(grid);
            map.Update(grid);
            return std::all_of(map.tension.begin(), map.tension.end(), [&](double e) {
                return std::abs(e - expected) < 2e-6;
            });
        };
        SetFoldedPose(grid);
        bool ok = uniform(0.0);
        for (auto &p : grid.physics.Positions) p *= 0.8f;
        ok &= uniform(0.0);
        grid.physics.Positions = grid.restPositions;
        for (auto &p : grid.physics.Positions) p.x *= 1.2f;
        ok &= uniform(0.20);
        grid.physics.Positions = grid.restPositions;
        grid.physics.Positions[0].y += 0.4f;
        UpdateSurface(grid);
        map.Update(grid);
        for (std::size_t t = 0; t < map.tension.size(); ++t) {
            const auto start = grid.surface.Indices.begin() + 3*t;
            const bool atPin = std::find(start, start + 3, 0u) != start + 3;
            ok &= atPin ? map.tension[t] > 0.1 : map.tension[t] < 2e-6;
            for (int k = 0; k < 3; ++k)
                ok &= map.colors[3*t+k] == StretchMap::Color(map.tension[t] / map.scale)
                   && map.positions[3*t+k] == grid.physics.Positions[start[k]];
        }
        std::cout << (ok ? "PASS" : "FAIL") << " stretch values (fold, compression, 20% stretch, local pull)\n";
        return ok;
    }

    int CheckBend() {
        using namespace VCX::Cloth;
        auto grid = MakeGrid(10);
        const double flat = UnitBendEnergy(grid);
        for (auto &p : grid.physics.Positions) p = glm::vec3(2 - p.y, 3 + p.x, p.z - 1);
        const double rigid = UnitBendEnergy(grid);

        SetFoldedPose(grid);
        grid.physics.Gravity = 0.f;
        const double folded = UnitBendEnergy(grid);
        auto oneStep = [&](double stiffness) {
            auto copy = grid;
            EdgePD pd;
            pd.Build(copy, 1200.0, stiffness);
            pd.Step(copy);
            return UnitBendEnergy(copy);
        };
        const double off = oneStep(0), soft = oneStep(0.5), stiff = oneStep(5.0);

        // 2x2 cells: one interior ring, eight incident triangles give center area 4/3.
        // Pin every neighbor, translate the whole mesh, and lift the center.
        auto small = MakeGrid(2);
        auto &s = small.physics;
        std::fill(s.Fixed.begin(), s.Fixed.end(), true);
        s.Fixed[4] = false;
        s.Gravity = 0.f;
        s.Stiffness = 0.f;
        EdgePD pinned;
        pinned.Build(small, 0.0, 225.0);
        for (auto &p : s.Positions) p += glm::vec3(2, 3, -1);
        s.Positions[4].y += 0.5f;
        const auto start = s.Positions;
        pinned.Step(small, 1);
        const auto center = s.Positions[4];
        bool ok = grid.bendOperator.rows() == 81 && flat < 1e-10 && rigid < 1e-9
               && std::abs(folded - 8.75) < 1e-4 && std::abs(off - folded) < 1e-4
               && soft < off && stiff < soft
               && glm::length(center - glm::vec3(2, 4.32f, -1)) < 1e-5f;
        for (std::size_t i = 0; i < start.size(); ++i)
            if (s.Fixed[i]) ok = ok && s.Positions[i] == start[i];
        std::cout << (ok ? "PASS" : "FAIL") << " bend | rings=" << grid.bendOperator.rows()
                  << " flat=" << flat << " rigid=" << rigid << " folded=" << folded
                  << " off=" << off << " soft=" << soft << " stiff=" << stiff
                  << " pinned_test_y=" << center.y << '\n';
        return ok ? 0 : 1;
    }

    int CheckContact() {
        using namespace VCX::Cloth;
        const StaticSphere unit{{0,0,0}, 1.f, 0.f};
        MassSpringSystem particles;
        particles.AddParticle({0.5f,0,0}, {-2,3,0});  // penetrate with tangential motion
        particles.AddParticle({2,0,0}, {1,2,3});      // clear path
        particles.AddParticle({0.5f,0,0}, {-2,3,0});  // pinned
        particles.Fixed[2] = true;
        particles.AddParticle({0.5f,0,0}, {2,3,0});   // already moving out
        particles.AddParticle({0,0,0});                // singular center
        particles.AddParticle({-2,0,0}, {-4,0,0});    // crosses the entire sphere
        auto previous = particles.Positions;
        previous.back() = {2,0,0};
        const int hits = ResolveSphereContact(particles, previous, unit);
        const auto &p = particles.Positions, &v = particles.Velocities;
        bool ok = hits == 4 && p[0] == glm::vec3(1,0,0) && v[0] == glm::vec3(0,3,0)
               && p[1] == previous[1] && v[1] == glm::vec3(1,2,3)
               && p[2] == previous[2] && v[2] == glm::vec3(-2,3,0)
               && p[3] == glm::vec3(1,0,0) && v[3] == glm::vec3(2,3,0)
               && p[4] == glm::vec3(0,1,0)
               && p[5] == glm::vec3(1,0,0) && v[5] == glm::vec3(0);
        const StaticSphere sphere;
        for (bool usePD : {true, false}) {
            auto grid = MakeGrid(10);
            EdgePD pd;
            if (usePD) pd.Build(grid, 1200.0, 0.5);
            int contactSteps = 0;
            float minGap = 1.f;
            for (int step = 0; step < 240; ++step) {
                const auto before = grid.physics.Positions;
                if (usePD) pd.Step(grid);
                else AdvanceMassSpringSystem(grid.physics, TimeStep);
                if (ResolveSphereContact(grid, before, sphere) > 0) ++contactSteps;
                const double faceGap = MinFaceSphereGap(grid, sphere);
                ok = ok && std::isfinite(faceGap) && faceGap >= -1e-5;
                for (const auto &q : grid.physics.Positions) {
                    const float gap = glm::length(q - sphere.center) - sphere.radius - sphere.clearance;
                    ok = ok && std::isfinite(gap) && gap >= -1e-5f;
                    minGap = std::min(minGap, gap);
                }
                ok = ok && grid.physics.Positions[0] == grid.restPositions[0]
                        && grid.physics.Positions[10] == grid.restPositions[10];
            }
            ok = ok && contactSteps > 0;
            std::cout << (usePD ? "PD" : "Mass-Spring") << " contact steps=" << contactSteps
                      << "/240 min_gap=" << minGap << '\n';
        }
        std::cout << (ok ? "PASS" : "FAIL") << " contact\n";
        return ok ? 0 : 1;
    }

    int CheckDrag() {
        using namespace VCX::Cloth;
        VCX::Engine::Camera camera{.Eye = {3.f, 2.3f, 3.f}, .Target = {0.f, 0.4f, 0.f}};
        PinView view;
        view.Set(camera, {900, 570});
        PinDrag drag;
        const StaticSphere sphere;
        bool ok = true;
        for (int pin : {0, 10}) {
            auto grid = MakeGrid(10);
            auto &s = grid.physics;
            EdgePD pd;
            pd.Build(grid, 1200.0, 0.5);
            auto step = [&]() {
                const auto before = s.Positions;
                pd.Step(grid);
                return ResolveSphereContact(grid, before, sphere);
            };
            for (int i = 0; i < 180; ++i) step();
            auto const start = s.Positions;
            const auto projected = view.Project(start[pin]);
            if (!projected) return 1;
            const glm::dvec2 grab = glm::dvec2(*projected) + glm::dvec2(4, -3);
            ok &= !drag.Begin(s, view, {5, 5});
            ok &= drag.Begin(s, view, grab) && drag.selected == pin;
            drag.Move(s, view, grab, &sphere);
            ok &= glm::length(s.Positions[pin] - start[pin]) < 1e-5f;

            const glm::dvec2 pull(pin == 0 ? -100 : 100, -65);
            int contactSteps = 0;
            float minGap = 10.f;
            for (int i = 1; i <= 90; ++i) {
                drag.Move(s, view, grab + (double(i) / 90.0) * pull, &sphere);
                if (step() > 0) ++contactSteps;
                const double faceGap = MinFaceSphereGap(grid, sphere);
                ok &= std::isfinite(faceGap) && faceGap >= -1e-5;
                for (auto p : s.Positions) {
                    const float gap = glm::distance(p, sphere.center) - sphere.radius - sphere.clearance;
                    ok &= std::isfinite(gap) && gap > -1e-5f;
                    minGap = std::min(minGap, gap);
                }
            }
            const auto moved = view.Project(s.Positions[pin]);
            const double pixelError = moved
                ? glm::length(glm::dvec2(*moved) - glm::dvec2(*projected) - pull) : 1e9;
            const auto held = s.Positions[pin];
            drag.End();
            drag.Move(s, view, grab, &sphere);
            for (int i = 0; i < 30; ++i) step();
            const float neighborMotion = glm::distance(s.Positions[pin + 11], start[pin + 11]);
            ok &= pixelError < 0.01 && held.y > start[pin].y && s.Positions[pin] == held
               && s.Positions[10 - pin] == start[10 - pin] && neighborMotion > 0.05f
               && contactSteps > 0 && pd.Builds() == 1;
            std::cout << "pin=" << pin << " cursor_error_px=" << pixelError
                      << " neighbor_motion=" << neighborMotion << " contact_steps=" << contactSteps
                      << "/90 min_gap=" << minGap << " builds=" << pd.Builds() << '\n';
        }
        // Known screen axes and depth: the center ray hits the sphere center in the drag plane.
        camera.Eye = {0, 0.1f, 4};
        camera.Target = sphere.center;
        camera.Fovy = 90.f;
        view.Set(camera, {800, 400});
        MassSpringSystem sample;
        sample.AddParticle({-1, 0.1f, 0});
        sample.Fixed[0] = true;
        ok &= drag.Begin(sample, view, {350, 200});
        drag.Move(sample, view, {400, 200}, &sphere);
        ok &= glm::distance(sample.Positions[0], sphere.center - glm::vec3(sphere.radius + sphere.clearance, 0, 0)) < 1e-5f;
        drag.Move(sample, view, {450, 150}, nullptr);
        ok &= glm::distance(sample.Positions[0], glm::vec3(1, 1.1f, 0)) < 1e-5f;
        std::cout << (ok ? "PASS" : "FAIL") << " drag\n";
        return ok ? 0 : 1;
    }

    int CheckCorners() {
        using namespace VCX::Cloth;
        bool ok = true;
        double maxMirrorError = 0.0;
        for (bool folded : {false, true}) {
            auto grid = MakeGrid(10);
            if (folded) SetFoldedPose(grid);
            const auto &idx = grid.surface.Indices;
            for (unsigned corner : {0u, 10u, 110u, 120u})
                ok = ok && std::count(idx.begin(), idx.end(), corner) == 2;
            EdgePD pd;
            pd.Build(grid, 1200.0, 0.5);
            for (int n = 0; n < 600; ++n) {
                pd.Step(grid);
                const auto &p = grid.physics.Positions;
                // Both free corner cells, with z reflected across the midline.
                for (unsigned i : {9u, 10u})
                    for (unsigned j : {0u, 1u}) {
                        auto reflected = p[11*i + 10 - j];
                        reflected.z = -reflected.z;
                        const double error = glm::length(p[11*i + j] - reflected);
                        ok = ok && error < 1e-3;
                        maxMirrorError = std::max(maxMirrorError, error);
                    }
            }
        }
        std::cout << (ok ? "PASS" : "FAIL") << " corners | steps_per_pose=600"
                  << " max_mirror_error=" << maxMirrorError << '\n';
        return ok ? 0 : 1;
    }

    int CheckStrain() {
        using namespace VCX::Cloth;
        auto grid = MakeGrid(10);
        const int t = 1;
        const GradMap G = MakeGradMap(grid.restTriangles[t].invDm);
        auto sample = [&](double sx, double sz) -> Gradient {
            Eigen::Matrix3d X;
            for (int i = 0; i < 3; ++i) {
                const auto q = grid.restPositions[grid.surface.Indices[3*t+i]];
                X.row(i) << 2.0, 3.0 + sx*q.x, -1.0 + sz*q.z;
            }
            return (G * X).transpose();
        };
        Eigen::Vector2d rigid, stretched, mixed;
        const Gradient F0 = sample(1.0, 1.0);
        const Gradient P0 = ProjectStrain(F0, &rigid);
        const Gradient P1 = ProjectStrain(sample(1.2, 1.0), &stretched);
        const Gradient P2 = ProjectStrain(sample(1.2, 0.8), &mixed);
        bool ok = rigid.isApprox(Eigen::Vector2d(1,1), 1e-5)
               && stretched.isApprox(Eigen::Vector2d(1.2,1), 1e-5)
               && mixed.isApprox(Eigen::Vector2d(1.2,0.8), 1e-5)
               && P0.isApprox(F0, 1e-5)
               && P1.isApprox(sample(1.1,1.0), 1e-5)
               && P2.isApprox(sample(1.1,0.9), 1e-5);

        ClothModel one;
        auto &s = one.physics;
        s.AddParticle({2,3,-1}); s.AddParticle({3,3,-1}); s.AddParticle({2,3,0});
        s.Fixed = {true, false, true};
        s.Gravity = 0; s.Stiffness = 0;
        one.restPositions = s.Positions;
        one.surface.Indices = {0,1,2};
        one.restTriangles.push_back({glm::mat2(1.f), 0.5f});
        one.vertexMass.assign(3, 1.f / 6.f);
        s.Positions[1].x = 3.3f;
        EdgePD pd;
        pd.Build(one, 1200.0);
        pd.Step(one, 1);
        const double inertia = one.vertexMass[1] / (double(TimeStep) * TimeStep);
        const double expected = (inertia * 3.3 + 600 * 3.1) / (inertia + 600);
        ok = ok && std::abs(s.Positions[1].x - expected) < 1e-5
                && s.Positions[0] == one.restPositions[0]
                && s.Positions[2] == one.restPositions[2];
        std::cout << (ok ? "PASS" : "FAIL") << " strain | rigid=" << rigid.transpose()
                  << " stretched=" << stretched.transpose() << " free_x="
                  << s.Positions[1].x << " expected=" << expected << '\n';
        return ok ? 0 : 1;
    }

    int CheckPD() {
        using namespace VCX::Cloth;
        auto grid = MakeGrid(10);
        EdgePD pd;
        pd.Build(grid);
        auto &s = grid.physics;
        const auto rest = grid.restPositions;

        // A. 零重力、初速度为零：初始平布应保持静止。
        s.Gravity = 0.f;
        for (int n = 0; n < 30; ++n) pd.Step(grid);

        bool ok = pd.EdgeCount() == 320;
        for (std::size_t i = 0; i < rest.size(); ++i)
            ok = ok && glm::length(s.Positions[i] - rest[i]) < 1e-5f;

        // B. 向外拉自由角后松手：约束应把它往回拉。
        s.Positions.back().x += 0.2f;
        pd.Step(grid);
        ok = ok && s.Positions.back().x < rest.back().x + 0.2f;

        // C. 回到平布再加重力：自由角下降，固定角保持原位。
        s.Positions = rest;
        std::fill(s.Velocities.begin(), s.Velocities.end(), glm::vec3(0));
        s.Gravity = 0.3f;
        for (int n = 0; n < 60; ++n) pd.Step(grid);

        const float drop = rest.back().y - s.Positions.back().y;
        ok = ok && drop > 0 && s.Positions[0] == rest[0]
                && s.Positions[10] == rest[10] && pd.Builds() == 1;

        std::cout << (ok ? "PASS" : "FAIL") << " pd | edges=" << pd.EdgeCount()
                  << " builds=" << pd.Builds() << " drop=" << drop << '\n';
        return ok ? 0 : 1;
    }
    int CheckRest() {
        using namespace VCX::Cloth;
        auto grid = MakeGrid(10);
        const auto initial = grid.physics.Positions;
        const auto &idx = grid.surface.Indices;
        bool ok = grid.restPositions == initial
               && grid.vertexMass.size() == initial.size()
               && grid.restTriangles.size() * 3 == idx.size();

        double totalArea = 0.0;
        double totalMass = 0.0;
        for (std::size_t t = 0; t < grid.restTriangles.size() && ok; ++t) {
            const auto &tri = grid.restTriangles[t];
            const auto ab = initial[idx[3*t + 1]] - initial[idx[3*t]];
            const auto ac = initial[idx[3*t + 2]] - initial[idx[3*t]];

            const auto u = tri.invDm * glm::vec2{ab.x, ab.z};
            const auto v = tri.invDm * glm::vec2{ac.x, ac.z};
            ok = std::abs(tri.area - 0.02f) < 1e-6f
              && glm::length(u - glm::vec2{1, 0}) < 1e-5f
              && glm::length(v - glm::vec2{0, 1}) < 1e-5f;
            totalArea += tri.area;
        }

        for (float m : grid.vertexMass) {
            ok = ok && m > 0.f;
            totalMass += m;
        }

        AdvanceMassSpringSystem(grid.physics, TimeStep);
        UpdateSurface(grid);
        ok = ok && std::abs(totalArea - 4.0) < 1e-5
                && std::abs(totalMass - 4.0) < 1e-5
                && grid.physics.Positions.back().y < initial.back().y
                && grid.restPositions == initial;

        std::cout << (ok ? "PASS" : "FAIL") << " rest | triangles="
                  << grid.restTriangles.size() << " area=" << totalArea
                  << " mass=" << totalMass << '\n';
        return ok ? 0 : 1;
    }
    int CheckBaseline() {
        using namespace VCX::Cloth;
        auto grid = MakeGrid(10);
        auto const initial = grid.physics.Positions;
        for (int step = 0; step < 60; ++step) AdvanceMassSpringSystem(grid.physics, TimeStep);
        UpdateSurface(grid);
        auto const &p = grid.surface.Positions;
        auto finite = [](glm::vec3 const &v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        };
        bool ok = p.size() == 121 && grid.surface.Indices.size() == 600 && grid.boundaryVertices == 40
            && std::all_of(p.begin(), p.end(), finite)
            && std::all_of(grid.surface.Normals.begin(), grid.surface.Normals.end(), finite)
            && p[0] == initial[0] && p[10] == initial[10] && p.back().y < initial.back().y;
        std::cout << (ok ? "PASS" : "FAIL") << " baseline | vertices=" << p.size()
                  << " triangles=" << grid.surface.Indices.size() / 3
                  << " boundary=" << grid.boundaryVertices << " free_corner_drop=" << initial.back().y - p.back().y << '\n';
        return ok ? 0 : 1;
    }
}

int main(int argc, char **argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--compare-constraints") return VCX::Cloth::CompareConstraints();
    if (argc == 2 && std::string_view(argv[1]) == "--check-jelly") return VCX::Cloth::CheckJelly();
    if (argc == 2 && std::string_view(argv[1]) == "--check-face-contact") return VCX::Cloth::CheckFaceContact();
    if (argc == 2 && std::string_view(argv[1]) == "--bench") return VCX::Cloth::RunBenchmark();
    if (argc == 2 && std::string_view(argv[1]) == "--check-drag") return CheckDrag();
    if (argc == 2 && std::string_view(argv[1]) == "--check-contact") return CheckContact();
    if (argc == 2 && std::string_view(argv[1]) == "--check-corners") return CheckCorners();
    if (argc == 2 && std::string_view(argv[1]) == "--check-bend") return CheckBend();
    if (argc == 2 && std::string_view(argv[1]) == "--check-strain") return CheckStrain();
    if (argc == 2 && std::string_view(argv[1]) == "--check-pd") return CheckPD();
    if (argc == 2 && std::string_view(argv[1]) == "--check-rest") return CheckRest();
    if (argc == 2 && std::string_view(argv[1]) == "--check") return CheckBaseline();
    using namespace VCX;
    Engine::AppContextOptions options {
        .Title = "VCI Cloth | Projective Dynamics and Mass-Spring",
        .WindowSize = {1024, 768}, .FontSize = 16,
        .IconFileNames = Assets::DefaultIcons, .FontFileNames = Assets::DefaultFonts,
    };
    const bool checkMap = argc == 2 && std::string_view(argv[1]) == "--check-strain-map";
    if (argc == 2 && std::string_view(argv[1]) == "--check-jelly-ui") {
        Engine::Internal::RunApp_Init(options);
        const bool ok = Cloth::CheckJellyUI();
        Engine::Internal::RunApp_Shutdown();
        std::cout << (ok ? "PASS" : "FAIL") << " jelly UI\n";
        return ok ? 0 : 1;
    }
    if (checkMap || (argc == 2 && std::string_view(argv[1]) == "--check-drag-ui")) {
        if (checkMap && !CheckStretchValues()) return 1;
        Engine::Internal::RunApp_Init(options);
        const bool ok = Cloth::CheckDragUI(checkMap);
        Engine::Internal::RunApp_Shutdown();
        std::cout << (ok ? "PASS" : "FAIL") << (checkMap ? " strain map\n" : " drag UI\n");
        return ok ? 0 : 1;
    }
    if (argc == 2 && std::string_view(argv[1]) == "--check-render") {
        Engine::Internal::RunApp_Init(options);
        bool ok = false;
        {
            Cloth::ClothScene scene;
            auto result = scene.OnRender({256, 256});
            auto texture = result.Image.Use();
            std::vector<unsigned char> pixels(256 * 256 * 4);
            glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
            unsigned covered = 0, spherePixels = 0;
            for (std::size_t i = 0; i < pixels.size(); i += 4) {
                if (pixels[i] > 25 && pixels[i] > 2 * pixels[i+2]) ++spherePixels;
                if (pixels[i + 1] > 20 && pixels[i + 2] > pixels[i]) ++covered;
            }
            ok = covered > 50 && spherePixels > 50 && covered + spherePixels < 256 * 256;
            std::cout << (ok ? "PASS" : "FAIL") << " render | cloth pixels=" << covered << " sphere pixels=" << spherePixels << '\n';
        }
        Engine::Internal::RunApp_Shutdown();
        return ok ? 0 : 1;
    }
    if (argc != 1) {
        std::cerr << "Usage: cloth [--compare-constraints | --check-jelly | --check-jelly-ui | --bench | --check | --check-rest | --check-pd | --check-strain | --check-bend | --check-corners | --check-contact | --check-face-contact | --check-drag | --check-drag-ui | --check-strain-map | --check-render]\n";
        return 2;
    }
    return Engine::RunApp<Cloth::App>(options);
}
