#include <algorithm>
#include <cmath>
#include <iostream>
#include "Cloth/ProjectiveDynamics.h"
#include "Cloth/SphereContact.h"

namespace VCX::Cloth {
    namespace {
        bool CheckInterior(const StaticSphere &unit) {
            // The plane lies at y=0.9. Even the midpoints of all three edges are outside:
            // the circle cut out by the sphere fits entirely inside this equilateral face.
            ClothModel face;
            const float halfWidth = 0.6f * std::sqrt(3.f);
            for (auto p : {glm::vec3(0,.9f,1.2f), glm::vec3(halfWidth,.9f,-.6f), glm::vec3(-halfWidth,.9f,-.6f)})
                face.physics.AddParticle(p, {2,-1,0});
            face.vertexMass = {1,1,1};
            face.surface.Indices = {0,1,2};
            auto &s = face.physics;
            const auto start = s.Positions;
            const double oldGap = MinFaceSphereGap(face, unit);
            const int oldHits = ResolveSphereContact(s, start, unit);
            bool ok = oldHits == 0 && s.Positions == start && std::abs(oldGap + 0.1) < 1e-6;
            for (int i = 0; i < 3; ++i) {
                ok &= glm::length(start[i]) > 1.f;
                ok &= glm::length((start[i] + start[(i+1)%3]) * .5f) > 1.f;
            }
            const int hits = ResolveSphereContact(face, start, unit);
            const double gap = MinFaceSphereGap(face, unit);
            ok &= hits > 0 && gap >= 0 && gap < .0002;
            for (int i = 0; i < 3; ++i) {
                ok &= std::abs(s.Positions[i].y - 1.0001f) < 1e-5f;
                ok &= glm::distance(s.Velocities[i], glm::vec3(2,0,0)) < 1e-5f;
            }
            std::cout << "Interior: vertex_gap=" << glm::length(start[0])-1
                      << " edge_gap=" << glm::length((start[0]+start[1])*.5f)-1
                      << " vertex_only_hits=" << oldHits << " face_gap_before=" << oldGap
                      << " face_gap_after=" << gap << '\n';

            // A pin stays put; unequal masses share the push. The new closest point can migrate.
            s.Positions = start;
            s.Fixed[0] = true;
            face.vertexMass = {1,1,2};
            ResolveSphereContact(face, start, unit);
            ok &= s.Positions[0] == start[0] && s.Positions[1].y > s.Positions[2].y
               && MinFaceSphereGap(face, unit) >= -1e-5;

            // Exercise a closest point on an edge and a collinear (collapsed) face.
            s.Fixed[0] = false;
            for (float thirdZ : {1.5f, 0.f}) {
                s.Positions = {{-2,.96f,0},{2,.96f,0},{3,.96f,thirdZ}};
                const auto before = s.Positions;
                ok &= std::abs(MinFaceSphereGap(face, unit) + .04) < 1e-6;
                ResolveSphereContact(face, before, unit);
                ok &= MinFaceSphereGap(face, unit) >= -1e-5;
            }
            return ok;
        }

        bool CheckDrape() {
            const StaticSphere sphere;
            bool ok = true;
            for (bool faces : {false, true}) {
                auto grid = MakeGrid(10);
                grid.physics.Gravity = 9.8f;
                EdgePD pd;
                pd.Build(grid, 1200, .5);
                double worstGap = 1;
                for (int step = 0; step < 240; ++step) {
                    const float u = std::clamp((step - 90) / 90.f, 0.f, 1.f);
                    const auto target = grid.restPositions[0] + u * glm::vec3(.65f,.4f,.2f);
                    grid.physics.Positions[0] = target;
                    const auto previous = grid.physics.Positions;
                    pd.Step(grid);
                    if (faces) ResolveSphereContact(grid, previous, sphere);
                    else ResolveSphereContact(grid.physics, previous, sphere);
                    const double gap = MinFaceSphereGap(grid, sphere);
                    ok &= std::isfinite(gap) && grid.physics.Positions[0] == target
                       && grid.physics.Positions[10] == grid.restPositions[10];
                    worstGap = std::min(worstGap, gap);
                }
                std::cout << (faces ? "PD with faces" : "PD vertices only")
                          << ": steps=240 min_face_gap=" << worstGap << '\n';
                ok &= pd.Builds() == 1 && (faces ? worstGap >= -1e-5 : worstGap < 0);
            }
            return ok;
        }
    }

    int CheckFaceContact() {
        bool ok = CheckInterior({{0,0,0}, 1.f, 0.f});
        ok &= CheckDrape();
        std::cout << (ok ? "PASS" : "FAIL") << " face contact\n";
        return ok ? 0 : 1;
    }
}
