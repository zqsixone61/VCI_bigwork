#include "Cloth/SphereContact.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace VCX::Cloth {
    namespace {
        using Vec = glm::dvec3;
        using Face = std::array<Vec, 3>;

        Face RelativeFace(const ClothModel &cloth, std::size_t k, Vec center) {
            const auto &idx = cloth.surface.Indices;
            const auto &x = cloth.physics.Positions;
            return {Vec(x[idx[k]]) - center, Vec(x[idx[k+1]]) - center, Vec(x[idx[k+2]]) - center};
        }

        // Coordinates are relative to the sphere center. Return barycentric weights of its closest point.
        Vec ClosestWeights(const Face &p) {
            const Vec ab = p[1] - p[0], ac = p[2] - p[0], n = glm::cross(ab, ac);
            const double area2 = glm::dot(n, n);
            if (area2 > 1e-24 * glm::dot(ab, ab) * glm::dot(ac, ac)) {
                const double b = glm::dot(glm::cross(-p[0], ac), n) / area2;
                const double c = glm::dot(glm::cross(ab, -p[0]), n) / area2;
                if (b >= 0 && c >= 0 && b+c <= 1) return {1-b-c, b, c};
            }
            // Outside the face, or a collapsed triangle: test the three closed segments.
            Vec best(0);
            double bestSquared = std::numeric_limits<double>::infinity();
            for (int i = 0; i < 3; ++i) {
                const int j = (i+1) % 3;
                const Vec edge = p[j] - p[i];
                const double length2 = glm::dot(edge, edge);
                const double t = length2 > 0 ? std::clamp(-glm::dot(p[i], edge) / length2, 0.0, 1.0) : 0.0;
                const Vec q = p[i] + t*edge;
                const double squared = glm::dot(q, q);
                if (squared < bestSquared) {
                    bestSquared = squared;
                    best = Vec(0);
                    best[i] = 1-t;
                    best[j] = t;
                }
            }
            return best;
        }

        Vec WeightedPoint(const Face &p, Vec w) { return w.x*p[0] + w.y*p[1] + w.z*p[2]; }

        Vec CenterNormal(const Face &p, Vec previousOffset) {
            Vec n = glm::cross(p[1]-p[0], p[2]-p[0]);
            if (glm::length(n) < 1e-14) {
                Vec axis = p[1]-p[0];
                if (glm::length(axis) < 1e-14) axis = p[2]-p[0];
                if (glm::length(axis) < 1e-14)
                    return glm::length(previousOffset) > 1e-14 ? glm::normalize(previousOffset) : Vec(0,1,0);
                axis = glm::normalize(axis);
                n = previousOffset - glm::dot(previousOffset, axis)*axis;
                if (glm::length(n) < 1e-14)
                    n = glm::cross(axis, std::abs(axis.x) < 0.8 ? Vec(1,0,0) : Vec(0,1,0));
            }
            return glm::normalize(glm::dot(n, previousOffset) < 0 ? -n : n);
        }

        bool ProjectFace(ClothModel &cloth, std::size_t k, const std::vector<glm::vec3> &previous,
                         const StaticSphere &sphere, double target) {
            const Vec center(sphere.center);
            const Face p = RelativeFace(cloth, k, center);
            // Reject triangles whose bounding box misses the contact shell.
            const Vec lo = glm::min(p[0], glm::min(p[1], p[2])), hi = glm::max(p[0], glm::max(p[1], p[2]));
            const Vec nearestBox = glm::clamp(Vec(0), lo, hi);
            if (glm::dot(nearestBox, nearestBox) > target*target) return false;
            const Vec w = ClosestWeights(p);
            const Vec q = WeightedPoint(p, w);
            const double distance = glm::length(q);
            if (distance >= target - 1e-7 * sphere.radius) return false;

            const auto *id = cloth.surface.Indices.data() + k;
            auto &s = cloth.physics;
            Vec mobility(0), previousOffset(0), velocity(0);
            for (int i = 0; i < 3; ++i) {
                if (!s.Fixed[id[i]]) mobility[i] = w[i] / cloth.vertexMass[id[i]];
                previousOffset += w[i] * (Vec(previous[id[i]]) - center);
                velocity += w[i] * Vec(s.Velocities[id[i]]);
            }
            const double effectiveInvMass = glm::dot(w, mobility);
            if (effectiveInvMass <= 0) return false;
            const Vec n = distance > 1e-12 ? q/distance : CenterNormal(p, previousOffset);
            const double inward = std::min(0.0, glm::dot(velocity, n));
            for (int i = 0; i < 3; ++i) {
                if (mobility[i] == 0) continue;
                const Vec direction = (mobility[i] / effectiveInvMass) * n;
                s.Positions[id[i]] += glm::vec3((target-distance) * direction);
                s.Velocities[id[i]] -= glm::vec3(inward * direction);
            }
            return true;
        }
    }

    double MinFaceSphereGap(const ClothModel &cloth, const StaticSphere &sphere) {
        double gap = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < cloth.surface.Indices.size(); k += 3) {
            const Face p = RelativeFace(cloth, k, Vec(sphere.center));
            const double distance = glm::length(WeightedPoint(p, ClosestWeights(p)));
            if (!std::isfinite(distance)) return std::numeric_limits<double>::quiet_NaN();
            gap = std::min(gap, distance - sphere.radius);
        }
        return gap;
    }

    int ResolveSphereContact(ClothModel &cloth, const std::vector<glm::vec3> &previous,
                             const StaticSphere &sphere) {
        int hits = ResolveSphereContact(cloth.physics, previous, sphere);
        // The old vertex shell stays in place. Faces need just a small margin for roundoff.
        const double target = sphere.radius * (1.0 + 1e-4);
        for (int pass = 0; pass < 12; ++pass) {
            int corrected = 0;
            for (std::size_t k = 0; k < cloth.surface.Indices.size(); k += 3)
                corrected += ProjectFace(cloth, k, previous, sphere, target);
            hits += corrected;
            if (!corrected) break;
        }
        return hits;
    }
}
