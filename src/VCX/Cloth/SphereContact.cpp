#include "Cloth/SphereContact.h"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace VCX::Cloth {
    Engine::SurfaceMesh MakeSphereMesh(const StaticSphere &sphere) {
        constexpr int rings = 32, slices = 64;
        Engine::SurfaceMesh mesh;
        for (int i = 0; i <= rings; ++i) {
            const float phi = std::numbers::pi_v<float> * i / rings;
            for (int j = 0; j < slices; ++j) {
                const float theta = 2.f * std::numbers::pi_v<float> * j / slices;
                glm::vec3 n(std::sin(phi)*std::cos(theta), std::cos(phi), std::sin(phi)*std::sin(theta));
                mesh.Normals.push_back(n);
                mesh.Positions.push_back(sphere.center + sphere.radius * n);
                if (i == rings) continue;
                unsigned a = i*slices+j, b = i*slices+(j+1)%slices;
                unsigned d = a+slices, c = b+slices;
                if (i > 0) mesh.Indices.insert(mesh.Indices.end(), {a,b,d});
                if (i+1 < rings) mesh.Indices.insert(mesh.Indices.end(), {b,c,d});
            }
        }
        return mesh;
    }

    bool ProjectSphereContact(glm::vec3 previous, glm::vec3 &target,
                              const StaticSphere &sphere, glm::vec3 &contactNormal) {
        const glm::dvec3 center(sphere.center);
        const double radius = double(sphere.radius) + sphere.clearance;
        const glm::dvec3 start = glm::dvec3(previous) - center;
        glm::dvec3 end = glm::dvec3(target) - center;
        const glm::dvec3 delta = end - start;
        const double a = glm::dot(delta, delta), b = glm::dot(start, delta);
        const double c = glm::dot(start, start) - radius*radius;
        glm::dvec3 normal;
        bool hit = false;
        // Allow for float roundoff when the previous position was on the surface.
        if (c >= -1e-6*radius*radius && a > 0.0 && b < 0.0) {
            const double disc = b*b - a*c;
            if (disc > 0.0) {
                const double t = std::max(0.0, c) / (-b + std::sqrt(disc));
                if (t <= 1.0) {
                    normal = glm::normalize(start + t*delta);
                    const glm::dvec3 remaining = (1.0-t)*delta;
                    end = radius*normal + remaining - glm::dot(remaining, normal)*normal;
                    hit = true;
                }
            }
        }
        if (!hit) {
            const double endLength = glm::length(end);
            if (endLength > radius) return false;
            if (endLength > 1e-12) normal = end / endLength;
            else if (glm::length(start) > 1e-12) normal = glm::normalize(start);
            else normal = glm::dvec3(0,1,0);
            end = radius * normal;
        }
        target = glm::vec3(center + end);
        contactNormal = glm::vec3(normal);
        return true;
    }

    int ResolveSphereContact(MassSpringSystem &cloth, const std::vector<glm::vec3> &previous,
                             const StaticSphere &sphere) {
        int contacts = 0;
        for (std::size_t i = 0; i < cloth.Positions.size(); ++i) {
            glm::vec3 n;
            if (cloth.Fixed[i] || !ProjectSphereContact(previous[i], cloth.Positions[i], sphere, n))
                continue;
            auto &velocity = cloth.Velocities[i];
            const float vn = glm::dot(velocity, n);
            if (vn < 0.f) velocity -= vn * n;
            ++contacts;
        }
        return contacts;
    }
}
