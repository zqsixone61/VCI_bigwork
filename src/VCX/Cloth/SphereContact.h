#pragma once
#include "Cloth/ClothModel.h"

namespace VCX::Cloth {
    struct StaticSphere {
        glm::vec3 center{0.f, 0.10f, 0.f};
        float radius = 0.55f;
        // Gives the flat triangles between sampled vertices clearance over the visible sphere.
        float clearance = 0.022f;
    };

    Engine::SurfaceMesh MakeSphereMesh(const StaticSphere &sphere);
    bool ProjectSphereContact(glm::vec3 previous, glm::vec3 &target,
                              const StaticSphere &sphere, glm::vec3 &normal);
    int ResolveSphereContact(MassSpringSystem &cloth, const std::vector<glm::vec3> &previous,
                             const StaticSphere &sphere);
    int ResolveSphereContact(ClothModel &cloth, const std::vector<glm::vec3> &previous,
                             const StaticSphere &sphere);
    double MinFaceSphereGap(const ClothModel &cloth, const StaticSphere &sphere);
}
