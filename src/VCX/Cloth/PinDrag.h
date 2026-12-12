#pragma once

#include <optional>
#include "Cloth/SphereContact.h"
#include "Engine/Camera.hpp"

namespace VCX::Cloth {
    // x,y are image-local pixels (origin at top left), z is OpenGL NDC depth.
    struct PinView {
        glm::dvec2 size{1.0};
        glm::dmat4 viewProjection{1.0}, inverseViewProjection{1.0};

        void Set(const Engine::Camera &camera, glm::dvec2 imageSize);
        std::optional<glm::dvec3> Project(glm::vec3 world) const;
        glm::dvec3 Unproject(glm::dvec2 pixel, double depth) const;
    };

    struct PinDrag {
        static constexpr double HitRadius = 11.0;
        int selected = -1;
        int Pick(const MassSpringSystem &cloth, const PinView &view, glm::dvec2 pixel) const;
        bool Begin(const MassSpringSystem &cloth, const PinView &view, glm::dvec2 pixel);
        void Move(MassSpringSystem &cloth, const PinView &view, glm::dvec2 pixel,
                  const StaticSphere *sphere) const;
        void End() { selected = -1; }
    private:
        double depth = 0.0;
        glm::dvec2 grabOffset{0.0};
    };
}
