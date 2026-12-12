#include "Cloth/PinDrag.h"

namespace VCX::Cloth {
    void PinView::Set(const Engine::Camera &camera, glm::dvec2 imageSize) {
        size = imageSize;
        viewProjection = camera.GetTransformationMatrix(float(size.x / size.y));
        inverseViewProjection = glm::inverse(viewProjection);
    }

    std::optional<glm::dvec3> PinView::Project(glm::vec3 world) const {
        const auto clip = viewProjection * glm::dvec4(world, 1.0);
        if (clip.w <= 0.0) return {};
        const auto ndc = glm::dvec3(clip) / clip.w;
        if (glm::any(glm::greaterThan(glm::abs(ndc), glm::dvec3(1.0)))) return {};
        return glm::dvec3((ndc.x + 1.0) * size.x / 2.0,
                          (1.0 - ndc.y) * size.y / 2.0, ndc.z);
    }

    glm::dvec3 PinView::Unproject(glm::dvec2 pixel, double depth) const {
        const auto h = inverseViewProjection * glm::dvec4(
            2.0 * pixel.x / size.x - 1.0, 1.0 - 2.0 * pixel.y / size.y, depth, 1.0);
        return glm::dvec3(h) / h.w;
    }

    int PinDrag::Pick(const MassSpringSystem &cloth, const PinView &view, glm::dvec2 pixel) const {
        int best = -1;
        double bestDistance = HitRadius * HitRadius, bestDepth = 1.0;
        for (int i = 0; i < int(cloth.Positions.size()); ++i) {
            if (!cloth.Fixed[i]) continue;
            const auto p = view.Project(cloth.Positions[i]);
            if (!p) continue;
            const auto delta = glm::dvec2(*p) - pixel;
            const double distance = glm::dot(delta, delta);
            if (distance < bestDistance || (distance == bestDistance && p->z <= bestDepth)) {
                best = i;
                bestDistance = distance;
                bestDepth = p->z;
            }
        }
        return best;
    }

    bool PinDrag::Begin(const MassSpringSystem &cloth, const PinView &view, glm::dvec2 pixel) {
        selected = Pick(cloth, view, pixel);
        if (selected < 0) return false;
        const auto p = *view.Project(cloth.Positions[selected]);
        depth = p.z;
        grabOffset = glm::dvec2(p) - pixel;
        return true;
    }

    void PinDrag::Move(MassSpringSystem &cloth, const PinView &view, glm::dvec2 pixel,
                       const StaticSphere *sphere) const {
        if (selected < 0) return;
        // Keep the handle reachable if the pointer leaves the image during a drag.
        const auto handlePixel = glm::clamp(pixel + grabOffset, glm::dvec2(0.5), view.size - 0.5);
        auto &position = cloth.Positions[selected];
        glm::vec3 target(view.Unproject(handlePixel, depth));
        if (sphere) {
            glm::vec3 normal;
            ProjectSphereContact(position, target, *sphere, normal);
        }
        position = target;
        cloth.Velocities[selected] = glm::vec3(0.f);
    }
}
