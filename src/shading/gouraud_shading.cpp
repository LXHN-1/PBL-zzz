// gouraud_shading.cpp —— 负责人：成员 C，光照与阴影
#include "gouraud_shading.h"
#include "lighting.h"

namespace shading {

void applyGouraudShading(std::vector<minihall::ShadedVertex>& vertices,
                         const core::SceneState& scene,
                         const core::Material& material)
{
    for (minihall::ShadedVertex& vertex : vertices) {
        const core::Vec3 p = vertex.worldPos;
        const core::Vec3 n = vertex.vNormal.normalized();
        const core::Vec3 toView =
            (scene.camera.pos - p).normalized();

        core::Vec3 direct(0.0f, 0.0f, 0.0f);
        for (const core::Light& light : scene.lights) {
            const LightContribution contribution = evaluateLight(
                scene, material, material.albedo, light,
                p, n, toView, 1.0f);
            direct += contribution.direct;
        }

        vertex.vColor = direct;
    }
}

} // namespace shading
