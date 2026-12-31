// flat_shading.cpp —— 负责人：成员 C，光照与阴影
#include "flat_shading.h"
#include "lighting.h"

#include <algorithm>

namespace shading {

core::Vec3 computeFaceNormal(const core::Vec3& p0,
                             const core::Vec3& p1,
                             const core::Vec3& p2)
{
    // 逆时针绕序时，(p1-p0) × (p2-p0) 指向正面外侧。
    return (p1 - p0).cross(p2 - p0).normalized();
}

core::Vec3 computeFlatDirectColor(const core::Vec3& p0,
                                  const core::Vec3& p1,
                                  const core::Vec3& p2,
                                  const core::SceneState& scene,
                                  const core::Material& material)
{
    const core::Vec3 normal = computeFaceNormal(p0, p1, p2);
    const core::Vec3 center = (p0 + p1 + p2) * (1.0f / 3.0f);
    const core::Vec3 toView =
        (scene.camera.pos - center).normalized();

    core::Vec3 direct(0.0f, 0.0f, 0.0f);

    // Flat 的唯一区别：直接光在三角形重心求值一次。
    for (const core::Light& light : scene.lights) {
        const LightContribution contribution = evaluateLight(
            scene, material, material.albedo, light,
            center, normal, toView, 1.0f);
        direct += contribution.direct;
    }

    return direct;
}

void applyFlatShading(std::vector<minihall::ShadedVertex>& vertices,
                      const core::SceneState& scene,
                      const core::Material& material)
{
    for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
    {
        const core::Vec3 direct = computeFlatDirectColor(
            vertices[i].worldPos,
            vertices[i + 1].worldPos,
            vertices[i + 2].worldPos,
            scene,
            material);

        // 三个顶点写同一个面颜色，B 插值后仍为常数。
        vertices[i].vColor = direct;
        vertices[i + 1].vColor = direct;
        vertices[i + 2].vColor = direct;
    }
}

} // namespace shading
