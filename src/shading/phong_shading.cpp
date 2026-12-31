// phong_shading.cpp —— 负责人：成员 C，光照与阴影
#include "phong_shading.h"
#include "lighting.h"

#include <algorithm>

namespace shading {

core::Vec3 shadePhongFragment(const core::SceneState& scene,
                              const core::Material& material,
                              const core::Vec3& albedo,
                              const core::Vec3& worldPos,
                              const core::Vec3& normal,
                              const ShadowMap* shadowMap,
                              bool shadowsEnabled)
{
    const core::Vec3 N = normal.normalized();
    const core::Vec3 V =
        (scene.camera.pos - worldPos).normalized();

    core::Vec3 result(0.0f, 0.0f, 0.0f);

    for (std::size_t i = 0; i < scene.lights.size(); ++i) {
        float visibility = 1.0f;

        // 当前场景只有一个主灯 B 的阴影图；其它灯只做无阴影直接光。
        if (i == 0 && shadowsEnabled && shadowMap && shadowMap->valid()) {
            visibility = sampleShadowVisibility(*shadowMap, worldPos);
        }

        const LightContribution contribution = evaluateLight(
            scene, material, albedo,
            scene.lights[i], worldPos, N, V, visibility);

        result += contribution.ambient + contribution.direct;
    }

    return result;
}

} // namespace shading
