// lighting.cpp —— 负责人：成员 C，光照与阴影
#include "lighting.h"

#include <algorithm>
#include <cmath>

namespace shading {

core::Vec3 multiplyColor(const core::Vec3& a, const core::Vec3& b)
{
    return core::Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}

LightContribution evaluateLight(const core::SceneState& scene,
                                const core::Material& material,
                                const core::Vec3& albedo,
                                const core::Light& light,
                                const core::Vec3& P,
                                const core::Vec3& N,
                                const core::Vec3& V,
                                float visibility)
{
    LightContribution result;

    // 环境光：每盏灯都贡献一项；阴影不影响环境光。
    const float ambientStrength = scene.ambient.x;
    result.ambient =
        multiplyColor(albedo, light.color) * ambientStrength;
    result.direct = core::Vec3(0.0f, 0.0f, 0.0f);

    const core::Vec3 toLightVector = light.pos - P;
    const float dist = toLightVector.length();
    if (dist < core::kEps || visibility <= 0.0f) {
        return result;
    }

    const core::Vec3 L = toLightVector * (1.0f / dist);
    const core::Vec3 normal = N.normalized();
    const core::Vec3 view = V.normalized();

    const float nDotL = std::max(normal.dot(L), 0.0f);
    if (nDotL <= 0.0f) {
        return result;
    }

    // 当前冻结口径：忽略 material.kd，diffuse 直接乘 max(N·L, 0)。
    const core::Vec3 diffuse =
        multiplyColor(albedo, light.color) * nDotL;

    // Blinn 半程向量高光；忽略 material.intensity 和距离衰减。
    const core::Vec3 halfVector = (L + view).normalized();
    const float nDotH = std::max(normal.dot(halfVector), 0.0f);

    core::Vec3 specular(0.0f, 0.0f, 0.0f);
    if (nDotH > 0.0f) {
        const float shininess = std::max(material.shininess, 1.0f);
        specular =
            multiplyColor(material.ks, light.color) *
            std::pow(nDotH, shininess);
    }

    result.direct = (diffuse + specular) * visibility;
    return result;
}

core::Vec3 evaluateAmbient(const core::SceneState& scene,
                           const core::Material& material,
                           const core::Vec3& albedo)
{
    (void)material;
    core::Vec3 ambient(0.0f, 0.0f, 0.0f);
    const float ambientStrength = scene.ambient.x;

    for (const core::Light& light : scene.lights) {
        ambient += multiplyColor(albedo, light.color) * ambientStrength;
    }

    return ambient;
}

} // namespace shading
