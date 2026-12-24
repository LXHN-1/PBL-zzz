// flat_shading.cpp —— 负责人：成员 C，光照与阴影
#include "flat_shading.h"
#include "color_utils.h"

#include <algorithm>
#include <cmath>

namespace shading {

Vec3 computeFaceNormal(const Vec3& p0,
                       const Vec3& p1,
                       const Vec3& p2)
{
    // 逆时针绕序时，(p1-p0) × (p2-p0) 指向正面外侧。
    // Flat 着色必须使用几何面法线，不能使用 OBJ 的平滑顶点法线。
    return normalize(cross(p1 - p0, p2 - p0));
}

Vec3 computeFlatColor(const Vec3& p0,
                      const Vec3& p1,
                      const Vec3& p2,
                      const Vec3& cameraPosition,
                      const Light& light,
                      const Material& material)
{
    const Vec3 n = computeFaceNormal(p0, p1, p2);

    // 用三角形重心代表整个面，作为 Flat 着色的求值位置。
    const Vec3 center = (p0 + p1 + p2) / 3.0f;

    // 光照方向：由求值位置指向光源。
    const Vec3 toLight = normalize(light.position - center);

    // 视线方向：由求值位置指向相机。
    const Vec3 toView = normalize(cameraPosition - center);

    const float nDotL = std::max(dot(n, toLight), 0.0f);

    // 环境光：即使背光也保留基础亮度。
    const Vec3 ambient =
        material.baseColor * light.color * light.ambientStrength;

    // 漫反射：只有面朝向光源时才产生。
    const Vec3 diffuse =
        material.baseColor * light.color * nDotL;

    // Phong 镜面高光：H = normalize(L + V)。
    float specularFactor = 0.0f;
    if (nDotL > 0.0f) {
        const Vec3 halfVector = normalize(toLight + toView);
        const float nDotH = std::max(dot(n, halfVector), 0.0f);
        const float shininess = std::max(material.shininess, 1.0f);
        specularFactor = std::pow(nDotH, shininess);
    }

    const Vec3 specular =
        material.specularColor * light.color * specularFactor;

    // 线性 RGB，不在光照计算过程中做 gamma 编码。
    return ambient + diffuse + specular;
}

void applyFlatShading(std::vector<minihall::ShadedVertex>& vertices,
                      const Vec3& cameraPosition,
                      const Light& light,
                      const Material& material)
{
    // 每三个顶点是一个三角形。
    for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
    {
        const Vec3 color = computeFlatColor(
            vertices[i].worldPos,
            vertices[i + 1].worldPos,
            vertices[i + 2].worldPos,
            cameraPosition,
            light,
            material);

        // 三个顶点写同一个面颜色，B 的插值结果保持常数。
        vertices[i].vColor = color;
        vertices[i + 1].vColor = color;
        vertices[i + 2].vColor = color;
    }
}

void writeFlatFragments(minihall::FrameBuffer& target,
                        const std::vector<minihall::Fragment>& fragments)
{
    for (const minihall::Fragment& fragment : fragments)
    {
        if (fragment.x < 0 || fragment.x >= target.width ||
            fragment.y < 0 || fragment.y >= target.height) {
            continue;
        }

        const std::size_t index =
            static_cast<std::size_t>(fragment.y) * target.width + fragment.x;

        // B 输出的 fragment.color 仍是线性 RGB；这里才做显示编码。
        target.color[index] = packLinearRgbToArgb(fragment.color);
    }
}

} // namespace shading
