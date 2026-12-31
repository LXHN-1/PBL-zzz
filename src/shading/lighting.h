// lighting.h —— 负责人：成员 C，光照与阴影
// 说明：C 的统一直接光口径。光栅化 Flat/Gouraud/Phong 和 D 的 CPU 光追
//       都调用这里的函数，禁止各自复制一套 Blinn-Phong 公式。
#pragma once

#include "core/SceneState.h"

namespace shading {

// 单盏灯对一个表面点的贡献。
// ambient：不受 visibility 影响的环境光项。
// direct ：已经乘 visibility 的漫反射 + 镜面高光项。
struct LightContribution {
    core::Vec3 ambient;
    core::Vec3 direct;
};

// 输入：两个 core 线性 RGB 颜色。
// 输出：逐通道相乘的结果。
core::Vec3 multiplyColor(const core::Vec3& a, const core::Vec3& b);

// 输入：
//   scene      全组共享场景；当前口径使用 scene.ambient.x 作为标量环境光强度
//   material   当前表面材质；使用 ks、shininess
//   albedo     已乘纹理后的线性 RGB 反照率
//   light      当前灯；使用 color、pos；当前忽略 intensity
//   P/N/V      世界空间表面点、单位法线、指向相机的单位视线
//   visibility 0 = 被遮挡，1 = 可见；允许连续值用于后续软阴影
// 输出：该灯的环境光项和乘过 visibility 的直接光项。
//
// 当前冻结公式（与 D 的 RayTracer 一致）：
//   ambient = albedo * light.color * scene.ambient.x
//   diffuse = albedo * light.color * max(N·L, 0)
//   H       = normalize(L + V)
//   specular= material.ks * light.color * max(N·H, 0)^shininess
//   无距离衰减，忽略 material.ka/kd 与 light.intensity。
LightContribution evaluateLight(const core::SceneState& scene,
                                const core::Material& material,
                                const core::Vec3& albedo,
                                const core::Light& light,
                                const core::Vec3& P,
                                const core::Vec3& N,
                                const core::Vec3& V,
                                float visibility);

// 输入：场景、材质、已乘纹理的线性 RGB 反照率。
// 输出：所有灯的环境光总和（不乘阴影）。
core::Vec3 evaluateAmbient(const core::SceneState& scene,
                           const core::Material& material,
                           const core::Vec3& albedo);

} // namespace shading
