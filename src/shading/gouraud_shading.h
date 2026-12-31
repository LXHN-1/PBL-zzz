// gouraud_shading.h —— 负责人：成员 C，光照与阴影
// 说明：Gouraud 路径逐顶点计算直接光项，写入 vColor，再由 B 透视正确插值。
//       纹理和阴影可见性在 B 后由 renderer 统一按片元处理。
#pragma once

#include "shading_types.h"
#include <vector>

namespace shading {

// 输入：B 的顶点数组、共享场景、当前物体材质。
// 输出：原地把每个顶点的直接光（不含环境光和纹理）写入 vColor。
// 与 Flat 的区别：使用 A 提供的平滑顶点法线 vNormal，而不是几何面法线。
void applyGouraudShading(std::vector<minihall::ShadedVertex>& vertices,
                         const core::SceneState& scene,
                         const core::Material& material);

} // namespace shading
