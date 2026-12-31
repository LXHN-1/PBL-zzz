// flat_shading.h —— 负责人：成员 C，光照与阴影
// 说明：Flat 路径在 B 光栅化前按“每个三角形一次”计算直接光项；纹理和
//       阴影可见性在 B 之后的片元阶段由 renderer 按片元处理。
#pragma once

#include "shading_types.h"
#include <vector>

namespace shading {

// 输入：三角形三个世界坐标。
// 输出：单位化几何面法线；退化三角形返回 (0,0,0)。
core::Vec3 computeFaceNormal(const core::Vec3& p0,
                             const core::Vec3& p1,
                             const core::Vec3& p2);

// 输入：三个世界坐标、共享场景、物体材质。
// 输出：该三角形重心处、几何面法线下的直接光总和（不含环境光和纹理）。
//       当前口径与 D 共用 lighting::evaluateLight；忽略 ka/kd/intensity/距离衰减。
core::Vec3 computeFlatDirectColor(const core::Vec3& p0,
                                  const core::Vec3& p1,
                                  const core::Vec3& p2,
                                  const core::SceneState& scene,
                                  const core::Material& material);

// 输入：B 的顶点数组（每三个一组）、共享场景、当前物体材质。
// 输出：原地把每个三角形的直接光项写入三个顶点的 vColor，三份相同。
// 调用时机：B 的 RenderPipeline::execute 之前。
void applyFlatShading(std::vector<minihall::ShadedVertex>& vertices,
                      const core::SceneState& scene,
                      const core::Material& material);

} // namespace shading
