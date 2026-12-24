// flat_shading.h —— 负责人：成员 C，光照与阴影
// 说明：Flat 着色的三个独立入口：
//       几何面法线、单个三角形的光照结果、批量写入顶点颜色。
#pragma once

#include "shading_types.h"
#include <vector>

namespace shading {

// 输入：三角形三个世界空间顶点。
// 输出：三角形几何面法线（已单位化）；退化三角形返回 (0,0,0)。
Vec3 computeFaceNormal(const Vec3& p0,
                       const Vec3& p1,
                       const Vec3& p2);

// 输入：三角形三个世界空间顶点、相机世界位置、灯、材质。
// 输出：整个三角形共用的线性 RGB 颜色（可能大于 1，显示前再截断）。
Vec3 computeFlatColor(const Vec3& p0,
                      const Vec3& p1,
                      const Vec3& p2,
                      const Vec3& cameraPosition,
                      const Light& light,
                      const Material& material);

// 输入：按三角形排列的顶点数组，每三个连续顶点组成一个三角形。
//       worldPos 必须是已经过模型变换的世界坐标。
// 输出：每个三角形的三个顶点 vColor 被写成同一个线性 RGB 颜色。
// 后续送入 Rasterizer 插值后，fragment.color 仍是该面常数。
void applyFlatShading(std::vector<minihall::ShadedVertex>& vertices,
                      const Vec3& cameraPosition,
                      const Light& light,
                      const Material& material);

} // namespace shading
