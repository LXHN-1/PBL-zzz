// phong_shading.h —— 负责人：成员 C，光照与阴影
// 说明：Phong 路径在 B 光栅化后逐片元求值，使用插值后的世界坐标与法线，
//       并在此阶段完成纹理反照率、阴影可见性和完整光照组合。
#pragma once

#include "core/SceneState.h"
#include "shadow_map.h"

namespace shading {

// 输入：
//   scene          共享场景（相机、灯、环境光）
//   material       当前物体共享材质
//   albedo         已乘纹理后的线性 RGB 反照率
//   worldPos       片元世界坐标
//   normal         片元插值后的世界法线
//   shadowMap      主灯阴影图，可为 nullptr
//   shadowsEnabled 是否应用主灯阴影（只影响 light[0]）
// 输出：完整线性 RGB（每盏灯 ambient + visibility×direct）。
// 说明：此为逐片元 Phong 路径；Flat/Gouraud 只在顶点阶段预计算 direct，
//       不会调用这个函数。
core::Vec3 shadePhongFragment(const core::SceneState& scene,
                              const core::Material& material,
                              const core::Vec3& albedo,
                              const core::Vec3& worldPos,
                              const core::Vec3& normal,
                              const ShadowMap* shadowMap,
                              bool shadowsEnabled);

} // namespace shading
