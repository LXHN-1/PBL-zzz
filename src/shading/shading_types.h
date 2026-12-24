// shading_types.h —— 负责人：成员 C，光照与阴影
// 说明：光照和材质参数统一使用线性 RGB。
#pragma once

#include "PipelineTypes.h"

namespace shading {

using minihall::Vec3;

// 点光源参数。最终与 D 的 SceneState 统一时可把这些字段并入 SceneState。
struct Light {
    Vec3  position{ 0.0f, 4.0f, 3.0f }; // 世界空间灯位
    Vec3  color{ 1.0f, 1.0f, 1.0f };    // 线性 RGB 光色
    float ambientStrength = 0.15f;       // 环境光强度
};

// 表面材质参数。
struct Material {
    Vec3  baseColor{ 0.8f, 0.2f, 0.1f };      // 线性 RGB 基础色
    Vec3  specularColor{ 1.0f, 1.0f, 1.0f };  // 镜面高光颜色
    float shininess = 32.0f;                   // 高光指数，越大高光越集中
};

} // namespace shading
