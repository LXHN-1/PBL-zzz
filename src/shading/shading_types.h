// shading_types.h —— 负责人：成员 C，光照与阴影
// 说明：材质和灯光统一来自 core::SceneState，不在 shading 模块另建第二套结构。
//       本文件只保留 C 的 core 数学类型与 B 的 minihall 渲染类型之间的转换工具。
#pragma once

#include "core/SceneState.h"
#include "PipelineTypes.h"

namespace shading {

// 输入：B/管线使用的 minihall::Vec3。
// 输出：共享场景/光照计算使用的 core::Vec3。
inline core::Vec3 toCore(const minihall::Vec3& v)
{
    return core::Vec3(v.x, v.y, v.z);
}

// 输入：共享场景/光照计算使用的 core::Vec3。
// 输出：B 的 ShadedVertex/Fragment 使用的 minihall::Vec3。
inline minihall::Vec3 toRender(const core::Vec3& v)
{
    return minihall::Vec3(v.x, v.y, v.z);
}

} // namespace shading
