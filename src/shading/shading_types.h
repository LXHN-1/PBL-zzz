// shading_types.h —— 负责人：成员 C，光照与阴影
// 说明：A 的 core::SceneState 与 B 的新管线已统一使用 core::Vec3/core::Mat4；
//       C 不再维护自己的 Light/Material，也不再需要额外数学类型转换。
#pragma once

#include "core/SceneState.h"
#include "PipelineTypes.h"
