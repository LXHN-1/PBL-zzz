// color_utils.h —— 负责人：成员 C，光照与阴影
// 说明：光照阶段始终使用线性 RGB；仅在最终写入显示帧缓冲时做 sRGB 编码。
#pragma once

#include "shading_types.h"
#include <cstdint>

namespace shading {

// 输入：一个线性 RGB 通道值（允许大于 1 或小于 0）。
// 输出：截断到 [0,1] 后做 sRGB 编码的 [0,1] 通道值。
float linearToSrgb(float linear);

// 输入：线性 RGB 颜色。
// 输出：FrameBuffer.color 使用的 0xAARRGGBB 像素值，alpha 固定为 255。
uint32_t packLinearRgbToArgb(const Vec3& linearRgb);

} // namespace shading
