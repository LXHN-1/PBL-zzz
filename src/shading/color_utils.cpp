// color_utils.cpp —— 负责人：成员 C，光照与阴影
#include "color_utils.h"

#include <algorithm>
#include <cmath>

namespace shading {

float linearToSrgb(float linear)
{
    const float c = std::clamp(linear, 0.0f, 1.0f);

    // 标准 sRGB 分段传递函数。
    if (c <= 0.0031308f) {
        return 12.92f * c;
    }
    return 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

float srgbToLinear(float srgb)
{
    const float c = std::clamp(srgb, 0.0f, 1.0f);

    // sRGB 解码：纹理进入线性光照空间前使用。
    if (c <= 0.04045f) {
        return c / 12.92f;
    }
    return std::pow((c + 0.055f) / 1.055f, 2.4f);
}

uint32_t packLinearRgbToArgb(const core::Vec3& linearRgb)
{
    const auto toByte = [](float value) -> uint32_t {
        const float srgb = linearToSrgb(value);
        return static_cast<uint32_t>(
            std::lround(std::clamp(srgb, 0.0f, 1.0f) * 255.0f));
    };

    const uint32_t r = toByte(linearRgb.x);
    const uint32_t g = toByte(linearRgb.y);
    const uint32_t b = toByte(linearRgb.z);

    // FrameBuffer.color 注释约定：0xAARRGGBB。
    return (0xFFu << 24) | (r << 16) | (g << 8) | b;
}

} // namespace shading
