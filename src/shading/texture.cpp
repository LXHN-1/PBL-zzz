// texture.cpp —— 负责人：成员 C，光照与阴影
#include "texture.h"
#include "color_utils.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

namespace shading {

namespace {

int wrapIndex(int index, int size, core::TextureWrapMode mode)
{
    if (size <= 1) {
        return 0;
    }

    if (mode == core::TextureWrapMode::Repeat) {
        int wrapped = index % size;
        if (wrapped < 0) {
            wrapped += size;
        }
        return wrapped;
    }

    return std::clamp(index, 0, size - 1);
}

} // namespace

core::Texture loadTextureFromFile(const std::string& path,
                                  core::TextureWrapMode wrapS,
                                  core::TextureWrapMode wrapT)
{
    core::Texture texture;
    texture.wrapS = wrapS;
    texture.wrapT = wrapT;

    int width = 0;
    int height = 0;
    int sourceChannels = 0;
    stbi_uc* data = stbi_load(path.c_str(), &width, &height,
                              &sourceChannels, 3);
    if (!data || width <= 0 || height <= 0) {
        std::fprintf(stderr, "Texture load failed: %s (%s)\n",
                     path.c_str(), stbi_failure_reason());
        if (data) {
            stbi_image_free(data);
        }
        return texture;
    }

    texture.width = width;
    texture.height = height;
    texture.pixels.resize(
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height));

    for (std::size_t i = 0; i < texture.pixels.size(); ++i) {
        const float r = static_cast<float>(data[i * 3 + 0]) / 255.0f;
        const float g = static_cast<float>(data[i * 3 + 1]) / 255.0f;
        const float b = static_cast<float>(data[i * 3 + 2]) / 255.0f;

        // PNG 是 sRGB 显示编码；进入光照前还原到线性 RGB。
        texture.pixels[i] = core::Vec3(
            srgbToLinear(r), srgbToLinear(g), srgbToLinear(b));
    }

    stbi_image_free(data);
    return texture;
}

core::Vec3 sampleTexture(const core::Texture& tex, float u, float v)
{
    if (tex.width <= 0 || tex.height <= 0 ||
        tex.pixels.size() <
            static_cast<std::size_t>(tex.width) *
                static_cast<std::size_t>(tex.height)) {
        return core::Vec3(1.0f, 1.0f, 1.0f);
    }

    const auto prepareCoord = [](float value, core::TextureWrapMode mode) {
        if (mode == core::TextureWrapMode::Repeat) {
            return value - std::floor(value);
        }
        return std::clamp(value, 0.0f, 1.0f);
    };

    const float uu = prepareCoord(u, tex.wrapS);
    const float vv = prepareCoord(v, tex.wrapT);

    // 像素中心位于 (i+0.5)/size；v=0 在图像底部，row 0 在图像顶部。
    const float x = uu * static_cast<float>(tex.width) - 0.5f;
    const float y = (1.0f - vv) * static_cast<float>(tex.height) - 0.5f;
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const float fx = x - static_cast<float>(x0);
    const float fy = y - static_cast<float>(y0);

    const auto at = [&](int px, int py) -> core::Vec3 {
        const int wx = wrapIndex(px, tex.width, tex.wrapS);
        const int wy = wrapIndex(py, tex.height, tex.wrapT);
        return tex.pixels[
            static_cast<std::size_t>(wy) * static_cast<std::size_t>(tex.width) +
            static_cast<std::size_t>(wx)];
    };

    const core::Vec3 c00 = at(x0, y0);
    const core::Vec3 c10 = at(x0 + 1, y0);
    const core::Vec3 c01 = at(x0, y0 + 1);
    const core::Vec3 c11 = at(x0 + 1, y0 + 1);

    const core::Vec3 c0 = c00 * (1.0f - fx) + c10 * fx;
    const core::Vec3 c1 = c01 * (1.0f - fx) + c11 * fx;
    return c0 * (1.0f - fy) + c1 * fy;
}

} // namespace shading
