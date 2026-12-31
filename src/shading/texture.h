// texture.h —— 负责人：成员 C，光照与阴影
// 说明：唯一的 CPU 纹理加载/采样实现。PNG 解码使用允许的 stb_image，
//       采样、线性化、wrap 和 bilinear 全部自己实现；光栅化与 D 的光追共用。
#pragma once

#include "core/SceneState.h"
#include <string>

namespace shading {

// 输入：PNG 相对/绝对路径、两个轴的 wrap 方式。
// 输出：core::Texture（线性 RGB 像素，row 0 = 图像顶行）。
//       加载失败返回 width=height=0、pixels 为空的 Texture。
core::Texture loadTextureFromFile(
    const std::string& path,
    core::TextureWrapMode wrapS = core::TextureWrapMode::Repeat,
    core::TextureWrapMode wrapT = core::TextureWrapMode::Repeat);

// 输入：core::Texture、UV（u 向右、v 向上）。
// 输出：bilinear 采样后的线性 RGB；无效纹理返回白色 (1,1,1)。
// wrap 方式来自 tex.wrapS / tex.wrapT。
core::Vec3 sampleTexture(const core::Texture& tex, float u, float v);

} // namespace shading
