// renderer.h —— 负责人：成员 C，光照与阴影
// 说明：C 模块的顶层 CPU 光栅化渲染调度：
//       A 的 core::SceneState 几何 -> 三着色路径 -> B 的裁剪/光栅/Z-buffer
//       -> 纹理采样、阴影查询、sRGB 编码 -> minihall::FrameBuffer。
#pragma once

#include "core/SceneState.h"
#include "PipelineTypes.h"
#include "shadow_map.h"

namespace shading {

enum class ShadingMode {
    Flat,
    Gouraud,
    Phong
};

struct RenderSettings {
    ShadingMode mode = ShadingMode::Phong;
    bool shadowsEnabled = true;
};

// 输入：
//   scene         共享场景（相机、灯、材质、物体、纹理、环境光）
//   shadowMap     主灯阴影图；可为 nullptr
//   settings      着色模式与阴影开关
//   width/height  输出分辨率
//   target        输出 CPU FrameBuffer（颜色/深度都在其中）
// 输出：返回是否成功；成功时 target.color 为最终 sRGB 编码像素。
// 说明：每个物体独立调用 B 的 RenderPipeline；深度缓冲跨物体共享。
bool renderScene(const core::SceneState& scene,
                 const ShadowMap* shadowMap,
                 const RenderSettings& settings,
                 int width,
                 int height,
                 minihall::FrameBuffer& target);

// 输入：阴影图。
// 输出：把阴影深度图灰度预览写入 target。
void renderShadowMapPreview(const ShadowMap& shadowMap,
                            minihall::FrameBuffer& target);

// 输入：着色模式。
// 输出：窗口标题/日志使用的短名称。
const char* shadingModeName(ShadingMode mode);

} // namespace shading
