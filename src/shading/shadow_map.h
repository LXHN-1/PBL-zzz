// shadow_map.h —— 负责人：成员 C，光照与阴影
// 说明：从主灯视角复用 B 的 RenderPipeline 生成深度图，并在主相机片元阶段
//       查询遮挡。约定：lightDepth > shadowDepth + core::kShadowBias 时处于阴影。
#pragma once

#include "core/SceneState.h"
#include "PipelineTypes.h"
#include <vector>

namespace shading {

struct ShadowMapConfig {
    int resolution = 512;
    core::Vec3 target{ 4.5f, 0.8f, 4.5f }; // 灯朝向的阴影覆盖中心
    float fovYdeg = 105.0f;
    float nearPlane = 1.0f;
    float farPlane = 10.0f;
};

struct ShadowMap {
    int resolution = 0;
    minihall::Mat4 lightViewProjection;
    core::Vec3 lightPosition;
    std::vector<float> depth; // 长度 resolution*resolution，[0,1]，1=最远

    bool valid() const
    {
        return resolution > 0 &&
               depth.size() ==
                   static_cast<std::size_t>(resolution) *
                       static_cast<std::size_t>(resolution);
    }
};

// 输入：共享场景、主灯下标、阴影相机配置。
// 输出：从灯位渲染的深度图。只渲染投影物（排除 F 地面和 W 墙面）。
// 说明：复用 B 的 Clipper/Rasterizer/Z-buffer，C 不另写深度光栅化。
ShadowMap buildShadowMap(const core::SceneState& scene,
                         int lightIndex,
                         const ShadowMapConfig& config = {});

// 输入：阴影图、片元世界坐标。
// 输出：visibility = 1 表示直接光可见，0 表示被遮挡。
// 遮挡条件：lightDepth > shadowDepth + core::kShadowBias。
float sampleShadowVisibility(const ShadowMap& shadowMap,
                             const core::Vec3& worldPos);

// 输入：阴影图。
// 输出：分辨率大小的灰度预览 FrameBuffer（只用于查看阴影图）。
minihall::FrameBuffer makeShadowMapPreview(const ShadowMap& shadowMap);

} // namespace shading
