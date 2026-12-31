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
    core::Vec3 target{ 4.5f, 0.8f, 4.5f };
    float fovYdeg = 105.0f;
    float nearPlane = 1.0f;
    float farPlane = 10.0f;
};

struct ShadowMap {
    int resolution = 0;
    core::Mat4 lightViewProjection;
    core::Vec3 lightPosition;
    std::vector<float> depth; // [0,1]，1=最远

    bool valid() const
    {
        return resolution > 0 &&
               depth.size() ==
                   static_cast<std::size_t>(resolution) *
                       static_cast<std::size_t>(resolution);
    }
};

ShadowMap buildShadowMap(const core::SceneState& scene,
                         int lightIndex,
                         const ShadowMapConfig& config = {});

float sampleShadowVisibility(const ShadowMap& shadowMap,
                             const core::Vec3& worldPos);

minihall::FrameBuffer makeShadowMapPreview(const ShadowMap& shadowMap);

} // namespace shading
