#pragma once
#include "PipelineTypes.h"
#include "Clipper.h"
#include "Rasterizer.h"

namespace minihall {

struct RenderPipeline {
    PipelineConfig config;
    FrameBuffer* target = nullptr;

    // Low-level entry: already shaded vertices in clip space
    std::vector<Fragment> execute(
        const std::vector<ShadedVertex>& shadedVertices,
        bool depthTest = true,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr)
    {
        if (!target) return {};
        return Rasterizer::rasterizeMesh(
            shadedVertices, config, *target, depthTest, onNearPlaneClip);
    }

    // Unified SceneState entry (recommended for Member B/C/D integration)
    std::vector<Fragment> executeScene(
        const core::SceneState& scene,
        core::ObjectId targetObjectId = core::OBJ_NONE,
        bool depthTest = true,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr)
    {
        if (!target) return {};

        // Use viewport size / SceneState camera parameters
        int w = config.viewportW > 0 ? config.viewportW : core::kRenderWidth;
        int h = config.viewportH > 0 ? config.viewportH : core::kRenderHeight;

        core::Mat4 vp = makeViewProjFromScene(scene, w, h);
        std::vector<ShadedVertex> shaded = buildShadedVerticesFromScene(scene, targetObjectId, vp);
        return execute(shaded, depthTest, onNearPlaneClip);
    }
};

} // namespace minihall
