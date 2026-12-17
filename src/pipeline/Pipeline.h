#pragma once
#include "PipelineTypes.h"
#include "Clipper.h"
#include "Rasterizer.h"

namespace minihall {

struct RenderPipeline {
    PipelineConfig config;
    FrameBuffer* target = nullptr;

    // Input: triangle list ShadedVertex (3 per triangle)
    // Output: visible fragments after clipping, culling, depth test
    // Member C can shade each Fragment using UV/Normal/WorldPos/Depth.
    std::vector<Fragment> execute(
        const std::vector<ShadedVertex>& shadedVertices,
        bool depthTest = true,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr)
    {
        if (!target) return {};
        return Rasterizer::rasterizeMesh(
            shadedVertices, config, *target, depthTest, onNearPlaneClip);
    }
};

} // namespace minihall
