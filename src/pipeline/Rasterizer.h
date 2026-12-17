#pragma once
#include "PipelineTypes.h"
#include "Clipper.h"
#include <functional>
#include <vector>
#include <array>

namespace minihall {

class Rasterizer {
public:
    static std::vector<Fragment> rasterizeTriangle(
        const std::array<ShadedVertex, 3>& clipTri,
        const PipelineConfig& cfg,
        FrameBuffer& fb,
        bool depthTest,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr);

    static std::vector<Fragment> rasterizeMesh(
        const std::vector<ShadedVertex>& vertices,
        const PipelineConfig& cfg,
        FrameBuffer& fb,
        bool depthTest,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr);

private:
    static float edgeFunction(float ax, float ay, float bx, float by, float px, float py) {
        return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
    }
    static bool isTopLeft(float ax, float ay, float bx, float by) {
        float dx = bx - ax;
        float dy = by - ay;
        return (dy > 0.0f) || (dy == 0.0f && dx < 0.0f);
    }
    static bool acceptEdge(float b, bool tl, float eps = 1e-6f) {
        if (b > eps) return true;
        if (b < -eps) return false;
        return tl;
    }
};

} // namespace minihall
