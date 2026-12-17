#pragma once
#include "PipelineTypes.h"
#include <functional>
#include <vector>
#include <array>

namespace minihall {

class Clipper {
public:
    static std::vector<std::array<ShadedVertex, 3>> clipTriangle(
        const std::array<ShadedVertex, 3>& tri,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr);

    static std::vector<ShadedVertex> clipPolygonPlane(
        const std::vector<ShadedVertex>& poly,
        int planeIndex,
        std::function<void(const ClipLogInfo&)> onNearPlaneClip = nullptr);

private:
    // 0: x+w >= 0, 1: w-x >= 0, 2: y+w >= 0,
    // 3: w-y >= 0, 4: z+w >= 0 (near), 5: w-z >= 0 (far)
    static float planeDistance(const Vec4& p, int plane);
    static ShadedVertex lerpVertex(const ShadedVertex& a, const ShadedVertex& b, float t);
};

} // namespace minihall
