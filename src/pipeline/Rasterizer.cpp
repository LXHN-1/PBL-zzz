#include "Rasterizer.h"
#include <cmath>
#include <algorithm>

namespace minihall {

std::vector<Fragment> Rasterizer::rasterizeTriangle(
    const std::array<ShadedVertex, 3>& clipTri,
    const PipelineConfig& cfg,
    FrameBuffer& fb,
    bool depthTest,
    std::function<void(const ClipLogInfo&)> onNearPlaneClip)
{
    std::vector<Fragment> frags;

    auto clippedTris = Clipper::clipTriangle(clipTri, onNearPlaneClip);
    if (clippedTris.empty()) return frags;

    for (const auto& tri : clippedTris) {
        Vec3 win[3];
        float invW[3];

        for (int i = 0; i < 3; ++i) {
            float w = tri[i].clipPos.w;
            invW[i] = (std::fabs(w) > 1e-8f) ? (1.0f / w) : 0.0f;
            Vec3 ndc = tri[i].clipPos.xyz() * invW[i];

            float wx = (ndc.x + 1.0f) * 0.5f * cfg.viewportW + cfg.viewportX;
            float wy = (1.0f - ndc.y) * 0.5f * cfg.viewportH + cfg.viewportY;
            float wz = (ndc.z + 1.0f) * 0.5f;
            win[i] = Vec3(wx, wy, wz);
        }

        float area = edgeFunction(win[0].x, win[0].y, win[1].x, win[1].y, win[2].x, win[2].y);
        if (std::fabs(area) < 1e-8f) continue;

        // Window Y is flipped, so CCW in NDC becomes negative area in window.
        bool isFront = cfg.frontFaceCCW ? (area < 0.0f) : (area > 0.0f);
        if (cfg.cullMode == CullMode::Back && !isFront) continue;
        if (cfg.cullMode == CullMode::Front && isFront) continue;

        float invArea = 1.0f / area;

        int minX = std::max(cfg.viewportX, static_cast<int>(std::floor(std::min({win[0].x, win[1].x, win[2].x}))));
        int maxX = std::min(cfg.viewportX + cfg.viewportW - 1, static_cast<int>(std::ceil(std::max({win[0].x, win[1].x, win[2].x}))));
        int minY = std::max(cfg.viewportY, static_cast<int>(std::floor(std::min({win[0].y, win[1].y, win[2].y}))));
        int maxY = std::min(cfg.viewportY + cfg.viewportH - 1, static_cast<int>(std::ceil(std::max({win[0].y, win[1].y, win[2].y}))));
        if (minX > maxX || minY > maxY) continue;

        bool tl0 = isTopLeft(win[1].x, win[1].y, win[2].x, win[2].y);
        bool tl1 = isTopLeft(win[2].x, win[2].y, win[0].x, win[0].y);
        bool tl2 = isTopLeft(win[0].x, win[0].y, win[1].x, win[1].y);

        for (int y = minY; y <= maxY; ++y) {
            float py = static_cast<float>(y) + 0.5f;
            for (int x = minX; x <= maxX; ++x) {
                float px = static_cast<float>(x) + 0.5f;

                float e0 = edgeFunction(win[1].x, win[1].y, win[2].x, win[2].y, px, py);
                float e1 = edgeFunction(win[2].x, win[2].y, win[0].x, win[0].y, px, py);
                float e2 = edgeFunction(win[0].x, win[0].y, win[1].x, win[1].y, px, py);

                float b0 = e0 * invArea;
                float b1 = e1 * invArea;
                float b2 = e2 * invArea;

                if (!acceptEdge(b0, tl0)) continue;
                if (!acceptEdge(b1, tl1)) continue;
                if (!acceptEdge(b2, tl2)) continue;

                float depth = b0 * win[0].z + b1 * win[1].z + b2 * win[2].z;
                if (depth < 0.0f || depth > 1.0f) continue;

                float denom = b0 * invW[0] + b1 * invW[1] + b2 * invW[2];
                float l0 = 0.0f, l1 = 0.0f, l2 = 0.0f;
                if (std::fabs(denom) > 1e-12f) {
                    float invDenom = 1.0f / denom;
                    l0 = b0 * invW[0] * invDenom;
                    l1 = b1 * invW[1] * invDenom;
                    l2 = b2 * invW[2] * invDenom;
                }

                Fragment f;
                f.x = x;
                f.y = y;
                f.depth = depth;
                f.uv = tri[0].vUv * l0 + tri[1].vUv * l1 + tri[2].vUv * l2;
                f.normal = normalize(tri[0].vNormal * l0 + tri[1].vNormal * l1 + tri[2].vNormal * l2);
                f.worldPos = tri[0].worldPos * l0 + tri[1].worldPos * l1 + tri[2].worldPos * l2;
                f.color = tri[0].vColor * l0 + tri[1].vColor * l1 + tri[2].vColor * l2;
                f.invW = denom;

                bool visible = true;
                if (depthTest && cfg.depthTestEnable) {
                    size_t idx = static_cast<size_t>(y) * fb.width + x;
                    float testDepth = depth + cfg.depthBias;
                    if (testDepth >= fb.depth[idx]) {
                        visible = false;
                    } else {
                        fb.depth[idx] = testDepth;
                    }
                }

                if (visible) frags.push_back(f);
            }
        }
    }

    return frags;
}

std::vector<Fragment> Rasterizer::rasterizeMesh(
    const std::vector<ShadedVertex>& vertices,
    const PipelineConfig& cfg,
    FrameBuffer& fb,
    bool depthTest,
    std::function<void(const ClipLogInfo&)> onNearPlaneClip)
{
    std::vector<Fragment> all;
    for (size_t i = 0; i + 2 < vertices.size(); i += 3) {
        std::array<ShadedVertex, 3> tri = { vertices[i], vertices[i + 1], vertices[i + 2] };
        auto frags = rasterizeTriangle(tri, cfg, fb, depthTest, onNearPlaneClip);
        all.insert(all.end(), frags.begin(), frags.end());
    }
    return all;
}

} // namespace minihall
