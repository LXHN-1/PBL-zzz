#include "Clipper.h"
#include <cmath>

namespace minihall {

float Clipper::planeDistance(const Vec4& p, int plane) {
    switch (plane) {
        case 0: return p.w + p.x;
        case 1: return p.w - p.x;
        case 2: return p.w + p.y;
        case 3: return p.w - p.y;
        case 4: return p.w + p.z; // near plane
        case 5: return p.w - p.z; // far plane
    }
    return 0.0f;
}

ShadedVertex Clipper::lerpVertex(const ShadedVertex& a, const ShadedVertex& b, float t) {
    ShadedVertex out;
    out.clipPos = a.clipPos * (1.0f - t) + b.clipPos * t;
    out.vUv = v3Add(v3Mul(a.vUv, 1.0f - t), v3Mul(b.vUv, t));
    out.vNormal = v3Normalize(v3Add(v3Mul(a.vNormal, 1.0f - t), v3Mul(b.vNormal, t)));
    out.vColor = v3Add(v3Mul(a.vColor, 1.0f - t), v3Mul(b.vColor, t));
    out.worldPos = v3Add(v3Mul(a.worldPos, 1.0f - t), v3Mul(b.worldPos, t));
    out.invW = (std::fabs(out.clipPos.w) > 1e-8f) ? (1.0f / out.clipPos.w) : 0.0f;
    out.objectId = a.objectId;
    return out;
}

std::vector<ShadedVertex> Clipper::clipPolygonPlane(
    const std::vector<ShadedVertex>& poly,
    int planeIndex,
    std::function<void(const ClipLogInfo&)> onNearPlaneClip)
{
    std::vector<ShadedVertex> out;
    if (poly.empty()) return out;

    const size_t n = poly.size();
    out.reserve(n + 2);

    for (size_t i = 0; i < n; ++i) {
        const ShadedVertex& v1 = poly[i];
        const ShadedVertex& v2 = poly[(i + 1) % n];

        float d1 = planeDistance(v1.clipPos, planeIndex);
        float d2 = planeDistance(v2.clipPos, planeIndex);

        bool inside1 = (d1 >= 0.0f);
        bool inside2 = (d2 >= 0.0f);

        if (inside1) out.push_back(v1);

        if (inside1 != inside2) {
            float t = d1 / (d1 - d2);
            ShadedVertex isect = lerpVertex(v1, v2, t);
            out.push_back(isect);

            if (planeIndex == 4 && onNearPlaneClip) {
                ClipLogInfo info;
                info.clipped = true;
                info.edgeStartClip = v1.clipPos;
                info.edgeEndClip = v2.clipPos;
                info.intersectClip = isect.clipPos;
                info.uvStart = v1.vUv;
                info.uvEnd = v2.vUv;
                info.uvIntersect = isect.vUv;
                info.objectId = v1.objectId;
                onNearPlaneClip(info);
            }
        }
    }
    return out;
}

std::vector<std::array<ShadedVertex, 3>> Clipper::clipTriangle(
    const std::array<ShadedVertex, 3>& tri,
    std::function<void(const ClipLogInfo&)> onNearPlaneClip)
{
    std::vector<ShadedVertex> poly = { tri[0], tri[1], tri[2] };

    for (int plane = 0; plane < 6; ++plane) {
        poly = clipPolygonPlane(poly, plane, onNearPlaneClip);
        if (poly.size() < 3) return {};
    }

    std::vector<std::array<ShadedVertex, 3>> out;
    for (size_t i = 1; i + 1 < poly.size(); ++i) {
        out.push_back({ poly[0], poly[i], poly[i + 1] });
    }
    return out;
}

} // namespace minihall
