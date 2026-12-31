#pragma once
#include <cmath>
#include <cstring>
#include <cstdint>
#include <vector>
#include <array>
#include <algorithm>
#include <functional>

// Unified scene standard from Member A (src/core)
#include "../core/SceneState.h"

namespace minihall {

// 4D homogeneous clip space coordinate (local to pipeline)
struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
    Vec4() = default;
    Vec4(float x_, float y_, float z_, float w_ = 1.0f) : x(x_), y(y_), z(z_), w(w_) {}
    Vec4(const core::Vec3& v, float w_ = 1.0f) : x(v.x), y(v.y), z(v.z), w(w_) {}
    core::Vec3 xyz() const { return core::Vec3(x, y, z); }
    Vec4 operator+(const Vec4& o) const { return Vec4(x + o.x, y + o.y, z + o.z, w + o.w); }
    Vec4 operator-(const Vec4& o) const { return Vec4(x - o.x, y - o.y, z - o.z, w - o.w); }
    Vec4 operator*(float s) const { return Vec4(x * s, y * s, z * s, w * s); }
};

// Helpers for core::Vec3 (does not assume extra operators in math3d.h)
inline core::Vec3 v3Add(const core::Vec3& a, const core::Vec3& b) {
    return core::Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
}
inline core::Vec3 v3Sub(const core::Vec3& a, const core::Vec3& b) {
    return core::Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}
inline core::Vec3 v3Mul(const core::Vec3& a, float s) {
    return core::Vec3(a.x * s, a.y * s, a.z * s);
}
inline core::Vec3 v3MulComp(const core::Vec3& a, const core::Vec3& b) {
    return core::Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}
inline float v3Dot(const core::Vec3& a, const core::Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline core::Vec3 v3Cross(const core::Vec3& a, const core::Vec3& b) {
    return core::Vec3(a.y * b.z - a.z * b.y,
                      a.z * b.x - a.x * b.z,
                      a.x * b.y - a.y * b.x);
}
inline float v3Length(const core::Vec3& v) {
    return std::sqrt(v3Dot(v, v));
}
inline core::Vec3 v3Normalize(const core::Vec3& v) {
    float len = v3Length(v);
    if (len < 1e-8f) return core::Vec3(0.0f, 0.0f, 0.0f);
    float inv = 1.0f / len;
    return core::Vec3(v.x * inv, v.y * inv, v.z * inv);
}

// Column-major Mat4 helpers assuming core::Mat4 has float m[16]
inline core::Vec4_dummy_not_used(); // placeholder removed below

inline Vec4 mat4MulVec4(const core::Mat4& m, const Vec4& v) {
    // Column-major layout: m[col * 4 + row]
    const float* mm = &m.m[0];
    return Vec4(
        mm[0] * v.x + mm[4] * v.y + mm[8]  * v.z + mm[12] * v.w,
        mm[1] * v.x + mm[5] * v.y + mm[9]  * v.z + mm[13] * v.w,
        mm[2] * v.x + mm[6] * v.y + mm[10] * v.z + mm[14] * v.w,
        mm[3] * v.x + mm[7] * v.y + mm[11] * v.z + mm[15] * v.w);
}

inline core::Mat4 mat4Mul(const core::Mat4& a, const core::Mat4& b) {
    core::Mat4 o;
    const float* am = &a.m[0];
    const float* bm = &b.m[0];
    float* om = &o.m[0];
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += am[k * 4 + r] * bm[c * 4 + k];
            }
            om[c * 4 + r] = sum;
        }
    }
    return o;
}

// Perspective matrix built from unified core::Camera parameters
inline core::Mat4 makeProjectionFromCamera(const core::Camera& cam, float aspect) {
    float f = 1.0f / std::tan((cam.fovYdeg * core::kPi / 180.0f) * 0.5f);
    core::Mat4 r;
    std::memset(&r, 0, sizeof(r));
    float* m = &r.m[0];
    m[0]  = f / aspect;
    m[5]  = f;
    m[10] = (cam.farPlane + cam.nearPlane) / (cam.nearPlane - cam.farPlane);
    m[11] = -1.0f;
    m[14] = (2.0f * cam.farPlane * cam.nearPlane) / (cam.nearPlane - cam.farPlane);
    return r;
}

inline core::Mat4 makeViewProjFromScene(const core::SceneState& scene, int width, int height) {
    core::Mat4 view = core::matViewFromCamera(scene.camera);
    float aspect = static_cast<float>(width) / static_cast<float>(height);
    core::Mat4 proj = makeProjectionFromCamera(scene.camera, aspect);
    return mat4Mul(proj, view);
}

// Shaded vertex after vertex stage (clip space + world attributes)
struct ShadedVertex {
    Vec4 clipPos;        // clip space before perspective divide
    core::Vec3 worldPos; // world space for lighting
    core::Vec3 vNormal;  // world normal
    core::Vec3 vUv;      // .x = u, .y = v, .z reserved (matches core::TriVertex::uv)
    core::Vec3 vColor;   // linear RGB
    float invW = 0.0f;
    int objectId = core::OBJ_NONE;
};

// Fragment passed to Member C's shading/lighting/shadow stage
struct Fragment {
    int x = 0;
    int y = 0;
    float depth = 1.0f;  // [0,1], 1 = far
    core::Vec3 uv;       // perspective-correct interpolated, .x=u, .y=v
    core::Vec3 normal;
    core::Vec3 worldPos;
    core::Vec3 color;    // linear RGB
    float invW = 1.0f;
    int objectId = core::OBJ_NONE;
};

enum class CullMode {
    None,
    Back,
    Front
};

struct PipelineConfig {
    int viewportX = 0;
    int viewportY = 0;
    int viewportW = core::kRenderWidth;
    int viewportH = core::kRenderHeight;
    bool frontFaceCCW = true;
    CullMode cullMode = CullMode::Back;
    bool depthTestEnable = true;
    float depthBias = 0.0f;
};

struct FrameBuffer {
    int width = 0;
    int height = 0;
    std::vector<uint32_t> color; // 0xAARRGGBB
    std::vector<float> depth;    // 1.0f = far

    void resize(int w, int h) {
        width = w;
        height = h;
        color.assign(static_cast<size_t>(w) * h, 0xFF000000u);
        depth.assign(static_cast<size_t>(w) * h, 1.0f);
    }
    void clear(uint32_t colorVal = 0xFF000000u, float depthVal = 1.0f) {
        std::fill(color.begin(), color.end(), colorVal);
        std::fill(depth.begin(), depth.end(), depthVal);
    }
};

struct ClipLogInfo {
    bool clipped = false;
    Vec4 edgeStartClip;
    Vec4 edgeEndClip;
    Vec4 intersectClip;
    core::Vec3 uvStart;
    core::Vec3 uvEnd;
    core::Vec3 uvIntersect;
    int objectId = core::OBJ_NONE;
};

// Build triangle list ShadedVertex from unified SceneState for one object id.
inline std::vector<ShadedVertex> buildShadedVerticesFromScene(
    const core::SceneState& scene,
    core::ObjectId targetId,
    const core::Mat4& vp)
{
    std::vector<ShadedVertex> out;
    for (const core::Object& obj : scene.objects) {
        if (targetId != core::OBJ_NONE && obj.id != targetId) continue;
        if (obj.type != core::ShapeType::Mesh) continue;

        for (const core::Triangle& tri : obj.tris) {
            for (int k = 0; k < 3; ++k) {
                const core::TriVertex& tv = tri.v[k];
                ShadedVertex sv;
                sv.clipPos = mat4MulVec4(vp, Vec4(tv.pos, 1.0f));
                sv.worldPos = tv.pos;
                sv.vNormal = v3Normalize(tv.normal);
                sv.vUv = tv.uv;               // .x = u, .y = v
                sv.vColor = obj.mat.albedo;   // linear RGB base color
                sv.invW = (std::fabs(sv.clipPos.w) > 1e-8f) ? (1.0f / sv.clipPos.w) : 0.0f;
                sv.objectId = static_cast<int>(obj.id);
                out.push_back(sv);
            }
        }
    }
    return out;
}

} // namespace minihall
