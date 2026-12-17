#pragma once
#include <cmath>
#include <cstring>
#include <cstdint>
#include <vector>
#include <array>
#include <algorithm>

namespace minihall {

constexpr float PI = 3.14159265358979323846f;
inline float radians(float deg) { return deg * (PI / 180.0f); }

struct Vec2 {
    float x = 0.0f, y = 0.0f;
    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}
    Vec2 operator+(const Vec2& o) const { return Vec2(x + o.x, y + o.y); }
    Vec2 operator-(const Vec2& o) const { return Vec2(x - o.x, y - o.y); }
    Vec2 operator*(float s) const { return Vec2(x * s, y * s); }
};

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator*(const Vec3& o) const { return Vec3(x * o.x, y * o.y, z * o.z); }
    Vec3 operator/(float s) const { float inv = 1.0f / s; return Vec3(x * inv, y * inv, z * inv); }
};

inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
inline float length(const Vec3& v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalize(const Vec3& v) {
    float len = length(v);
    return len > 1e-8f ? v / len : Vec3(0.0f, 0.0f, 0.0f);
}

struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
    Vec4() = default;
    Vec4(float x_, float y_, float z_, float w_ = 1.0f) : x(x_), y(y_), z(z_), w(w_) {}
    Vec4(const Vec3& v, float w_ = 1.0f) : x(v.x), y(v.y), z(v.z), w(w_) {}
    Vec3 xyz() const { return Vec3(x, y, z); }
    Vec4 operator+(const Vec4& o) const { return Vec4(x + o.x, y + o.y, z + o.z, w + o.w); }
    Vec4 operator-(const Vec4& o) const { return Vec4(x - o.x, y - o.y, z - o.z, w - o.w); }
    Vec4 operator*(float s) const { return Vec4(x * s, y * s, z * s, w * s); }
};

struct Mat4 {
    float m[16]; // column-major
    Mat4() { std::memset(m, 0, sizeof(m)); }
    static Mat4 identity() {
        Mat4 r;
        r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
        return r;
    }
    static Mat4 perspective(float fovyDeg, float aspect, float zNear, float zFar) {
        float f = 1.0f / std::tan(radians(fovyDeg) * 0.5f);
        Mat4 r;
        r.m[0] = f / aspect;
        r.m[5] = f;
        r.m[10] = (zFar + zNear) / (zNear - zFar);
        r.m[11] = -1.0f;
        r.m[14] = (2.0f * zFar * zNear) / (zNear - zFar);
        return r;
    }
    static Mat4 lookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
        Vec3 f = normalize(center - eye);
        Vec3 s = normalize(cross(f, up));
        Vec3 u = cross(s, f);
        Mat4 r = identity();
        r.m[0] = s.x;  r.m[4] = s.y;  r.m[8]  = s.z;  r.m[12] = -dot(s, eye);
        r.m[1] = u.x;  r.m[5] = u.y;  r.m[9]  = u.z;  r.m[13] = -dot(u, eye);
        r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z; r.m[14] =  dot(f, eye);
        return r;
    }
    Mat4 operator*(const Mat4& b) const {
        Mat4 o;
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r) {
                float sum = 0.0f;
                for (int k = 0; k < 4; ++k) sum += m[k * 4 + r] * b.m[c * 4 + k];
                o.m[c * 4 + r] = sum;
            }
        return o;
    }
    Vec4 operator*(const Vec4& v) const {
        return Vec4(
            m[0]*v.x + m[4]*v.y + m[8]*v.z  + m[12]*v.w,
            m[1]*v.x + m[5]*v.y + m[9]*v.z  + m[13]*v.w,
            m[2]*v.x + m[6]*v.y + m[10]*v.z + m[14]*v.w,
            m[3]*v.x + m[7]*v.y + m[11]*v.z + m[15]*v.w);
    }
};

struct ShadedVertex {
    Vec4 clipPos;      // clip space before perspective divide
    Vec3 worldPos;     // world space for lighting
    Vec3 vNormal;      // world normal
    Vec2 vUv;
    Vec3 vColor;
    float invW = 0.0f;
};

struct Fragment {
    int x = 0;
    int y = 0;
    float depth = 1.0f; // [0,1], 1 = far
    Vec2 uv;
    Vec3 normal;
    Vec3 worldPos;
    Vec3 color;
    float invW = 1.0f;
};

enum class CullMode {
    None,
    Back,
    Front
};

struct PipelineConfig {
    int viewportX = 0;
    int viewportY = 0;
    int viewportW = 800;
    int viewportH = 600;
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
    Vec2 uvStart;
    Vec2 uvEnd;
    Vec2 uvIntersect;
};

} // namespace minihall
