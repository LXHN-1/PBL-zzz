// ============================================================================
//  src/raytrace/RayTracer.cpp  —  CPU 光追实现（负责人：D）
//  公式：射线求交（二次方程 / Möller–Trumbore）、针孔相机、
//        Blinn–Phong 直接光（与 C 的 shading 口径一致）、阴影射线、
//        一次镜面反射 R=I-2(I·N)N。
//  颜色：全程线性 RGB；写 PPM / 贴屏前使用 C 的 sRGB 分段传递函数。
// ============================================================================
#define _CRT_SECURE_NO_WARNINGS
#include "raytrace/RayTracer.h"
#include "shading/color_utils.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace pbl {

namespace {

constexpr float kInf = std::numeric_limits<float>::max();

// 逐分量乘：颜色调制 / 材质系数。
Vec3 mul(const Vec3& a, const Vec3& b) {
    return Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}

// ObjectId 调试模式的固定伪彩色。
Vec3 debugColor(int id) {
    switch (id) {
        case core::E1: return Vec3(0.90f, 0.20f, 0.20f);
        case core::E2: return Vec3(0.20f, 0.80f, 0.30f);
        case core::E3: return Vec3(1.00f, 0.55f, 0.10f);
        case core::S:  return Vec3(0.20f, 0.80f, 0.80f);
        case core::W:  return Vec3(0.20f, 0.40f, 0.95f);
        case core::B:  return Vec3(0.65f, 0.30f, 0.85f);
        case core::F:  return Vec3(0.45f, 0.45f, 0.45f);
        default:       return Vec3(0.0f, 0.0f, 0.0f);
    }
}

} // namespace

// CPU 纹理：repeat wrap + bilinear。
// v=0 对应图像底部，v=1 对应图像顶部；像素 row 0 视为图像顶行。
Vec3 sampleTexture(const core::Texture& tex, float u, float v) {
    if (tex.width <= 0 || tex.height <= 0 ||
        tex.pixels.size() < static_cast<size_t>(tex.width) * static_cast<size_t>(tex.height)) {
        return Vec3(1, 1, 1);
    }

    u = u - std::floor(u);
    v = v - std::floor(v);
    const float x = u * static_cast<float>(tex.width) - 0.5f;
    const float y = (1.0f - v) * static_cast<float>(tex.height) - 0.5f;
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const float fx = x - static_cast<float>(x0);
    const float fy = y - static_cast<float>(y0);

    auto at = [&tex](int px, int py) -> Vec3 {
        int wx = px % tex.width;
        int wy = py % tex.height;
        if (wx < 0) wx += tex.width;
        if (wy < 0) wy += tex.height;
        return tex.pixels[static_cast<size_t>(wy) * static_cast<size_t>(tex.width) + static_cast<size_t>(wx)];
    };

    const Vec3 c00 = at(x0, y0);
    const Vec3 c10 = at(x0 + 1, y0);
    const Vec3 c01 = at(x0, y0 + 1);
    const Vec3 c11 = at(x0 + 1, y0 + 1);
    const Vec3 c0 = c00 * (1.0f - fx) + c10 * fx;
    const Vec3 c1 = c01 * (1.0f - fx) + c11 * fx;
    return c0 * (1.0f - fy) + c1 * fy;
}

RayTracer::RayTracer(const core::SceneState& scene) : scene_(scene) {}

// 主射线：像素中心 -> NDC -> 相机基 -> 单位方向。
Ray RayTracer::makePrimaryRay(float px, float py, int w, int h) const {
    const core::Camera& cam = scene_.camera;
    const float aspect  = static_cast<float>(w) / static_cast<float>(h);
    const float nx      = (px + 0.5f) / static_cast<float>(w) * 2.0f - 1.0f;
    const float ny      = 1.0f - (py + 0.5f) / static_cast<float>(h) * 2.0f;
    const float tanHalf = std::tan(cam.fovYdeg * 0.5f * core::kPi / 180.0f);

    const Vec3 f = cam.forward.normalized();
    const Vec3 r = f.cross(cam.up).normalized();   // right = forward × up
    const Vec3 u = r.cross(f);                     // up'   = right × forward
    const Vec3 d = (f + r * (nx * aspect * tanHalf) + u * (ny * tanHalf)).normalized();
    return Ray(cam.pos, d);
}

// 射线-球：|o+t d-c|²=r²，d 已归一化。
bool RayTracer::intersectSphere(const Ray& ray, const Vec3& center, float radius,
                                float tMin, float tMax, HitRecord& rec) {
    const Vec3  oc   = ray.o - center;
    const float b    = oc.dot(ray.d);
    const float c0   = oc.dot(oc) - radius * radius;
    const float disc = b * b - c0;
    if (disc < 0.0f) return false;

    const float sq = std::sqrt(disc);
    float t = -b - sq;
    if (t <= tMin) {
        t = -b + sq;
        if (t <= tMin) return false;
    }
    if (t >= tMax) return false;

    rec.hit = true;
    rec.t = t;
    rec.P = ray.o + ray.d * t;
    Vec3 N = (rec.P - center).normalized();
    if (N.dot(ray.d) > 0.0f) N = -N;
    rec.N = N;
    rec.uv = Vec3(0, 0, 0);
    rec.baryU = rec.baryV = 0.0f;
    rec.primIndex = -1;
    return true;
}

// 射线-三角形：Möller–Trumbore；法线和 UV 都按重心坐标插值。
bool RayTracer::intersectTriangle(const Ray& ray, const core::Triangle& tri,
                                  int objectId, int objectIndex, int primIndex,
                                  float tMin, float tMax, HitRecord& rec) {
    const Vec3 v0 = tri.v[0].pos;
    const Vec3 v1 = tri.v[1].pos;
    const Vec3 v2 = tri.v[2].pos;
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;

    const Vec3  p   = ray.d.cross(e2);
    const float det = e1.dot(p);
    if (std::fabs(det) < 1e-8f) return false;
    const float invDet = 1.0f / det;

    const Vec3  tv = ray.o - v0;
    const float u  = tv.dot(p) * invDet;
    if (u < 0.0f || u > 1.0f) return false;

    const Vec3  q = tv.cross(e1);
    const float v = ray.d.dot(q) * invDet;
    if (v < 0.0f || u + v > 1.0f) return false;

    const float t = e2.dot(q) * invDet;
    if (t < tMin || t > tMax) return false;

    rec.hit = true;
    rec.t = t;
    rec.P = ray.o + ray.d * t;
    rec.baryU = u;
    rec.baryV = v;

    const Vec3 n0 = tri.v[0].normal;
    const Vec3 n1 = tri.v[1].normal;
    const Vec3 n2 = tri.v[2].normal;
    Vec3 N;
    const bool hasVNormal = (n0.length() + n1.length() + n2.length()) > 1e-6f;
    if (hasVNormal) {
        N = (n0 * (1.0f - u - v) + n1 * u + n2 * v).normalized();
        if (N.length() < 1e-6f) N = e1.cross(e2).normalized();
    } else {
        N = e1.cross(e2).normalized();
    }
    if (N.dot(ray.d) > 0.0f) N = -N;

    rec.N = N;
    rec.uv = tri.v[0].uv * (1.0f - u - v) + tri.v[1].uv * u + tri.v[2].uv * v;
    rec.objectId = objectId;
    rec.objectIndex = objectIndex;
    rec.primIndex = primIndex;
    return true;
}

// 场景最近交点：球/网格共用。
bool RayTracer::closestHit(const Ray& ray, float tMin, float tMax, HitRecord& rec) const {
    bool any = false;
    float best = tMax;
    HitRecord tmp;

    for (int oi = 0; oi < static_cast<int>(scene_.objects.size()); ++oi) {
        const core::Object& obj = scene_.objects[static_cast<size_t>(oi)];
        if (obj.type == core::ShapeType::Sphere) {
            if (intersectSphere(ray, obj.sphereCenter, obj.sphereRadius, tMin, best, tmp)) {
                tmp.objectId = obj.id;
                tmp.objectIndex = oi;
                tmp.primIndex = -1;
                rec = tmp;
                best = tmp.t;
                any = true;
            }
        } else {
            for (int ti = 0; ti < static_cast<int>(obj.tris.size()); ++ti) {
                if (intersectTriangle(ray, obj.tris[static_cast<size_t>(ti)], obj.id, oi, ti,
                                      tMin, best, tmp)) {
                    rec = tmp;
                    best = tmp.t;
                    any = true;
                }
            }
        }
    }

    if (!any) rec.hit = false;
    return any;
}

// 阴影射线：从 P+N*kSelfEps 朝灯走，区间 (kEps, lightDist-kSelfEps)。
bool RayTracer::occluded(const Vec3& shadowOrigin, const Vec3& L, float lightDist) const {
    if (lightDist <= core::kSelfEps + core::kEps) return false;
    HitRecord tmp;
    return closestHit(Ray(shadowOrigin, L), core::kEps, lightDist - core::kSelfEps, tmp);
}

// 材质基色 / 纹理颜色（若指定了 textureIndex）。
Vec3 RayTracer::albedoAt(const HitRecord& rec, const core::Material& m) const {
    if (m.textureIndex >= 0 &&
        m.textureIndex < static_cast<int>(scene_.textures.size())) {
        const core::Texture& tex = scene_.textures[static_cast<size_t>(m.textureIndex)];
        return mul(m.albedo, sampleTexture(tex, rec.uv.x, rec.uv.y));
    }
    return m.albedo;
}

// 按 C 的 shading 口径做直接光：
//   baseColor      <- core::Material::albedo（有纹理时再乘纹理）
//   specularColor  <- core::Material::ks
//   shininess      <- core::Material::shininess
//   ambientStrength<- core::SceneState::ambient.x（C 的 Light 是逐灯 scalar，
//                     A 的 SceneState 只有全局 Vec3 ambient，暂取 x 分量；
//                     单灯场景把 scene.ambient 设成 (strength,strength,strength)）
//   light.color    <- core::Light::color（C 的 Light 没有 intensity 字段，暂忽略 intensity）
// 高光使用 Blinn 半程向量 H=normalize(L+V)，与 C 的 flat_shading 一致。
Vec3 RayTracer::shadeDirect(const HitRecord& rec, const Vec3& V, bool withShadows) const {
    const core::Material& m = scene_.objects[static_cast<size_t>(rec.objectIndex)].mat;
    const Vec3 base = albedoAt(rec, m);
    const float ambientStrength = scene_.ambient.x;
    Vec3 out(0, 0, 0);

    for (const core::Light& li : scene_.lights) {
        // C 的 ambient 是每盏灯一项：baseColor * light.color * ambientStrength。
        out += mul(base, li.color) * ambientStrength;

        const Vec3  toL = li.pos - rec.P;
        const float dist = toL.length();
        if (dist < core::kEps) continue;
        const Vec3  L = toL * (1.0f / dist);
        const float ndl = rec.N.dot(L);
        if (ndl <= 0.0f) continue;

        if (withShadows && occluded(rec.P + rec.N * core::kSelfEps, L, dist)) continue;

        // C 的 diffuse：baseColor * light.color * (N·L)。
        out += mul(base, li.color) * ndl;

        // C 的 specular：specularColor * light.color * (N·H)^shininess。
        const Vec3  H   = (L + V).normalized();
        const float ndh = std::max(0.0f, rec.N.dot(H));
        const float shininess = std::max(m.shininess, 1.0f);
        if (ndh > 0.0f) {
            out += mul(m.ks, li.color) * std::pow(ndh, shininess);
        }
    }
    return out;
}

// 直接光关闭时只保留 C 口径的 ambient（每盏灯一项）。
Vec3 RayTracer::ambientOnly(const HitRecord& rec, const core::Material& m) const {
    const Vec3 base = albedoAt(rec, m);
    const float ambientStrength = scene_.ambient.x;
    Vec3 out(0, 0, 0);
    for (const core::Light& li : scene_.lights) {
        out += mul(base, li.color) * ambientStrength;
    }
    return out;
}

// 单条主射线：调试模式 / Lit；Lit 下镜面物体可选一次反射。
Vec3 RayTracer::tracePrimary(const Ray& ray, const RenderOptions& opt, ReflectionLog* log) const {
    if (log) *log = ReflectionLog{};

    HitRecord rec;
    if (!closestHit(ray, core::kEps, kInf, rec)) return scene_.background;

    const core::Object& obj = scene_.objects[static_cast<size_t>(rec.objectIndex)];
    const core::Material& m = obj.mat;

    if (opt.mode == ShadeMode::GeoNormal) return rec.N * 0.5f + Vec3(0.5f, 0.5f, 0.5f);
    if (opt.mode == ShadeMode::ObjectId)  return debugColor(rec.objectId);
    if (opt.mode == ShadeMode::Albedo)    return albedoAt(rec, m);

    const Vec3 V = -ray.d;
    const Vec3 local = opt.enableDirect
        ? shadeDirect(rec, V, opt.enableShadows)
        : ambientOnly(rec, m);
    Vec3 result = local;

    if (m.isMirror && m.reflectivity > 0.0f) {
        const Vec3 I = ray.d;
        const Vec3 R = reflect(I, rec.N);
        const Ray secRay(rec.P + rec.N * core::kSelfEps, R);
        HitRecord rec2;
        Vec3 reflected = scene_.background;
        if (closestHit(secRay, core::kEps, kInf, rec2)) {
            reflected = shadeDirect(rec2, -R, opt.enableShadows);
        }
        if (opt.enableIndirect) {
            result = local * (1.0f - m.reflectivity) + reflected * m.reflectivity;
        }
        if (log) {
            log->valid = true;
            log->I = I;
            log->N = rec.N;
            log->INdot = I.dot(rec.N);
            log->R = R;
            log->hitObjectId = rec2.hit ? rec2.objectId : core::OBJ_NONE;
            log->tSecondary = rec2.hit ? rec2.t : 0.0f;
            log->rgbLocal = local;
            log->rgbReflected = reflected;
            log->rgbFinal = result;
        }
    }
    return result;
}

// 渲染整帧：线性 RGB，行 0 在图像顶部。
void RayTracer::render(Framebuffer& fb, const RenderOptions& opt) const {
    fb.resize(opt.width, opt.height);
    for (int y = 0; y < opt.height; ++y) {
        for (int x = 0; x < opt.width; ++x) {
            const Ray r = makePrimaryRay(static_cast<float>(x), static_cast<float>(y),
                                         opt.width, opt.height);
            fb.at(x, y) = tracePrimary(r, opt, nullptr);
        }
    }
}

// 写 P6 PPM；写前复用 C 的 sRGB 分段传递函数，与光栅化显示口径一致。
bool writePPM(const std::string& path, const Framebuffer& fb) {
    std::FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    std::fprintf(fp, "P6\n%d %d\n255\n", fb.w, fb.h);
    for (size_t i = 0; i < fb.pix.size(); ++i) {
        const Vec3 c = fb.pix[i];
        const unsigned char rgb[3] = {
            static_cast<unsigned char>(std::lround(shading::linearToSrgb(c.x) * 255.0f)),
            static_cast<unsigned char>(std::lround(shading::linearToSrgb(c.y) * 255.0f)),
            static_cast<unsigned char>(std::lround(shading::linearToSrgb(c.z) * 255.0f))
        };
        std::fwrite(rgb, 1, 3, fp);
    }
    std::fclose(fp);
    return true;
}

} // namespace pbl
