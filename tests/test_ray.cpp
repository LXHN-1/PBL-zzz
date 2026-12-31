// ============================================================================
//  tests/test_ray.cpp  —  D 的 raytrace 全套自测
//  覆盖：球/三角求交、反射、主射线、Blinn 直接光（C 口径）、阴影、一次镜面反射、
//        纹理采样、ReflectionLog。
//  说明：合成场景里 E1 暂用 ShapeType::Sphere 仅测试球求交；正式场景按
//        A 的标准 E1 是 OBJ 三角网格。
// ============================================================================
#define _CRT_SECURE_NO_WARNINGS
#include "raytrace/RayTracer.h"
#include "shading/texture.h"

#include <cmath>
#include <cstdio>

using namespace pbl;
using core::Vec3;

static int g_fail = 0;

static void check(bool ok, const char* name, const char* detail = "") {
    std::printf("[%s] %-58s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) ++g_fail;
}
static bool nearf(float a, float b, float tol = 1e-4f) { return std::fabs(a - b) <= tol; }
static bool near3(const Vec3& a, const Vec3& b, float tol = 1e-4f) {
    return nearf(a.x, b.x, tol) && nearf(a.y, b.y, tol) && nearf(a.z, b.z, tol);
}

static core::Triangle makeTriangle(const Vec3& v0, const Vec3& v1, const Vec3& v2,
                                   const Vec3& n = Vec3(0, 0, 0)) {
    core::Triangle t;
    t.v[0].pos = v0; t.v[0].normal = n; t.v[0].uv = Vec3(0, 0, 0);
    t.v[1].pos = v1; t.v[1].normal = n; t.v[1].uv = Vec3(0, 0, 0);
    t.v[2].pos = v2; t.v[2].normal = n; t.v[2].uv = Vec3(0, 0, 0);
    return t;
}

int main() {
    // ---------------- 求交 ----------------
    {
        HitRecord rec;
        bool hit = RayTracer::intersectSphere(
            Ray(Vec3(0, 0, 0), Vec3(0, 0, -1)), Vec3(0, 0, -3), 1.0f,
            core::kEps, 1e30f, rec);
        check(hit && nearf(rec.t, 2.0f) && near3(rec.N, Vec3(0, 0, 1)), "sphere: front hit");

        hit = RayTracer::intersectSphere(
            Ray(Vec3(0, 0, 0), Vec3(0, 0, -1)), Vec3(0, 1, -3), 1.0f,
            core::kEps, 1e30f, rec);
        check(hit && nearf(rec.t, 3.0f), "sphere: tangent t=3");

        hit = RayTracer::intersectSphere(
            Ray(Vec3(0, 0, 0), Vec3(0, 0, -1)), Vec3(0, 2, -3), 1.0f,
            core::kEps, 1e30f, rec);
        check(!hit, "sphere: miss");

        hit = RayTracer::intersectSphere(
            Ray(Vec3(0, 0, 0), Vec3(0, 0, -1)), Vec3(0, 0, 0), 2.0f,
            core::kEps, 1e30f, rec);
        check(hit && nearf(rec.t, 2.0f) && near3(rec.N, Vec3(0, 0, 1)),
              "sphere: inside takes larger root and flips N");
    }
    {
        const core::Triangle tri = makeTriangle(
            Vec3(0, 0, -3), Vec3(1, 0, -3), Vec3(0, 1, -3));
        HitRecord rec;
        bool hit = RayTracer::intersectTriangle(
            Ray(Vec3(0.2f, 0.2f, 0), Vec3(0, 0, -1)), tri, core::E3, 1, 0,
            core::kEps, 1e30f, rec);
        check(hit && nearf(rec.t, 3.0f) && nearf(rec.baryU, 0.2f) &&
                  nearf(rec.baryV, 0.2f) && near3(rec.N, Vec3(0, 0, 1)),
              "triangle: Möller–Trumbore hit");

        hit = RayTracer::intersectTriangle(
            Ray(Vec3(0.8f, 0.8f, 0), Vec3(0, 0, -1)), tri, core::E3, 1, 0,
            core::kEps, 1e30f, rec);
        check(!hit, "triangle: outside rejected");

        hit = RayTracer::intersectTriangle(
            Ray(Vec3(0.2f, 0.2f, 0), Vec3(1, 0, 0)), tri, core::E3, 1, 0,
            core::kEps, 1e30f, rec);
        check(!hit, "triangle: parallel rejected");

        hit = RayTracer::intersectTriangle(
            Ray(Vec3(0.2f, 0.2f, 0), Vec3(0, 0, 1)), tri, core::E3, 1, 0,
            core::kEps, 1e30f, rec);
        check(!hit, "triangle: behind origin rejected");
    }

    // ---------------- 反射 ----------------
    {
        const Vec3 R = reflect(Vec3(1, -1, 0).normalized(), Vec3(0, 1, 0));
        check(near3(R, Vec3(1, 1, 0).normalized()), "reflect: 45-degree");
        const Vec3 R2 = reflect(Vec3(0, 0, -1), Vec3(0.6f, 0, 0.8f).normalized());
        check(near3(R2, Vec3(0.96f, 0, 0.28f).normalized(), 1e-4f),
              "reflect: N=(0.6,0,0.8)");
    }

    // ---------------- 主射线 ----------------
    {
        core::SceneState sc;
        sc.camera.pos = Vec3(0, 1.6f, 0);
        sc.camera.forward = Vec3(0, 0, -1);
        sc.camera.up = Vec3(0, 1, 0);
        sc.camera.fovYdeg = 90.0f;
        RayTracer rt(sc);
        const Ray r = rt.makePrimaryRay(0.0f, 0.0f, 2, 2);
        check(near3(r.d, Vec3(-0.5f, 0.5f, -1.0f).normalized(), 1e-5f) &&
                  nearf(r.d.length(), 1.0f, 1e-6f),
              "primary ray: 2x2 fovY=90");
    }

    // ---------------- 合成场景：直接光 + 一次镜面反射 ----------------
    {
        core::SceneState sc;
        sc.ambient = Vec3(0.1f, 0.1f, 0.1f);
        sc.camera.pos = Vec3(0, 1, 3);
        sc.camera.forward = Vec3(0, 0, -1);

        core::Object e1;
        e1.id = core::E1;
        e1.type = core::ShapeType::Sphere;
        e1.sphereCenter = Vec3(0, 1, 0);
        e1.sphereRadius = 1.0f;
        e1.mat.albedo = Vec3(0.9f, 0.9f, 0.9f);
        e1.mat.ka = Vec3(0.2f, 0.2f, 0.2f);
        e1.mat.kd = Vec3(0.7f, 0.7f, 0.7f);
        e1.mat.ks = Vec3(0.3f, 0.3f, 0.3f);
        e1.mat.shininess = 32.0f;
        e1.mat.reflectivity = 0.5f;
        e1.mat.isMirror = true;

        core::Object e3;
        e3.id = core::E3;
        e3.type = core::ShapeType::Mesh;
        e3.tris.push_back(makeTriangle(
            Vec3(2, 0, -1), Vec3(2, 2, -1), Vec3(2, 0, 3)));
        e3.mat.albedo = Vec3(1.0f, 0.5f, 0.1f);
        e3.mat.ka = Vec3(0.2f, 0.2f, 0.2f);
        e3.mat.kd = Vec3(0.8f, 0.8f, 0.8f);
        e3.mat.ks = Vec3(0, 0, 0);
        e3.mat.shininess = 1.0f;

        sc.objects.push_back(e1);
        sc.objects.push_back(e3);
        sc.lights.push_back(core::Light{Vec3(0, 4, 2), Vec3(1, 1, 1), 1.0f});

        RayTracer rt(sc);
        const Ray r(Vec3(0, 1, 3), Vec3(0.6f, 0, -2.2f));

        RenderOptions off;
        off.mode = ShadeMode::Lit;
        off.enableDirect = true;
        off.enableShadows = true;
        off.enableIndirect = false;
        RenderOptions on = off;
        on.enableIndirect = true;

        ReflectionLog logOff, logOn;
        const Vec3 cOff = rt.tracePrimary(r, off, &logOff);
        const Vec3 cOn = rt.tracePrimary(r, on, &logOn);

        check(logOff.valid && logOn.valid, "indirect: log valid on mirror");
        check(logOn.INdot < 0.0f, "indirect: I·N < 0");
        check(near3(logOn.R, Vec3(0.99985f, 0, 0.01754f), 3e-3f),
              "indirect: reflection direction R");
        check(logOn.hitObjectId == core::E3, "indirect: secondary ray hits E3");
        check(nearf(logOn.tSecondary, 1.40f, 0.02f), "indirect: t secondary ~1.40");
        check(logOn.rgbReflected.x > 0 && logOn.rgbReflected.y > 0,
              "indirect: reflected radiance nonzero");
        check(near3(cOff, logOff.rgbLocal, 1e-6f),
              "indirect OFF: final == local");
        check(near3(cOn, logOn.rgbLocal * 0.5f + logOn.rgbReflected * 0.5f, 1e-5f),
              "indirect ON: final == (1-k)*local + k*reflected");
        check(!near3(cOn, cOff, 1e-3f), "indirect ON and OFF differ");

        // 按 C 的 shading 口径（baseColor/specularColor/Blinn/ambientStrength）手算。
        check(near3(logOn.rgbLocal, Vec3(0.2543f, 0.2543f, 0.2543f), 2e-3f),
              "direct light: local ~0.2543 gray (C shading)");
        check(near3(logOn.rgbReflected, Vec3(0.6274f, 0.3137f, 0.0627f), 3e-3f),
              "direct light: reflected E3 orange (C shading)");

        std::printf("    [data] R=(%.4f,%.4f,%.4f) hitId=%d t=%.4f\n",
                    logOn.R.x, logOn.R.y, logOn.R.z, logOn.hitObjectId,
                    logOn.tSecondary);
        std::printf("    [data] local=(%.4f,%.4f,%.4f) refl=(%.4f,%.4f,%.4f) on=(%.4f,%.4f,%.4f)\n",
                    logOn.rgbLocal.x, logOn.rgbLocal.y, logOn.rgbLocal.z,
                    logOn.rgbReflected.x, logOn.rgbReflected.y, logOn.rgbReflected.z,
                    cOn.x, cOn.y, cOn.z);
    }

    // ---------------- 阴影射线 ----------------
    {
        core::SceneState sc;
        sc.ambient = Vec3(0.1f, 0.1f, 0.1f);

        core::Object plane;
        plane.id = core::F;
        plane.type = core::ShapeType::Mesh;
        plane.tris.push_back(makeTriangle(
            Vec3(-1, -1, 0), Vec3(1, -1, 0), Vec3(0, 1, 0)));
        plane.mat.albedo = Vec3(1, 1, 1);
        plane.mat.ka = Vec3(0.1f, 0.1f, 0.1f);
        plane.mat.kd = Vec3(0.8f, 0.8f, 0.8f);
        plane.mat.ks = Vec3(0, 0, 0);

        core::Object blocker;
        blocker.id = core::B;
        blocker.type = core::ShapeType::Sphere;
        blocker.sphereCenter = Vec3(0, 0, 0.5f);
        blocker.sphereRadius = 0.2f;

        sc.objects.push_back(plane);
        sc.objects.push_back(blocker);
        sc.lights.push_back(core::Light{Vec3(0, 0, 1), Vec3(1, 1, 1), 1.0f});

        RayTracer rt(sc);
        // 相机从侧面看 P=(0,0,0)，主射线不穿过灯前的遮挡球。
        const Ray r(Vec3(2, 0, 2), Vec3(-2, 0, -2));
        RenderOptions opt;
        opt.mode = ShadeMode::Lit;
        opt.enableDirect = true;
        opt.enableIndirect = false;

        opt.enableShadows = false;
        const Vec3 lit = rt.tracePrimary(r, opt);
        opt.enableShadows = true;
        const Vec3 shadowed = rt.tracePrimary(r, opt);
        std::printf("    [data] shadow lit=(%.4f,%.4f,%.4f) shadowed=(%.4f,%.4f,%.4f)\n",
                    lit.x, lit.y, lit.z, shadowed.x, shadowed.y, shadowed.z);
        check(lit.x > 0.5f, "shadow OFF: floor receives direct light");
        check(near3(shadowed, Vec3(0.1f, 0.1f, 0.1f), 2e-3f),
              "shadow ON: blocker between P and light removes direct light");
    }

    // ---------------- 纹理采样 + Albedo 模式 ----------------
    {
        core::Texture tex;
        tex.width = 2;
        tex.height = 2;
        // row 0 = 图像顶行；row 1 = 底行
        tex.pixels = {
            Vec3(1, 0, 0), Vec3(0, 1, 0),
            Vec3(0, 0, 1), Vec3(1, 1, 1)
        };
        const Vec3 c = shading::sampleTexture(tex, 0.25f, 0.75f);
        check(near3(c, Vec3(1, 0, 0), 1e-5f), "sampleTexture: row0/top, bilinear at texel center");
        const Vec3 cw = shading::sampleTexture(tex, 1.25f, 0.75f);
        check(near3(cw, c, 1e-5f), "sampleTexture: repeat wrap");

        core::SceneState sc;
        sc.camera.pos = Vec3(0, 0, 2);
        sc.camera.forward = Vec3(0, 0, -1);
        core::Object o;
        o.id = core::E3;
        o.type = core::ShapeType::Mesh;
        o.mat.albedo = Vec3(1, 1, 1);
        o.mat.textureIndex = 0;
        core::Triangle t;
        t.v[0].pos = Vec3(-1, -1, 0); t.v[0].uv = Vec3(0, 0, 0);
        t.v[1].pos = Vec3( 1, -1, 0); t.v[1].uv = Vec3(1, 0, 0);
        t.v[2].pos = Vec3( 0,  1, 0); t.v[2].uv = Vec3(0.5f, 1, 0);
        o.tris.push_back(t);
        sc.objects.push_back(o);
        sc.textures.push_back(tex);

        RayTracer rt(sc);
        RenderOptions opt;
        opt.mode = ShadeMode::Albedo;
        const Ray r = rt.makePrimaryRay(20, 20, 40, 40);
        const Vec3 col = rt.tracePrimary(r, opt);
        check(col.x >= 0 && col.y >= 0 && col.z >= 0 &&
                  (col.x != o.mat.albedo.x || col.y != o.mat.albedo.y || col.z != o.mat.albedo.z),
              "Albedo mode: textured hit samples texture");

        opt.width = 32;
        opt.height = 24;
        Framebuffer fb;
        rt.render(fb, opt);
        check(fb.w == 32 && fb.h == 24 && fb.pix.size() == 32u * 24u,
              "render: framebuffer size");
        const bool wrote = writePPM("ray_test.ppm", fb);
        std::FILE* fp = wrote ? std::fopen("ray_test.ppm", "rb") : nullptr;
        check(wrote && fp != nullptr, "writePPM: file created");
        if (fp) std::fclose(fp);
        std::remove("ray_test.ppm");
    }

    std::printf("\n%s (%d failed)\n",
                g_fail == 0 ? "ALL RAY TESTS PASSED" : "SOME RAY TESTS FAILED", g_fail);
    return g_fail == 0 ? 0 : 1;
}
