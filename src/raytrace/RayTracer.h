// ============================================================================
//  src/raytrace/RayTracer.h  —  CPU 光追模块（负责人：D）
//  联调：只读 core::SceneState（A 冻结）；网格/相机沿用 core 标准。
//  功能：主射线、射线-球、射线-三角形、最近交点、直接光（含阴影射线）、
//        一次镜面间接光、ReflectionLog、纹理采样、调试模式、PPM 输出。
//  说明：不 include OpenGL/GLUT；输出为 CPU 内存中的线性 RGB 帧缓冲。
// ============================================================================
#ifndef PBL_RAYTRACER_H
#define PBL_RAYTRACER_H

#include "core/SceneState.h"

#include <string>
#include <vector>

namespace pbl {

using core::Vec3;

// ---------------- 基本几何 ----------------
struct Ray {
    Vec3 o;   // 起点
    Vec3 d;   // 单位方向；t 即欧氏距离

    Ray() = default;
    Ray(const Vec3& o_, const Vec3& d_) : o(o_), d(d_.normalized()) {}
};

// 反射方向：R = I - 2(I·N)N。I 是入射方向（指向表面），N 为单位法线。
inline Vec3 reflect(const Vec3& I, const Vec3& N) {
    return I - N * (2.0f * I.dot(N));
}

// 显示前 gamma 编码（线性 RGB -> 显示 RGB），只在写 PPM / 贴屏前调用。
Vec3 gammaEncode(const Vec3& linear, float gamma = 2.2f);

// ---------------- 渲染接口 ----------------
enum class ShadeMode {
    Lit,        // 直接光（+ 可选一次镜面间接光）
    GeoNormal,  // 法线可视化：N*0.5 + 0.5
    ObjectId,   // 物体 ID 伪彩色，便于和光栅化轮廓 diff
    Albedo      // 材质基色 / 纹理，不含光照
};

struct RenderOptions {
    int       width  = core::kRenderWidth;
    int       height = core::kRenderHeight;
    ShadeMode mode   = ShadeMode::GeoNormal;
    bool enableDirect   = true;   // 直接光
    bool enableIndirect = false;  // 一次镜面反射间接光（实验③开关）
    bool enableShadows  = true;   // 阴影射线
};

// 线性 RGB 帧缓冲；行 0 = 图像最上一行，与 PPM 存储顺序一致。
struct Framebuffer {
    int w = 0, h = 0;
    std::vector<Vec3> pix;

    void resize(int w_, int h_) {
        w = w_;
        h = h_;
        pix.assign(static_cast<size_t>(w) * static_cast<size_t>(h), Vec3(0, 0, 0));
    }
    Vec3&       at(int x, int y)       { return pix[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)]; }
    const Vec3& at(int x, int y) const { return pix[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)]; }
};

// 一次求交的结果。N 统一翻到与入射射线相对的一侧。
struct HitRecord {
    bool  hit = false;
    float t = 0.0f;
    int   objectId = core::OBJ_NONE;
    int   objectIndex = -1;
    int   primIndex = -1;
    Vec3  P;                        // 命中点
    Vec3  N;                        // 单位着色法线（朝向射线来侧）
    Vec3  uv;                       // 三角形命中时的重心插值 UV
    float baryU = 0.0f, baryV = 0.0f;
};

// 实验③ 必留证据：对某条主射线的一次镜面反射记录（无论开关都会填）。
struct ReflectionLog {
    bool  valid = false;            // 主射线是否命中镜面材质
    Vec3  I;                        // 入射方向（主射线方向，单位）
    Vec3  N;                        // 表面单位法线
    float INdot = 0.0f;             // I·N（应为负）
    Vec3  R;                        // 反射方向 R = I - 2(I·N)N
    int   hitObjectId = core::OBJ_NONE;
    float tSecondary = 0.0f;
    Vec3  rgbLocal;                 // 接收点局部直接光（线性 RGB）
    Vec3  rgbReflected;             // 次射线命中点的直接光（线性 RGB）
    Vec3  rgbFinal;                 // 混合后的最终颜色（线性 RGB）
};

class RayTracer {
public:
    explicit RayTracer(const core::SceneState& scene);  // 只读引用，不复制场景

    // 主射线：针孔相机模型；像素 (0,0) 在图像左上角，采样点取像素中心。
    Ray makePrimaryRay(float px, float py, int w, int h) const;

    // 射线-球：二次方程；球内时取大根；法线翻向射线来侧。
    static bool intersectSphere(const Ray& ray, const Vec3& center, float radius,
                                float tMin, float tMax, HitRecord& rec);

    // 射线-三角形：Möller–Trumbore；命中后做顶点法线/UV 的重心插值。
    static bool intersectTriangle(const Ray& ray, const core::Triangle& tri,
                                  int objectId, int objectIndex, int primIndex,
                                  float tMin, float tMax, HitRecord& rec);

    // 场景最近交点。
    bool closestHit(const Ray& ray, float tMin, float tMax, HitRecord& rec) const;

    // 局部直接光：ambient + 各灯 diffuse/specular，含可选阴影射线；返回线性 RGB。
    Vec3 shadeDirect(const HitRecord& rec, const Vec3& V, bool withShadows) const;

    // 单条主射线：调试模式 / Lit 模式；镜面物体可选一次反射；log 可为空。
    Vec3 tracePrimary(const Ray& ray, const RenderOptions& opt, ReflectionLog* log = nullptr) const;

    // 渲染整帧（线性 RGB；不在这里做 gamma）。
    void render(Framebuffer& fb, const RenderOptions& opt) const;

private:
    bool occluded(const Vec3& shadowOrigin, const Vec3& L, float lightDist) const;
    Vec3 albedoAt(const HitRecord& rec, const core::Material& m) const;

    const core::SceneState& scene_;   // 只读
};

// CPU 纹理采样：线性 RGB 纹理；repeat wrap + bilinear。
// UV 约定：u 向右、v 向上；像素数据按行优先、row 0 在图像最上方。
Vec3 sampleTexture(const core::Texture& tex, float u, float v);

// 写二进制 PPM（P6）：内部做 gamma 编码并 clamp 到 [0,255]。
bool writePPM(const std::string& path, const Framebuffer& fb);

} // namespace pbl

#endif // PBL_RAYTRACER_H
