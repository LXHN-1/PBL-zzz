// SceneState.h —— 负责人：何植涛（成员A，几何与曲面 / src/core）
// 全组唯一场景标准（数据层）。B/C/D 只读这一份场景，不得再建第二套相机/灯光/物体。
//
// 坐标约定（冻结，全组一致）：
//   右手系，y 向上，x 向东为正，z 向南为正；单位：米。
//   展厅 x ∈ [0,12]，z ∈ [0,8]；相机高 1.6 m，主灯高 3.5 m。
//   南墙展板 W 在 z = 8（不是 z = -1）。
//
// 颜色约定：所有颜色字段均为【线性 RGB】；显示前的 gamma 编码不在数据层做。
// 本文件不 include OpenGL/GLUT，不含渲染算法、窗口逻辑或场景遍历。
#ifndef CORE_SCENESTATE_H
#define CORE_SCENESTATE_H

#include "math3d.h"
#include <string>
#include <vector>

namespace core {

// ---------- 全局常量（冻结，不在各模块再写一份默认值） ----------
constexpr float kHallWidth  = 12.0f;   // 展厅 x 方向长度（米）
constexpr float kHallDepth  = 8.0f;    // 展厅 z 方向长度（米）
constexpr float kCameraHeight = 1.6f;  // 相机离地高度（米）
constexpr float kLightHeight  = 3.5f;  // 主灯离地高度（米）
constexpr int   kRenderWidth  = 320;   // 光追/对照分辨率宽
constexpr int   kRenderHeight = 240;    // 光追/对照分辨率高
constexpr float kDefaultFovYdeg = 60.0f;
constexpr float kDefaultNear    = 0.1f;
constexpr float kDefaultFar     = 50.0f;
// 阴影偏移量：单位（光源空间距离 还是 标准化深度）由 A 与 C 共同冻结；
// 单位确定前，任何模块都不要把它悄悄当"深度图偏移"使用。
constexpr float kShadowBias = 0.05f;

// ---------- 物体编号（冻结；要改必须先通知 B/C/D） ----------
enum ObjectId : int {
    OBJ_NONE = 0,
    E1 = 1,   // 镜面球（按 OBJ 三角网格进入场景，见下方说明）
    E2 = 2,   // 茶壶（OBJ）
    E3 = 3,   // 小立方体（OBJ，兼挡光物候选）
    S  = 4,   // Bézier 展台（自编曲面）
    W  = 5,   // 南墙棋盘格展板（z = 8）
    B  = 6,   // 可移动挡光物
    F  = 7,   // 地面（接影面）
};

// 物体几何类型
enum class ShapeType {
    Mesh,    // 三角网格（OBJ 或曲面采样）
    Sphere,  // 解析球：仅供 D 的射线-球单元测试；不作为 E1 的第二套数据
};

// ---------- 材质（颜色为线性 RGB；纹理索引 -1 表示纯色） ----------
struct Material {
    Vec3  albedo      = Vec3(0.8f, 0.8f, 0.8f); // 固有色（线性 RGB）
    Vec3  ka          = Vec3(1, 1, 1);           // 环境光系数
    Vec3  kd          = Vec3(1, 1, 1);           // 漫反射系数
    Vec3  ks          = Vec3(0, 0, 0);         // 镜面反射系数
    float shininess   = 32.0f;                   // Phong 光泽度
    float reflectivity= 0.0f;                    // 镜面反射强度（0~1）
    bool  isMirror    = false;                   // 是否镜面材质
    int   textureIndex= -1;                      // 纹理下标，-1 = 纯色
};

// ---------- 三角形角点：位置 / 法线 / UV 各自独立一份 ----------
struct TriVertex {
    Vec3 pos;     // 世界空间位置（模型矩阵在装配时已应用）
    Vec3 normal;  // 世界空间单位法线
    Vec3 uv;      // .x=u, .y=v；.z 预留
};

struct Triangle {
    TriVertex v[3];
};

// ---------- 光源 ----------
struct Light {
    Vec3 pos            = Vec3(0, kLightHeight, 0);
    Vec3 color          = Vec3(1, 1, 1);  // 线性 RGB
    float intensity     = 1.0f;
    // 距离衰减公式由 C 冻结，A 不在字段里隐含衰减。
};

// ---------- 纹理（CPU 像素；不存 OpenGL texture id） ----------
enum class TextureWrapMode {
    Repeat,
    ClampToEdge
};

struct Texture {
    int width  = 0;
    int height = 0;
    std::vector<Vec3> pixels;  // 线性 RGB，按行优先 width*height；row 0 = 图像顶行
    // 解码、gamma 还原、wrap、bilinear 口径由 C 统一，光栅与光追调用同一个采样函数。
    TextureWrapMode wrapS = TextureWrapMode::Repeat;
    TextureWrapMode wrapT = TextureWrapMode::Repeat;
};

// ---------- 物体 ----------
struct Object {
    ObjectId  id   = OBJ_NONE;
    ShapeType type = ShapeType::Mesh;
    Material  mat;
    std::vector<Triangle> tris;   // Mesh 类型的三角网格（世界空间）

    // Sphere 类型备用（仅射线-球单测）；E1 在光栅/光追中不得另放一套球数据。
    Vec3  sphereCenter = Vec3(0, 0, 0);
    float sphereRadius = 1.0f;
};

// ---------- 相机 ----------
struct Camera {
    Vec3 pos      = Vec3(0, kCameraHeight, 0);  // 世界空间位置
    Vec3 forward  = Vec3(0, 0, 1);               // 单位前方方向
    Vec3 up       = Vec3(0, 1, 0);               // 上方向（至少与 forward 正交）
    float fovYdeg = kDefaultFovYdeg;             // 垂直视场角，单位【度】
    float nearPlane = kDefaultNear;
    float farPlane  = kDefaultFar;
};

// 由 SceneState 相机生成视图矩阵：target = pos + forward。
inline Mat4 matViewFromCamera(const Camera& cam) {
    return matLookAtDir(cam.pos, cam.forward, cam.up);
}

// ---------- 全组唯一事实来源 ----------
struct SceneState {
    Camera              camera;
    std::vector<Light>  lights;
    std::vector<Object> objects;
    Vec3                ambient    = Vec3(0.1f, 0.1f, 0.1f); // 环境光（线性 RGB）
    Vec3                background= Vec3(0.05f, 0.05f, 0.05f);
    std::vector<Texture> textures;

    // 按 id 找物体，找不到返回 nullptr（供 B/C/D 统一查询）。
    const Object* findObject(ObjectId id) const {
        for (const Object& o : objects)
            if (o.id == id) return &o;
        return nullptr;
    }
    Object* findObject(ObjectId id) {
        for (Object& o : objects)
            if (o.id == id) return &o;
        return nullptr;
    }
};

} // namespace core

#endif // CORE_SCENESTATE_H
