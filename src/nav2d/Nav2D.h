// ============================================================================
//  src/nav2d/Nav2D.h  — 漫游路线（三次 Bézier）+ 二维导航图（负责人：D）
//  联调：相机输出 core::Camera（A 的 SceneState 标准），小地图读取 core::SceneState。
//  功能：三次 Bézier/de Casteljau、弧长参数化、走/停/回 P1 状态机、
//        2D 齐次变换、Liang–Barsky、Sutherland–Hodgman、扫描线填充、
//        Bresenham、中点圆、drawMiniMap。
//  说明：不 include OpenGL/GLUT；Canvas 是 CPU 8 位 RGB 缓冲，贴屏由 app 层做。
// ============================================================================
#ifndef PBL_NAV2D_H
#define PBL_NAV2D_H

#include "core/SceneState.h"

#include <vector>

namespace pbl {

// ---------------- 二维点（画布：x 向右、y 向下） ----------------
struct Vec2 {
    float x = 0.0f, y = 0.0f;
    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}
};
inline Vec2 operator+(const Vec2& a, const Vec2& b) { return Vec2(a.x + b.x, a.y + b.y); }
inline Vec2 operator-(const Vec2& a, const Vec2& b) { return Vec2(a.x - b.x, a.y - b.y); }
inline Vec2 operator*(const Vec2& a, float s) { return Vec2(a.x * s, a.y * s); }
inline float dot2(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }

// ---------------- 8 位 RGB 画布（行 0 = 最上一行） ----------------
struct Color3 { unsigned char r = 0, g = 0, b = 0; };

class Canvas {
public:
    Canvas(int w, int h) : w_(w), h_(h), rgb_(static_cast<size_t>(w) * static_cast<size_t>(h) * 3, 0) {}
    int width()  const { return w_; }
    int height() const { return h_; }
    void clear(Color3 c);
    void put(int x, int y, Color3 c);
    const unsigned char* data() const { return rgb_.data(); }
    Color3 pixel(int x, int y) const;

private:
    int w_, h_;
    std::vector<unsigned char> rgb_;
};

// ---------------- 2D 齐次变换（列向量 P'=M·P） ----------------
struct Mat3 {
    float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    static Mat3 identity();
    static Mat3 translate(float tx, float ty);
    static Mat3 rotate(float rad);   // 数学逆时针为正；画布 y 向下时视觉上为顺时针
    static Mat3 scale(float sx, float sy);
    static Mat3 multiply(const Mat3& a, const Mat3& b);  // 先 b 后 a
    Vec2 apply(const Vec2& p) const;
};

// ---------------- 二维图元 ----------------
// Liang–Barsky：可见时把 a,b 改成裁剪后的端点并返回 true。
bool clipLineLiangBarsky(Vec2& a, Vec2& b, float xmin, float ymin, float xmax, float ymax);

// 先做 Liang–Barsky 到画布，再 Bresenham 画线。
void drawLine(Canvas& cv, Vec2 a, Vec2 b, Color3 color);

// 中点圆 + 八对称。
void drawCircle(Canvas& cv, Vec2 c, float r, Color3 color);

// Sutherland–Hodgman：对矩形四条边依次裁剪。
std::vector<Vec2> clipPolygonSutherlandHodgman(const std::vector<Vec2>& poly,
                                               float xmin, float ymin, float xmax, float ymax);

// 先 S-H 裁剪，再扫描线 even-odd 填充。
void fillPolygon(Canvas& cv, const std::vector<Vec2>& poly, Color3 color);

// ---------------- 三次 Bézier 路线（xz 平面） ----------------
class BezierRoute {
public:
    // 控制点每段 4 个；第 k 段 ctrl[3k..3k+3]，相邻段共享端点。点数须为 3k+1。
    void setControlPoints(const std::vector<Vec2>& ctrl);

    int  segmentCount() const;
    bool empty() const { return ctrl_.size() < 4; }

    // de Casteljau 求值（三层线性插值）。
    static Vec2 deCasteljau(const Vec2& p0, const Vec2& p1, const Vec2& p2,
                            const Vec2& p3, float t);

    Vec2 evaluate(int seg, float t) const;
    Vec2 derivative(int seg, float t) const;   // B'(t)，未归一化

    // 弦长累加建弧长表；s 为从起点起的弧长（米）。
    void  buildArcLengthTable(int samplesPerSegment = 128);
    float totalLength() const { return total_; }
    Vec2  positionAt(float s) const;
    Vec2  tangentAt(float s) const;

private:
    struct Sample { float s; int seg; float t; Vec2 pos; };
    std::vector<Vec2> ctrl_;
    std::vector<Sample> lut_;
    float total_ = 0.0f;
};

// ---------------- 漫游状态机 ----------------
enum class WalkState { Walking, Paused };

struct NavConfig {
    float eyeHeight = core::kCameraHeight;
    float walkSpeed = 0.8f;                   // 沿弧长 mA/s
    float fovYdeg   = core::kDefaultFovYdeg;
    float nearPlane = core::kDefaultNear;
    float farPlane  = core::kDefaultFar;
    float pauseArcS = 0.0f;                   // P1 对应弧长，待全组冻结
};

class Navigator {
public:
    Navigator(const BezierRoute& route, const NavConfig& cfg);

    void reset();                 // 回起点 s=0，并进入 Walking
    void update(float dt);        // Walking 时 s += walkSpeed*dt
    void togglePause();
    void pause()  { state_ = WalkState::Paused; }
    void resume() { state_ = WalkState::Walking; }
    void returnToP1();            // s = pauseArcS 并 Paused

    bool  paused() const { return state_ == WalkState::Paused; }
    float arcS() const { return s_; }
    Vec2  position2D() const;
    Vec2  pausePoint2D() const;
    float headingRad() const;
    core::Camera camera() const;   // 输出 A 的 core::Camera（含 near/far）

private:
    const BezierRoute* route_ = nullptr;
    NavConfig cfg_;
    float s_ = 0.0f;
    WalkState state_ = WalkState::Walking;
};

// ---------------- 二维导航图 ----------------
struct MiniMapStyle {
    int   canvasW = 240, canvasH = 160;
    float originX = 16.0f, originY = 14.0f;
    float pxPerMeter = 16.0f;
    Color3 bg{22, 26, 34};
    Color3 hallFill{38, 46, 62};
    Color3 hallBorder{120, 140, 170};
    Color3 floor{58, 66, 84};
    Color3 exhibit{210, 170, 90};
    Color3 route{90, 205, 130};
    Color3 p1{80, 160, 255};
    Color3 cam{255, 225, 90};
};

Mat3 worldToMapMatrix(const MiniMapStyle& style);

void drawMiniMap(Canvas& cv, const core::SceneState& scene, const BezierRoute& route,
                 const Navigator& nav, const MiniMapStyle& style);

} // namespace pbl

#endif // PBL_NAV2D_H
