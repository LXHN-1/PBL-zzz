// ============================================================================
//  src/nav2d/Nav2D.cpp  —  Bézier 漫游 + 二维导航图实现（负责人：D）
//  知识点：三次 Bézier/de Casteljau、二维齐次变换、Liang–Barsky、
//          Sutherland–Hodgman、扫描线 even-odd 填充、中点圆、Bresenham。
// ============================================================================
#include "nav2d/Nav2D.h"

#include <algorithm>
#include <cmath>

namespace pbl {

// ============================ Canvas ============================
void Canvas::clear(Color3 c) {
    for (size_t i = 0; i < static_cast<size_t>(w_) * static_cast<size_t>(h_); ++i) {
        rgb_[i * 3 + 0] = c.r;
        rgb_[i * 3 + 1] = c.g;
        rgb_[i * 3 + 2] = c.b;
    }
}

void Canvas::put(int x, int y, Color3 c) {
    if (x < 0 || x >= w_ || y < 0 || y >= h_) return;
    const size_t i = (static_cast<size_t>(y) * static_cast<size_t>(w_) + static_cast<size_t>(x)) * 3;
    rgb_[i + 0] = c.r;
    rgb_[i + 1] = c.g;
    rgb_[i + 2] = c.b;
}

Color3 Canvas::pixel(int x, int y) const {
    if (x < 0 || x >= w_ || y < 0 || y >= h_) return Color3{0, 0, 0};
    const size_t i = (static_cast<size_t>(y) * static_cast<size_t>(w_) + static_cast<size_t>(x)) * 3;
    return Color3{rgb_[i + 0], rgb_[i + 1], rgb_[i + 2]};
}

// ============================ Mat3 ============================
Mat3 Mat3::identity() { return Mat3{}; }

Mat3 Mat3::translate(float tx, float ty) {
    Mat3 r;
    r.m[0][2] = tx;
    r.m[1][2] = ty;
    return r;
}

Mat3 Mat3::rotate(float rad) {
    Mat3 r;
    const float c = std::cos(rad), s = std::sin(rad);
    r.m[0][0] = c;  r.m[0][1] = -s;
    r.m[1][0] = s;  r.m[1][1] = c;
    return r;
}

Mat3 Mat3::scale(float sx, float sy) {
    Mat3 r;
    r.m[0][0] = sx;
    r.m[1][1] = sy;
    return r;
}

Mat3 Mat3::multiply(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 3; ++k) s += a.m[i][k] * b.m[k][j];
            r.m[i][j] = s;
        }
    }
    return r;
}

Vec2 Mat3::apply(const Vec2& p) const {
    return Vec2(m[0][0] * p.x + m[0][1] * p.y + m[0][2],
                m[1][0] * p.x + m[1][1] * p.y + m[1][2]);
}

// ============================ Liang–Barsky ============================
// P(t)=A+t(B-A)，t∈[0,1]；p_i t <= q_i，p<0 入边、p>0 出边。
bool clipLineLiangBarsky(Vec2& a, Vec2& b, float xmin, float ymin, float xmax, float ymax) {
    float t0 = 0.0f, t1 = 1.0f;
    const float dx = b.x - a.x, dy = b.y - a.y;
    const float p[4] = {-dx, dx, -dy, dy};
    const float q[4] = {a.x - xmin, xmax - a.x, a.y - ymin, ymax - a.y};
    for (int i = 0; i < 4; ++i) {
        if (std::fabs(p[i]) < 1e-12f) {
            if (q[i] < 0.0f) return false;
            continue;
        }
        const float r = q[i] / p[i];
        if (p[i] < 0.0f) {
            if (r > t1) return false;
            if (r > t0) t0 = r;
        } else {
            if (r < t0) return false;
            if (r < t1) t1 = r;
        }
    }
    const Vec2 a2(a.x + t0 * dx, a.y + t0 * dy);
    const Vec2 b2(a.x + t1 * dx, a.y + t1 * dy);
    a = a2;
    b = b2;
    return true;
}

// ============================ Bresenham ============================
void drawLine(Canvas& cv, Vec2 a, Vec2 b, Color3 color) {
    if (!clipLineLiangBarsky(a, b, 0.0f, 0.0f,
                             static_cast<float>(cv.width() - 1),
                             static_cast<float>(cv.height() - 1)))
        return;
    int x0 = static_cast<int>(std::lround(a.x));
    int y0 = static_cast<int>(std::lround(a.y));
    int x1 = static_cast<int>(std::lround(b.x));
    int y1 = static_cast<int>(std::lround(b.y));
    const int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        cv.put(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

// ============================ 中点圆 ============================
void drawCircle(Canvas& cv, Vec2 c, float r, Color3 color) {
    int x = 0, y = static_cast<int>(std::lround(r));
    int d = 1 - y;
    const int cx = static_cast<int>(std::lround(c.x));
    const int cy = static_cast<int>(std::lround(c.y));
    auto plot8 = [&](int px, int py) {
        cv.put(cx + px, cy + py, color); cv.put(cx - px, cy + py, color);
        cv.put(cx + px, cy - py, color); cv.put(cx - px, cy - py, color);
        cv.put(cx + py, cy + px, color); cv.put(cx - py, cy + px, color);
        cv.put(cx + py, cy - px, color); cv.put(cx - py, cy - px, color);
    };
    plot8(x, y);
    while (x < y) {
        ++x;
        if (d < 0) d += 2 * x + 1;
        else { --y; d += 2 * (x - y) + 1; }
        plot8(x, y);
    }
}

// ============================ Sutherland–Hodgman ============================
namespace {

template <typename InsideFn, typename IsectFn>
std::vector<Vec2> clipPass(const std::vector<Vec2>& in, InsideFn inside, IsectFn isect) {
    std::vector<Vec2> out;
    const int n = static_cast<int>(in.size());
    if (n == 0) return out;
    for (int i = 0; i < n; ++i) {
        const Vec2 S = in[static_cast<size_t>((i + n - 1) % n)];
        const Vec2 E = in[static_cast<size_t>(i)];
        const bool inS = inside(S), inE = inside(E);
        if (inE) {
            if (!inS) out.push_back(isect(S, E));
            out.push_back(E);
        } else if (inS) {
            out.push_back(isect(S, E));
        }
    }
    return out;
}

} // namespace

std::vector<Vec2> clipPolygonSutherlandHodgman(const std::vector<Vec2>& poly,
                                               float xmin, float ymin, float xmax, float ymax) {
    std::vector<Vec2> r = poly;
    auto isectX = [](float xb) {
        return [xb](const Vec2& S, const Vec2& E) {
            const float t = (xb - S.x) / (E.x - S.x);
            return Vec2(xb, S.y + t * (E.y - S.y));
        };
    };
    auto isectY = [](float yb) {
        return [yb](const Vec2& S, const Vec2& E) {
            const float t = (yb - S.y) / (E.y - S.y);
            return Vec2(S.x + t * (E.x - S.x), yb);
        };
    };
    r = clipPass(r, [xmin](const Vec2& p) { return p.x >= xmin; }, isectX(xmin));
    r = clipPass(r, [xmax](const Vec2& p) { return p.x <= xmax; }, isectX(xmax));
    r = clipPass(r, [ymin](const Vec2& p) { return p.y >= ymin; }, isectY(ymin));
    r = clipPass(r, [ymax](const Vec2& p) { return p.y <= ymax; }, isectY(ymax));
    return r;
}

// ============================ 扫描线 even-odd ============================
void fillPolygon(Canvas& cv, const std::vector<Vec2>& poly, Color3 color) {
    if (poly.size() < 3) return;
    const std::vector<Vec2> p = clipPolygonSutherlandHodgman(
        poly, 0.0f, 0.0f,
        static_cast<float>(cv.width() - 1),
        static_cast<float>(cv.height() - 1));
    if (p.size() < 3) return;

    float ymin = p[0].y, ymax = p[0].y;
    for (const Vec2& q : p) { ymin = std::min(ymin, q.y); ymax = std::max(ymax, q.y); }

    const int y0 = static_cast<int>(std::ceil(ymin - 0.5f));
    const int y1 = static_cast<int>(std::floor(ymax - 0.5f));
    const int n = static_cast<int>(p.size());
    std::vector<float> xs;

    for (int y = y0; y <= y1; ++y) {
        const float yc = static_cast<float>(y) + 0.5f;
        xs.clear();
        for (int i = 0; i < n; ++i) {
            const Vec2 A = p[static_cast<size_t>(i)];
            const Vec2 B = p[static_cast<size_t>((i + 1) % n)];
            // 半开区间判定，保证顶点只被计数一次。
            if ((A.y <= yc && B.y > yc) || (B.y <= yc && A.y > yc)) {
                const float t = (yc - A.y) / (B.y - A.y);
                xs.push_back(A.x + t * (B.x - A.x));
            }
        }
        std::sort(xs.begin(), xs.end());
        for (size_t k = 0; k + 1 < xs.size(); k += 2) {
            const int x0 = static_cast<int>(std::ceil(xs[k] - 0.5f));
            const int x1 = static_cast<int>(std::floor(xs[k + 1] - 0.5f));
            for (int x = x0; x <= x1; ++x) cv.put(x, y, color);
        }
    }
}

// ============================ BézierRoute ============================
void BezierRoute::setControlPoints(const std::vector<Vec2>& ctrl) {
    if (ctrl.size() < 4 || (ctrl.size() - 1) % 3 != 0) {
        ctrl_.clear();
        lut_.clear();
        total_ = 0.0f;
        return;
    }
    ctrl_ = ctrl;
    buildArcLengthTable(128);
}

int BezierRoute::segmentCount() const {
    if (ctrl_.size() < 4) return 0;
    return static_cast<int>((ctrl_.size() - 1) / 3);
}

Vec2 BezierRoute::deCasteljau(const Vec2& p0, const Vec2& p1, const Vec2& p2,
                              const Vec2& p3, float t) {
    Vec2 q[4] = {p0, p1, p2, p3};
    for (int r = 1; r <= 3; ++r) {
        for (int i = 0; i <= 3 - r; ++i) {
            q[i] = q[i] * (1.0f - t) + q[i + 1] * t;
        }
    }
    return q[0];
}

Vec2 BezierRoute::evaluate(int seg, float t) const {
    const size_t b = static_cast<size_t>(seg) * 3;
    return deCasteljau(ctrl_[b], ctrl_[b + 1], ctrl_[b + 2], ctrl_[b + 3], t);
}

Vec2 BezierRoute::derivative(int seg, float t) const {
    const size_t b = static_cast<size_t>(seg) * 3;
    const Vec2& P0 = ctrl_[b];
    const Vec2& P1 = ctrl_[b + 1];
    const Vec2& P2 = ctrl_[b + 2];
    const Vec2& P3 = ctrl_[b + 3];
    const float u = 1.0f - t;
    return (P1 - P0) * (3.0f * u * u) +
           (P2 - P1) * (6.0f * u * t) +
           (P3 - P2) * (3.0f * t * t);
}

void BezierRoute::buildArcLengthTable(int samplesPerSegment) {
    lut_.clear();
    total_ = 0.0f;
    const int segs = segmentCount();
    if (segs <= 0 || samplesPerSegment < 1) return;

    float s = 0.0f;
    Vec2 prev = evaluate(0, 0.0f);
    lut_.push_back({0.0f, 0, 0.0f, prev});
    for (int seg = 0; seg < segs; ++seg) {
        for (int i = 1; i <= samplesPerSegment; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(samplesPerSegment);
            const Vec2 p = evaluate(seg, t);
            const Vec2 d = p - prev;
            s += std::sqrt(dot2(d, d));
            lut_.push_back({s, seg, t, p});
            prev = p;
        }
    }
    total_ = s;
}

Vec2 BezierRoute::positionAt(float s) const {
    if (lut_.empty()) return Vec2();
    if (s <= 0.0f) return lut_.front().pos;
    if (s >= total_) return lut_.back().pos;

    size_t lo = 0, hi = lut_.size() - 1;
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        if (lut_[mid].s < s) lo = mid + 1;
        else hi = mid;
    }
    if (lo == 0) return lut_[0].pos;
    const Sample& a = lut_[lo - 1];
    const Sample& b = lut_[lo];
    const float ds = b.s - a.s;
    const float w = (ds > 1e-9f) ? (s - a.s) / ds : 0.0f;
    return a.pos * (1.0f - w) + b.pos * w;
}

Vec2 BezierRoute::tangentAt(float s) const {
    if (lut_.empty()) return Vec2(1.0f, 0.0f);
    s = std::max(0.0f, std::min(s, total_));
    size_t lo = 0, hi = lut_.size() - 1;
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        if (lut_[mid].s < s) lo = mid + 1;
        else hi = mid;
    }
    const Sample& sm = lut_[lo];
    Vec2 d = derivative(sm.seg, sm.t);
    const float L = std::sqrt(dot2(d, d));
    if (L < 1e-9f) return Vec2(1.0f, 0.0f);
    return d * (1.0f / L);
}

// ============================ Navigator ============================
Navigator::Navigator(const BezierRoute& route, const NavConfig& cfg)
    : route_(&route), cfg_(cfg) {}

void Navigator::reset() {
    s_ = 0.0f;
    state_ = WalkState::Walking;
}

void Navigator::update(float dt) {
    if (state_ != WalkState::Walking || dt <= 0.0f || route_ == nullptr) return;
    s_ += cfg_.walkSpeed * dt;
    const float total = route_->totalLength();
    if (s_ >= total) {
        s_ = total;
        state_ = WalkState::Paused;
    }
}

void Navigator::togglePause() {
    state_ = (state_ == WalkState::Walking) ? WalkState::Paused : WalkState::Walking;
}

void Navigator::returnToP1() {
    const float total = route_ ? route_->totalLength() : 0.0f;
    s_ = std::max(0.0f, std::min(cfg_.pauseArcS, total));
    state_ = WalkState::Paused;
}

Vec2 Navigator::position2D() const {
    return route_ ? route_->positionAt(s_) : Vec2();
}

Vec2 Navigator::pausePoint2D() const {
    return route_ ? route_->positionAt(cfg_.pauseArcS) : Vec2();
}

float Navigator::headingRad() const {
    const Vec2 t = route_ ? route_->tangentAt(s_) : Vec2(1.0f, 0.0f);
    return std::atan2(t.y, t.x);
}

core::Camera Navigator::camera() const {
    core::Camera cam;
    const Vec2 p = position2D();
    const float a = headingRad();
    cam.pos = core::Vec3(p.x, cfg_.eyeHeight, p.y);
    cam.forward = core::Vec3(std::cos(a), 0.0f, std::sin(a));
    cam.up = core::Vec3(0.0f, 1.0f, 0.0f);
    cam.fovYdeg = cfg_.fovYdeg;
    cam.nearPlane = cfg_.nearPlane;
    cam.farPlane = cfg_.farPlane;
    return cam;
}

// ============================ 小地图 ============================
Mat3 worldToMapMatrix(const MiniMapStyle& st) {
    // P_map = T(originX,originY) · S(pxPerMeter,pxPerMeter) · (x,z)
    return Mat3::multiply(Mat3::translate(st.originX, st.originY),
                          Mat3::scale(st.pxPerMeter, st.pxPerMeter));
}

void drawMiniMap(Canvas& cv, const core::SceneState& scene, const BezierRoute& route,
                 const Navigator& nav, const MiniMapStyle& st) {
    cv.clear(st.bg);
    const Mat3 W2M = worldToMapMatrix(st);
    auto toMap = [&W2M](float wx, float wz) { return W2M.apply(Vec2(wx, wz)); };

    // 1) 展厅外框/地面
    const float hallW = core::kHallWidth, hallH = core::kHallDepth;
    const std::vector<Vec2> hallWorld = {{0, 0}, {hallW, 0}, {hallW, hallH}, {0, hallH}};
    std::vector<Vec2> hallMap;
    for (const Vec2& q : hallWorld) hallMap.push_back(W2M.apply(q));
    fillPolygon(cv, hallMap, st.hallFill);
    for (size_t i = 0; i < hallMap.size(); ++i) {
        drawLine(cv, hallMap[i], hallMap[(i + 1) % hallMap.size()], st.hallBorder);
    }

    // 2) 展品：球 -> 中点圆；网格 -> xz 包围矩形；地面 F 跳过
    for (const core::Object& obj : scene.objects) {
        if (obj.id == core::F) continue;
        if (obj.type == core::ShapeType::Sphere) {
            const Vec2 c = toMap(obj.sphereCenter.x, obj.sphereCenter.z);
            drawCircle(cv, c, obj.sphereRadius * st.pxPerMeter, st.exhibit);
        } else if (!obj.tris.empty()) {
            float x0 = 1e30f, x1 = -1e30f, z0 = 1e30f, z1 = -1e30f;
            for (const core::Triangle& t : obj.tris) {
                for (int k = 0; k < 3; ++k) {
                    const core::Vec3& v = t.v[k].pos;
                    x0 = std::min(x0, v.x); x1 = std::max(x1, v.x);
                    z0 = std::min(z0, v.z); z1 = std::max(z1, v.z);
                }
            }
            const std::vector<Vec2> rect = {
                toMap(x0, z0), toMap(x1, z0), toMap(x1, z1), toMap(x0, z1)
            };
            if (obj.id == core::E1) {
                // A 的标准把 E1 存为 OBJ 三角网格；语义上它是球，小地图仍画圆。
                const Vec2 c = toMap((x0 + x1) * 0.5f, (z0 + z1) * 0.5f);
                const float r = 0.5f * std::max(x1 - x0, z1 - z0) * st.pxPerMeter;
                drawCircle(cv, c, r, st.exhibit);
            } else {
                fillPolygon(cv, rect, st.exhibit);
            }
        }
    }

    // 3) 漫游路线：按弧长等间隔采样成折线
    const float total = route.totalLength();
    if (total > 1e-6f && !route.empty()) {
        const int N = 240;
        Vec2 prev = toMap(route.positionAt(0.0f).x, route.positionAt(0.0f).y);
        for (int i = 1; i <= N; ++i) {
            const Vec2 p = route.positionAt(total * static_cast<float>(i) / static_cast<float>(N));
            const Vec2 cur = toMap(p.x, p.y);
            drawLine(cv, prev, cur, st.route);
            prev = cur;
        }
    }

    // 4) P1 标记
    {
        const Vec2 p1 = toMap(nav.pausePoint2D().x, nav.pausePoint2D().y);
        const std::vector<Vec2> sq = {
            {p1.x - 4, p1.y - 4}, {p1.x + 4, p1.y - 4},
            {p1.x + 4, p1.y + 4}, {p1.x - 4, p1.y + 4}
        };
        fillPolygon(cv, sq, st.p1);
    }

    // 5) 当前相机箭头
    {
        const Vec2 p = nav.position2D();
        const Vec2 pm = toMap(p.x, p.y);
        const float a = nav.headingRad();
        const Mat3 M = Mat3::multiply(Mat3::translate(pm.x, pm.y), Mat3::rotate(a));
        const std::vector<Vec2> arrow = {{10, 0}, {-6, 6}, {-6, -6}};
        std::vector<Vec2> out;
        for (const Vec2& q : arrow) out.push_back(M.apply(q));
        fillPolygon(cv, out, st.cam);
    }
}

} // namespace pbl
