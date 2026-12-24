// ============================================================================
//  tests/test_nav2d.cpp  —  D 的 nav2d 全套自测
//  覆盖：2D 变换、Bézier、Liang–Barsky、S-H、填充、中点圆、
//        Navigator 状态机、core::Camera 输出、小地图。
// ============================================================================
#include "nav2d/Nav2D.h"

#include <cmath>
#include <cstdio>

using namespace pbl;

static int g_fail = 0;

static void check(bool ok, const char* name, const char* detail = "") {
    std::printf("[%s] %-60s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) ++g_fail;
}
static bool nearf(float a, float b, float tol = 1e-4f) { return std::fabs(a - b) <= tol; }
static bool near2(const Vec2& a, const Vec2& b, float tol = 1e-4f) {
    return nearf(a.x, b.x, tol) && nearf(a.y, b.y, tol);
}
static core::Triangle makeTri(const core::Vec3& a, const core::Vec3& b, const core::Vec3& c) {
    core::Triangle t;
    t.v[0].pos = a; t.v[1].pos = b; t.v[2].pos = c;
    return t;
}

int main() {
    // ---------------- 2D 齐次变换 ----------------
    {
        const Mat3 M = Mat3::multiply(Mat3::translate(10, 20), Mat3::scale(2, 2));
        check(near2(M.apply(Vec2(3, 4)), Vec2(16, 28)),
              "Mat3: T(10,20)*S(2,2) on (3,4) = (16,28)");
        check(near2(Mat3::rotate(core::kPi * 0.5f).apply(Vec2(1, 0)), Vec2(0, 1)),
              "Mat3: R(90deg) on (1,0) = (0,1)");
    }

    // ---------------- Bézier ----------------
    {
        const Vec2 p0(0, 0), p1(1, 0), p2(1, 1), p3(0, 1);
        check(near2(BezierRoute::deCasteljau(p0, p1, p2, p3, 0.5f), Vec2(0.75f, 0.5f)),
              "Bezier: deCasteljau(0.5) = (0.75,0.5)");
        check(near2(BezierRoute::deCasteljau(p0, p1, p2, p3, 0.0f), p0), "Bezier: t=0");
        check(near2(BezierRoute::deCasteljau(p0, p1, p2, p3, 1.0f), p3), "Bezier: t=1");

        BezierRoute route;
        route.setControlPoints({p0, p1, p2, p3});
        check(route.segmentCount() == 1 && !route.empty(), "Bezier: one segment");
        check(near2(route.derivative(0, 0.0f), Vec2(3, 0)), "Bezier: B'(0) = (3,0)");
        check(near2(route.derivative(0, 1.0f), Vec2(-3, 0)), "Bezier: B'(1) = (-3,0)");

        const float L = route.totalLength();
        check(L > 1.4f && L < 3.0f, "Bezier: arc length in (1.4,3.0)");
        check(near2(route.positionAt(0.0f), p0), "Bezier: positionAt(0)");
        check(near2(route.positionAt(L), p3, 1e-3f), "Bezier: positionAt(total)");
        const Vec2 mid = route.positionAt(L * 0.5f);
        check(mid.x > 0 && mid.x < 1 && mid.y > 0 && mid.y < 1, "Bezier: positionAt(L/2) inside");
        const Vec2 tg = route.tangentAt(0.0f);
        check(nearf(std::sqrt(dot2(tg, tg)), 1.0f), "Bezier: tangentAt(0) unit");
        std::printf("    [data] curve totalLength=%.4f mid=(%.4f,%.4f)\n", L, mid.x, mid.y);
    }

    // ---------------- Liang–Barsky ----------------
    {
        Vec2 a(-1, 0.5f), b(2, 0.5f);
        bool vis = clipLineLiangBarsky(a, b, 0, 0, 1, 1);
        check(vis && near2(a, Vec2(0, 0.5f)) && near2(b, Vec2(1, 0.5f)),
              "Liang–Barsky: clipped to (0,.5)-(1,.5)");
        a = Vec2(-2, 2); b = Vec2(-1, 3);
        check(!clipLineLiangBarsky(a, b, 0, 0, 1, 1), "Liang–Barsky: outside rejected");
        a = Vec2(0.2f, 0.2f); b = Vec2(0.8f, 0.8f);
        vis = clipLineLiangBarsky(a, b, 0, 0, 1, 1);
        check(vis && near2(a, Vec2(0.2f, 0.2f)) && near2(b, Vec2(0.8f, 0.8f)),
              "Liang–Barsky: inside unchanged");
    }

    // ---------------- Sutherland–Hodgman ----------------
    {
        std::vector<Vec2> sq = {{-1, -1}, {2, -1}, {2, 2}, {-1, 2}};
        auto out = clipPolygonSutherlandHodgman(sq, 0, 0, 1, 1);
        float area2 = 0.0f;
        for (size_t i = 0; i < out.size(); ++i) {
            const Vec2& A = out[i]; const Vec2& B = out[(i + 1) % out.size()];
            area2 += A.x * B.y - B.x * A.y;
        }
        check(out.size() == 4 && nearf(std::fabs(area2) * 0.5f, 1.0f),
              "Sutherland–Hodgman: clipped square area=1");
    }

    // ---------------- 图元 ----------------
    {
        Canvas cv(32, 32);
        cv.clear({0, 0, 0});
        drawLine(cv, Vec2(-5, 10), Vec2(40, 10), {255, 0, 0});
        int cnt = 0;
        for (int x = 0; x < 32; ++x) {
            Color3 p = cv.pixel(x, 10);
            if (p.r == 255 && p.g == 0) ++cnt;
        }
        check(cnt == 32, "drawLine: clipped horizontal line covers 32 columns");

        cv.clear({0, 0, 0});
        fillPolygon(cv, {{4, 4}, {20, 4}, {20, 20}, {4, 20}}, {255, 0, 0});
        cnt = 0;
        for (int y = 0; y < 32; ++y)
            for (int x = 0; x < 32; ++x)
                if (cv.pixel(x, y).r == 255) ++cnt;
        check(cnt == 256, "fillPolygon: [4,20)^2 covers 256 pixels");

        cv.clear({0, 0, 0});
        drawCircle(cv, Vec2(16, 16), 5, {255, 0, 0});
        check(cv.pixel(21, 16).r == 255 && cv.pixel(11, 16).r == 255 &&
                  cv.pixel(16, 21).r == 255 && cv.pixel(16, 11).r == 255,
              "drawCircle: midpoint circle hits four extremes");
    }

    // ---------------- Navigator 状态机 ----------------
    {
        BezierRoute route;
        route.setControlPoints({{1, 1}, {5, 1}, {5, 7}, {1, 7}});
        NavConfig cfg;
        cfg.eyeHeight = core::kCameraHeight;
        cfg.walkSpeed = 0.8f;
        cfg.fovYdeg = core::kDefaultFovYdeg;
        cfg.nearPlane = core::kDefaultNear;
        cfg.farPlane = core::kDefaultFar;
        cfg.pauseArcS = route.totalLength() * 0.4f;
        Navigator nav(route, cfg);
        nav.reset();

        const core::Camera c0 = nav.camera();
        check(nearf(c0.pos.y, 1.6f) && nearf(c0.forward.length(), 1.0f) &&
                  nearf(c0.forward.y, 0.0f),
              "Navigator: camera height / horizontal unit forward");
        check(nearf(c0.nearPlane, core::kDefaultNear) &&
                  nearf(c0.farPlane, core::kDefaultFar),
              "Navigator: core::Camera near/far set");

        nav.update(0.1f);
        check(nearf(nav.arcS(), 0.08f), "Navigator: update(0.1s) advances 0.08 m");
        const float before = nav.arcS();
        nav.togglePause();
        nav.update(0.5f);
        check(nav.paused() && nearf(nav.arcS(), before), "Navigator: paused freezes s");

        nav.returnToP1();
        check(nav.paused() && nearf(nav.arcS(), cfg.pauseArcS),
              "Navigator: returnToP1 sets s=pauseArcS");
        const Vec2 p1 = route.positionAt(cfg.pauseArcS);
        const core::Camera cp = nav.camera();
        check(nearf(cp.pos.x, p1.x) && nearf(cp.pos.z, p1.y),
              "Navigator: P1 camera matches route position");
        const Vec2 tg = route.tangentAt(cfg.pauseArcS);
        check(nearf(cp.forward.x, tg.x, 1e-3f) && nearf(cp.forward.z, tg.y, 1e-3f),
              "Navigator: camera forward follows route tangent");
    }

    // ---------------- 小地图 ----------------
    {
        core::SceneState sc;
        core::Object ball;
        ball.id = core::E1;
        ball.type = core::ShapeType::Sphere;
        ball.sphereCenter = core::Vec3(6, 1, 4);
        ball.sphereRadius = 1.0f;

        core::Object box;
        box.id = core::E3;
        box.type = core::ShapeType::Mesh;
        box.tris.push_back(makeTri(core::Vec3(4, 0, 5.5f), core::Vec3(5, 0, 5.5f),
                                   core::Vec3(4, 1, 5.5f)));

        core::Object floor;
        floor.id = core::F;
        floor.type = core::ShapeType::Mesh;
        floor.tris.push_back(makeTri(core::Vec3(0, 0, 0), core::Vec3(12, 0, 0),
                                     core::Vec3(12, 0, 8)));

        sc.objects = {ball, box, floor};

        BezierRoute route;
        route.setControlPoints({{2, 7}, {4, 2}, {8, 2}, {10, 7}, {8, 7}, {5, 7}, {2, 7}});
        NavConfig cfg;
        cfg.pauseArcS = route.totalLength() * 0.2f;
        Navigator nav(route, cfg);
        nav.returnToP1();

        MiniMapStyle st;
        Canvas cv(st.canvasW, st.canvasH);
        drawMiniMap(cv, sc, route, nav, st);
        int nonBg = 0;
        for (int y = 0; y < cv.height(); ++y) {
            for (int x = 0; x < cv.width(); ++x) {
                Color3 p = cv.pixel(x, y);
                if (!(p.r == st.bg.r && p.g == st.bg.g && p.b == st.bg.b)) ++nonBg;
            }
        }
        check(nonBg > 2000, "drawMiniMap: renders hall + exhibits + route + markers");
        std::printf("    [data] minimap non-background pixels = %d\n", nonBg);
    }

    std::printf("\n%s (%d failed)\n",
                g_fail == 0 ? "ALL NAV2D TESTS PASSED" : "SOME NAV2D TESTS FAILED", g_fail);
    return g_fail == 0 ? 0 : 1;
}
