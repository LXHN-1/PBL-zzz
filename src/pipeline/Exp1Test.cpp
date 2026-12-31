#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define _CRT_SECURE_NO_WARNINGS

#include <windows.h>
#include <cstdio>
#include <cmath>
#include <vector>
#include <array>

#include "../core/SceneState.h"
#include "PipelineTypes.h"
#include "Pipeline.h"

using namespace minihall;

// Procedural checker texture stored in core::Texture (linear RGB)
static core::Texture makeCheckerTexture(int w, int h, int cells) {
    core::Texture tex;
    tex.width = w;
    tex.height = h;
    tex.pixels.resize(static_cast<size_t>(w) * h);

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            int cx = (x * cells) / w;
            int cy = (y * cells) / h;
            bool odd = ((cx + cy) & 1) != 0;
            // Linear RGB colors for checker
            core::Vec3 c = odd ? core::Vec3(0.85f, 0.85f, 0.85f)
                               : core::Vec3(0.08f, 0.20f, 0.55f);
            tex.pixels[static_cast<size_t>(y) * w + x] = c;
        }
    }
    return tex;
}

static core::Vec3 sampleTextureNearest(const core::Texture& tex, float u, float v) {
    if (tex.width <= 0 || tex.height <= 0 || tex.pixels.empty())
        return core::Vec3(1.0f, 1.0f, 1.0f);

    u = u - std::floor(u);
    v = v - std::floor(v);

    int x = static_cast<int>(u * (tex.width - 1));
    int y = static_cast<int>((1.0f - v) * (tex.height - 1));
    x = std::max(0, std::min(tex.width - 1, x));
    y = std::max(0, std::min(tex.height - 1, y));
    return tex.pixels[static_cast<size_t>(y) * tex.width + x];
}

static uint32_t linearToDisplayRGB(const core::Vec3& lin) {
    // Gamma encode only at display time (linear RGB -> sRGB approx)
    float r = std::max(0.0f, std::min(1.0f, lin.x));
    float g = std::max(0.0f, std::min(1.0f, lin.y));
    float b = std::max(0.0f, std::min(1.0f, lin.z));
    r = std::pow(r, 1.0f / 2.2f);
    g = std::pow(g, 1.0f / 2.2f);
    b = std::pow(b, 1.0f / 2.2f);
    uint32_t ur = static_cast<uint32_t>(r * 255.0f + 0.5f);
    uint32_t ug = static_cast<uint32_t>(g * 255.0f + 0.5f);
    uint32_t ub = static_cast<uint32_t>(b * 255.0f + 0.5f);
    return (0xFFu << 24) | (ur << 16) | (ug << 8) | ub;
}

static void addQuad(std::vector<core::Triangle>& tris,
                    const core::Vec3& p0, const core::Vec3& p1,
                    const core::Vec3& p2, const core::Vec3& p3,
                    const core::Vec3& n,
                    const core::Vec3& uv0, const core::Vec3& uv1,
                    const core::Vec3& uv2, const core::Vec3& uv3)
{
    core::Triangle t0, t1;
    t0.v[0] = { p0, n, uv0 };
    t0.v[1] = { p1, n, uv1 };
    t0.v[2] = { p2, n, uv2 };

    t1.v[0] = { p0, n, uv0 };
    t1.v[1] = { p2, n, uv2 };
    t1.v[2] = { p3, n, uv3 };

    tris.push_back(t0);
    tris.push_back(t1);
}

// Build experiment 1 SceneState: camera pushed south toward W (z = 8)
static core::SceneState buildExp1Scene() {
    core::SceneState scene;

    // Checker texture for wall W
    scene.textures.push_back(makeCheckerTexture(128, 128, 8));

    // South wall W at z = 8, facing north (-z normal)
    core::Object wall;
    wall.id = core::W;
    wall.type = core::ShapeType::Mesh;
    wall.mat.albedo = core::Vec3(1.0f, 1.0f, 1.0f);
    wall.mat.textureIndex = 0;

    // Wall spans x in [4, 8], y in [0.5, 3.0], z = 8
    core::Vec3 p0(4.0f, 0.5f, 8.0f);
    core::Vec3 p1(8.0f, 0.5f, 8.0f);
    core::Vec3 p2(8.0f, 3.0f, 8.0f);
    core::Vec3 p3(4.0f, 3.0f, 8.0f);
    // Normal toward camera (north is -z, so normal = (0,0,-1))
    core::Vec3 n(0.0f, 0.0f, -1.0f);

    addQuad(wall.tris, p0, p1, p2, p3, n,
            core::Vec3(0, 0, 0), core::Vec3(1, 0, 0),
            core::Vec3(1, 1, 0), core::Vec3(0, 1, 0));

    scene.objects.push_back(wall);

    // Camera pushed south toward W so top edge crosses near plane.
    // Camera height = core::kCameraHeight (1.6 m), near = core::kDefaultNear (0.1 m).
    // Slight downward pitch makes top edge cross z_view = -near while bottom stays visible.
    scene.camera.pos = core::Vec3(6.0f, core::kCameraHeight, 7.94f);
    scene.camera.forward = v3Normalize(core::Vec3(0.0f, -0.2f, 1.0f));
    scene.camera.up = core::Vec3(0.0f, 1.0f, 0.0f);
    scene.camera.fovYdeg = core::kDefaultFovYdeg;
    scene.camera.nearPlane = core::kDefaultNear;
    scene.camera.farPlane = core::kDefaultFar;

    return scene;
}

static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    static const FrameBuffer* pFb = nullptr;
    if (msg == WM_CREATE) {
        pFb = reinterpret_cast<const FrameBuffer*>(reinterpret_cast<CREATESTRUCT*>(lp)->lpCreateParams);
        return 0;
    }
    if (msg == WM_PAINT) {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hwnd, &ps);

        const int windowW = 800;
        const int windowH = 600;

        BITMAPINFO bmi = {};
        bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bmi.bmiHeader.biWidth = pFb->width;
        bmi.bmiHeader.biHeight = -pFb->height;
        bmi.bmiHeader.biPlanes = 1;
        bmi.bmiHeader.biBitCount = 32;
        bmi.bmiHeader.biCompression = BI_RGB;

        StretchDIBits(hdc, 0, 0, windowW, windowH,
                      0, 0, pFb->width, pFb->height,
                      pFb->color.data(), &bmi, DIB_RGB_COLORS, SRCCOPY);
        EndPaint(hwnd, &ps);
        return 0;
    }
    if (msg == WM_CLOSE) { DestroyWindow(hwnd); return 0; }
    if (msg == WM_DESTROY) { PostQuitMessage(0); return 0; }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

static void showFramebuffer(const FrameBuffer& fb, const wchar_t* title) {
    WNDCLASSW wc = {};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = reinterpret_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    wc.lpszClassName = L"Exp1PipelineSceneStateWindow";
    RegisterClassW(&wc);

    const int windowW = 800;
    const int windowH = 600;
    RECT rc = { 0, 0, windowW, windowH };
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);

    HWND hwnd = CreateWindowExW(0, L"Exp1PipelineSceneStateWindow", title,
                                WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                                rc.right - rc.left, rc.bottom - rc.top,
                                nullptr, nullptr, GetModuleHandleW(nullptr),
                                const_cast<FrameBuffer*>(&fb));
    if (!hwnd) return;
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    MSG msg;
    while (GetMessageW(&msg, nullptr, 0, 0)) {
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
}

int main() {
    core::SceneState scene = buildExp1Scene();

    // Use unified resolution constants from SceneState.h
    const int W = core::kRenderWidth;   // 320
    const int H = core::kRenderHeight;  // 240

    FrameBuffer fb;
    fb.resize(W, H);
    fb.clear(0xFF000000u, 1.0f);

    PipelineConfig cfg;
    cfg.viewportW = W;
    cfg.viewportH = H;
    cfg.cullMode = CullMode::None; // single-sided wall; disable cull for Exp1
    cfg.frontFaceCCW = true;
    cfg.depthTestEnable = true;

    auto onNearClip = [](const ClipLogInfo& info) {
        std::printf("[Exp1 Near Clip] objectId=%d\n", info.objectId);
        std::printf("  start clip=(%.4f, %.4f, %.4f, %.4f) uv=(%.3f, %.3f)\n",
                    info.edgeStartClip.x, info.edgeStartClip.y,
                    info.edgeStartClip.z, info.edgeStartClip.w,
                    info.uvStart.x, info.uvStart.y);
        std::printf("  end   clip=(%.4f, %.4f, %.4f, %.4f) uv=(%.3f, %.3f)\n",
                    info.edgeEndClip.x, info.edgeEndClip.y,
                    info.edgeEndClip.z, info.edgeEndClip.w,
                    info.uvEnd.x, info.uvEnd.y);
        std::printf("  isect clip=(%.4f, %.4f, %.4f, %.4f) uv=(%.3f, %.3f)\n",
                    info.intersectClip.x, info.intersectClip.y,
                    info.intersectClip.z, info.intersectClip.w,
                    info.uvIntersect.x, info.uvIntersect.y);
    };

    RenderPipeline pipe;
    pipe.config = cfg;
    pipe.target = &fb;

    // Execute pipeline using unified SceneState for object W
    std::vector<Fragment> frags = pipe.executeScene(scene, core::W, true, onNearClip);

    // Fragment stage for Exp1: sample checker texture using perspective-correct UV
    const core::Object* wallObj = scene.findObject(core::W);
    int texIdx = (wallObj && wallObj->mat.textureIndex >= 0) ? wallObj->mat.textureIndex : -1;

    for (const Fragment& f : frags) {
        size_t idx = static_cast<size_t>(f.y) * fb.width + f.x;
        core::Vec3 linColor(1.0f, 1.0f, 1.0f);

        if (texIdx >= 0 && texIdx < static_cast<int>(scene.textures.size())) {
            linColor = sampleTextureNearest(scene.textures[texIdx], f.uv.x, f.uv.y);
        } else if (wallObj) {
            linColor = wallObj->mat.albedo;
        }

        // Write gamma-encoded display color to framebuffer
        fb.color[idx] = linearToDisplayRGB(linColor);
    }

    std::printf("Exp1 fragments: %zu (resolution %dx%d, near=%.2f, fovY=%.1f)\n",
                frags.size(), W, H, scene.camera.nearPlane, scene.camera.fovYdeg);
    std::printf("Open window to inspect W checker texture continuity across near clip plane.\n");
    showFramebuffer(fb, L"Exp1 (SceneState): W at z=8 crossing near plane, checker UV continuous");
    return 0;
}
