#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define _CRT_SECURE_NO_WARNINGS

#include <windows.h>
#include <cstdio>
#include <cmath>
#include <vector>
#include <array>
#include "PipelineTypes.h"
#include "Pipeline.h"

using namespace minihall;

static Vec3 sampleChecker(float u, float v) {
    int cx = static_cast<int>(std::floor(u * 8.0f));
    int cy = static_cast<int>(std::floor(v * 8.0f));
    bool odd = ((cx + cy) & 1) != 0;
    return odd ? Vec3(0.95f, 0.95f, 0.95f) : Vec3(0.15f, 0.35f, 0.85f);
}

static ShadedVertex makeWallVertex(float wx, float wy, float wz, float u, float v, const Mat4& vp) {
    ShadedVertex sv;
    Vec4 p(wx, wy, wz, 1.0f);
    sv.clipPos = vp * p;
    sv.worldPos = Vec3(wx, wy, wz);
    sv.vNormal = Vec3(0.0f, 0.0f, 1.0f);
    sv.vUv = Vec2(u, v);
    sv.vColor = Vec3(1.0f, 1.0f, 1.0f);
    sv.invW = (std::fabs(sv.clipPos.w) > 1e-8f) ? (1.0f / sv.clipPos.w) : 0.0f;
    return sv;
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
        BITMAPINFO bmi = {};
        bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bmi.bmiHeader.biWidth = pFb->width;
        bmi.bmiHeader.biHeight = -pFb->height;
        bmi.bmiHeader.biPlanes = 1;
        bmi.bmiHeader.biBitCount = 32;
        bmi.bmiHeader.biCompression = BI_RGB;

        std::vector<uint32_t> dib(static_cast<size_t>(pFb->width) * pFb->height);
        for (size_t i = 0; i < dib.size(); ++i) dib[i] = pFb->color[i];

        StretchDIBits(hdc, 0, 0, pFb->width, pFb->height,
                      0, 0, pFb->width, pFb->height,
                      dib.data(), &bmi, DIB_RGB_COLORS, SRCCOPY);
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
    wc.lpszClassName = L"Exp1PipelineWindow";
    RegisterClassW(&wc);

    RECT rc = { 0, 0, fb.width, fb.height };
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);

    HWND hwnd = CreateWindowExW(0, L"Exp1PipelineWindow", title,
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
    const int W = 800, H = 600;
    FrameBuffer fb;
    fb.resize(W, H);
    fb.clear(0xFF000000u, 1.0f);

    // Camera pushed close to south wall W so top edge crosses near plane
    Vec3 camPos(0.0f, 1.6f, -0.55f);
    Vec3 camTarget(0.0f, 1.6f, -2.0f);
    Vec3 camUp(0.0f, 1.0f, 0.0f);

    Mat4 view = Mat4::lookAt(camPos, camTarget, camUp);
    Mat4 proj = Mat4::perspective(60.0f, static_cast<float>(W) / H, 0.4f, 100.0f);
    Mat4 vp = proj * view;

    ShadedVertex v0 = makeWallVertex(-2.0f, 0.0f, -1.0f, 0.0f, 0.0f, vp);
    ShadedVertex v1 = makeWallVertex( 2.0f, 0.0f, -1.0f, 1.0f, 0.0f, vp);
    ShadedVertex v2 = makeWallVertex( 2.0f, 3.0f, -1.0f, 1.0f, 1.0f, vp);
    ShadedVertex v3 = makeWallVertex(-2.0f, 3.0f, -1.0f, 0.0f, 1.0f, vp);

    std::vector<ShadedVertex> wallTris = { v0, v1, v2, v0, v2, v3 };

    PipelineConfig cfg;
    cfg.viewportW = W;
    cfg.viewportH = H;
    cfg.cullMode = CullMode::None;
    cfg.frontFaceCCW = true;
    cfg.depthTestEnable = true;

    auto onNearClip = [](const ClipLogInfo& info) {
        std::printf("[Exp1 Near Clip]\n");
        std::printf("  start clip=(%.4f, %.4f, %.4f, %.4f) uv=(%.3f, %.3f)\n",
                    info.edgeStartClip.x, info.edgeStartClip.y, info.edgeStartClip.z, info.edgeStartClip.w,
                    info.uvStart.x, info.uvStart.y);
        std::printf("  end   clip=(%.4f, %.4f, %.4f, %.4f) uv=(%.3f, %.3f)\n",
                    info.edgeEndClip.x, info.edgeEndClip.y, info.edgeEndClip.z, info.edgeEndClip.w,
                    info.uvEnd.x, info.uvEnd.y);
        std::printf("  isect clip=(%.4f, %.4f, %.4f, %.4f) uv=(%.3f, %.3f)\n",
                    info.intersectClip.x, info.intersectClip.y, info.intersectClip.z, info.intersectClip.w,
                    info.uvIntersect.x, info.uvIntersect.y);
    };

    RenderPipeline pipe;
    pipe.config = cfg;
    pipe.target = &fb;

    std::vector<Fragment> frags = pipe.execute(wallTris, true, onNearClip);

    // Fragment shading for exp1: checkerboard using perspective-correct UV
    for (const Fragment& f : frags) {
        size_t idx = static_cast<size_t>(f.y) * fb.width + f.x;
        Vec3 col = sampleChecker(f.uv.x, f.uv.y);
        uint32_t r = static_cast<uint32_t>(std::max(0.0f, std::min(1.0f, col.x)) * 255.0f);
        uint32_t g = static_cast<uint32_t>(std::max(0.0f, std::min(1.0f, col.y)) * 255.0f);
        uint32_t b = static_cast<uint32_t>(std::max(0.0f, std::min(1.0f, col.z)) * 255.0f);
        fb.color[idx] = (0xFFu << 24) | (r << 16) | (g << 8) | b;
    }

    std::printf("Exp1 fragments: %zu\n", frags.size());
    showFramebuffer(fb, L"Exp1: Near-plane clip + perspective-correct checker");
    return 0;
}
