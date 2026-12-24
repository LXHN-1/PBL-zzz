// main.cpp —— Flat 着色画面验收程序
// 说明：本文件只负责临时 Low-poly 球体演示和把 CPU 帧缓冲贴到窗口。
//       最终展厅主程序与 GLUT 交互由全组统一接入；C 的着色算法位于 src/shading。
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include <windows.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "Pipeline.h"
#include "flat_shading.h"

using minihall::CullMode;
using minihall::Fragment;
using minihall::FrameBuffer;
using minihall::Mat4;
using minihall::PI;
using minihall::PipelineConfig;
using minihall::RenderPipeline;
using minihall::ShadedVertex;
using minihall::Vec2;
using minihall::Vec3;
using minihall::Vec4;

// 输入：纬线分段 stacks、经线分段 slices、球半径 radius。
// 输出：以原点为中心的三角面列表，每三个连续 ShadedVertex 是一个三角形。
//       世界坐标按外表面逆时针绕序生成；vNormal 仅预留给以后 Gouraud/Phong。
static std::vector<ShadedVertex> makeLowPolySphere(int stacks,
                                                   int slices,
                                                   float radius)
{
    std::vector<ShadedVertex> vertices;
    vertices.reserve(static_cast<std::size_t>(slices) * (stacks - 1) * 6);

    const auto spherePoint = [&](int stack, int slice) -> Vec3 {
        const float theta = PI * static_cast<float>(stack) /
                            static_cast<float>(stacks);
        const float phi = 2.0f * PI * static_cast<float>(slice) /
                          static_cast<float>(slices);
        const float sinTheta = std::sin(theta);

        return Vec3(radius * sinTheta * std::cos(phi),
                    radius * std::cos(theta),
                    radius * sinTheta * std::sin(phi));
    };

    const auto addVertex = [&](const Vec3& position, int stack, int slice) {
        ShadedVertex v;
        v.worldPos = position;
        v.vNormal = normalize(position);
        v.vUv = Vec2(static_cast<float>(slice) / static_cast<float>(slices),
                     static_cast<float>(stack) / static_cast<float>(stacks));
        v.vColor = Vec3(1.0f, 1.0f, 1.0f); // 未着色占位；随后由 C 覆盖
        vertices.push_back(v);
    };

    const auto addTriangle = [&](const Vec3& a, int sa, int ia,
                                 const Vec3& b, int sb, int ib,
                                 const Vec3& c, int sc, int ic) {
        addVertex(a, sa, ia);
        addVertex(b, sb, ib);
        addVertex(c, sc, ic);
    };

    for (int stack = 0; stack < stacks; ++stack) {
        for (int slice = 0; slice < slices; ++slice) {
            const int nextSlice = (slice + 1) % slices;

            const Vec3 p00 = spherePoint(stack, slice);
            const Vec3 p01 = spherePoint(stack, nextSlice);
            const Vec3 p10 = spherePoint(stack + 1, slice);
            const Vec3 p11 = spherePoint(stack + 1, nextSlice);

            // 北极处 p00 == p01，跳过退化三角形。
            if (stack != 0) {
                addTriangle(p00, stack, slice,
                            p01, stack, nextSlice,
                            p10, stack + 1, slice);
            }

            // 南极处 p10 == p11，跳过退化三角形。
            if (stack != stacks - 1) {
                addTriangle(p01, stack, nextSlice,
                            p11, stack + 1, nextSlice,
                            p10, stack + 1, slice);
            }
        }
    }

    return vertices;
}

// 输入：一个已经完成 sRGB 编码的 FrameBuffer 和输出路径。
// 输出：把帧缓冲保存为二进制 PPM（P6）；成功返回 true。
// 作用：便于保留 Flat 验收图，也便于无窗口自动验证。
static bool savePPM(const std::string& path, const FrameBuffer& fb)
{
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }

    out << "P6\n" << fb.width << ' ' << fb.height << "\n255\n";

    for (const uint32_t argb : fb.color) {
        const char rgb[3] = {
            static_cast<char>((argb >> 16) & 0xFFu),
            static_cast<char>((argb >> 8) & 0xFFu),
            static_cast<char>(argb & 0xFFu)
        };
        out.write(rgb, 3);
    }

    return static_cast<bool>(out);
}

// Win32 接收到的重绘消息：把 CPU FrameBuffer 拷贝到窗口客户区。
static LRESULT CALLBACK windowProcedure(HWND hwnd,
                                        UINT message,
                                        WPARAM wParam,
                                        LPARAM lParam)
{
    if (message == WM_CREATE) {
        const auto* create = reinterpret_cast<const CREATESTRUCTW*>(lParam);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA,
                          reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return 0;
    }

    if (message == WM_PAINT) {
        const auto* framebuffer = reinterpret_cast<const FrameBuffer*>(
            GetWindowLongPtrW(hwnd, GWLP_USERDATA));
        if (!framebuffer) {
            return 0;
        }

        PAINTSTRUCT paint;
        const HDC dc = BeginPaint(hwnd, &paint);

        BITMAPINFO info = {};
        info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        info.bmiHeader.biWidth = framebuffer->width;
        info.bmiHeader.biHeight = -framebuffer->height; // top-down
        info.bmiHeader.biPlanes = 1;
        info.bmiHeader.biBitCount = 32;
        info.bmiHeader.biCompression = BI_RGB;

        StretchDIBits(dc,
                      0, 0, framebuffer->width, framebuffer->height,
                      0, 0, framebuffer->width, framebuffer->height,
                      framebuffer->color.data(), &info,
                      DIB_RGB_COLORS, SRCCOPY);

        EndPaint(hwnd, &paint);
        return 0;
    }

    if (message == WM_CLOSE) {
        DestroyWindow(hwnd);
        return 0;
    }

    if (message == WM_DESTROY) {
        PostQuitMessage(0);
        return 0;
    }

    return DefWindowProcW(hwnd, message, wParam, lParam);
}

// 输入：已经完成全部 CPU 计算的 FrameBuffer、窗口标题。
// 输出：创建并显示窗口；消息循环持续到用户关闭窗口后返回。
// 定位：仅用于当前验收，只做“贴屏”，不参与任何三维计算。
static void showFramebuffer(const FrameBuffer& framebuffer,
                            const wchar_t* title)
{
    const wchar_t* className = L"PBLFlatShadingWindow";
    const HINSTANCE instance = GetModuleHandleW(nullptr);

    WNDCLASSW windowClass = {};
    windowClass.lpfnWndProc = windowProcedure;
    windowClass.hInstance = instance;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);
    windowClass.hbrBackground =
        reinterpret_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    windowClass.lpszClassName = className;
    RegisterClassW(&windowClass);

    RECT rect = { 0, 0, framebuffer.width, framebuffer.height };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    const HWND hwnd = CreateWindowExW(
        0, className, title, WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT,
        rect.right - rect.left, rect.bottom - rect.top,
        nullptr, nullptr, instance,
        const_cast<FrameBuffer*>(&framebuffer));

    if (!hwnd) {
        return;
    }

    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    MSG message;
    while (GetMessageW(&message, nullptr, 0, 0)) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
}

int main(int argc, char** argv)
{
    constexpr int WIDTH = 800;
    constexpr int HEIGHT = 600;

    // 1. 创建 CPU 帧缓冲，清成深蓝黑背景。
    FrameBuffer framebuffer;
    framebuffer.resize(WIDTH, HEIGHT);
    framebuffer.clear(0xFF0B1020u, 1.0f);

    // 2. 生成低面数球体。10 x 16 让分面清晰，但轮廓仍保持球形。
    std::vector<ShadedVertex> vertices = makeLowPolySphere(10, 16, 1.30f);

    // 3. 相机和投影。vColor 之外的世界坐标、裁剪坐标在这里补齐。
    const Vec3 cameraPosition(0.0f, 0.45f, 4.90f);
    const Vec3 cameraTarget(0.0f, 0.0f, 0.0f);
    const Vec3 cameraUp(0.0f, 1.0f, 0.0f);

    const Mat4 view = Mat4::lookAt(cameraPosition, cameraTarget, cameraUp);
    const Mat4 projection = Mat4::perspective(
        45.0f, static_cast<float>(WIDTH) / static_cast<float>(HEIGHT),
        0.1f, 100.0f);
    const Mat4 viewProjection = projection * view;

    for (ShadedVertex& vertex : vertices) {
        vertex.clipPos =
            viewProjection * Vec4(vertex.worldPos, 1.0f);
        vertex.invW = (std::fabs(vertex.clipPos.w) > 1e-8f)
                          ? (1.0f / vertex.clipPos.w)
                          : 0.0f;
    }

    // 4. C 的 Flat 路径：每个三角形只算一次光照，写入三个相同 vColor。
    shading::Light light;
    light.position = Vec3(3.0f, 4.0f, 5.0f);
    light.color = Vec3(1.0f, 1.0f, 1.0f);
    light.ambientStrength = 0.12f;

    shading::Material material;
    material.baseColor = Vec3(0.80f, 0.22f, 0.06f);
    material.specularColor = Vec3(1.0f, 0.92f, 0.82f);
    material.shininess = 32.0f;

    shading::applyFlatShading(
        vertices, cameraPosition, light, material);

    // 5. 交给 B 的共用管线：近平面等裁剪、背面剔除、光栅化、Z-buffer。
    PipelineConfig config;
    config.viewportX = 0;
    config.viewportY = 0;
    config.viewportW = WIDTH;
    config.viewportH = HEIGHT;
    config.frontFaceCCW = true;
    config.cullMode = CullMode::Back;
    config.depthTestEnable = true;
    config.depthBias = 0.0f;

    RenderPipeline pipeline;
    pipeline.config = config;
    pipeline.target = &framebuffer;

    const std::vector<Fragment> visibleFragments =
        pipeline.execute(vertices, true);

    // 6. B 只更新深度并返回可见片元；C 把线性颜色做 sRGB 编码后写入颜色缓冲。
    shading::writeFlatFragments(framebuffer, visibleFragments);

    // 7. 保存验收图；无 --headless 参数时弹出窗口持续显示。
    const bool saved = savePPM("build/flat_preview.ppm", framebuffer);
    std::cout << "Flat acceptance: sphere triangles="
              << vertices.size() / 3
              << ", visible fragments=" << visibleFragments.size()
              << ", preview=" << (saved ? "build/flat_preview.ppm" : "save failed")
              << '\n';

    const bool headless = (argc > 1 && std::string(argv[1]) == "--headless");
    if (!headless) {
        showFramebuffer(framebuffer,
                        L"Flat Shading Acceptance - Low-poly Sphere");
    }

    return 0;
}
