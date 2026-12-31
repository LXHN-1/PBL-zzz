// main.cpp —— C 模块画面验收与交互程序
// 说明：当前场景用于验收 Flat/Gouraud/Phong、两张纹理、阴影图与 L/B 移动。
//       几何仍是临时程序化场景；最终会替换为 A 的真实 OBJ/Bezier 展厅。
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

// 先包含项目头文件，避免 <windows.h> 的旧式 near/far 宏影响 core/math3d.h。
#include "core/SceneState.h"
#include "PipelineTypes.h"
#include "shading/color_utils.h"
#include "shading/renderer.h"
#include "shading/shadow_map.h"
#include "shading/texture.h"

#include <windows.h>

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;
constexpr int kShadowResolution = 512;
const core::Vec3 kShadowTarget(4.5f, 0.8f, 4.5f);
const core::Vec3 kDefaultLightPos(4.0f, 3.5f, 2.2f);

core::TriVertex makeVertex(const core::Vec3& position,
                           const core::Vec3& normal,
                           float u,
                           float v)
{
    core::TriVertex vertex;
    vertex.pos = position;
    vertex.normal = normal.normalized();
    vertex.uv = core::Vec3(u, v, 0.0f);
    return vertex;
}

void addTriangle(core::Object& object,
                 const core::TriVertex& a,
                 const core::TriVertex& b,
                 const core::TriVertex& c)
{
    core::Triangle triangle;
    triangle.v[0] = a;
    triangle.v[1] = b;
    triangle.v[2] = c;
    object.tris.push_back(triangle);
}

void addQuad(core::Object& object,
             const core::Vec3& p0, const core::Vec3& p1,
             const core::Vec3& p2, const core::Vec3& p3,
             const core::Vec3& normal,
             float u0, float v0, float u1, float v1,
             float u2, float v2, float u3, float v3)
{
    const core::TriVertex a = makeVertex(p0, normal, u0, v0);
    const core::TriVertex b = makeVertex(p1, normal, u1, v1);
    const core::TriVertex c = makeVertex(p2, normal, u2, v2);
    const core::TriVertex d = makeVertex(p3, normal, u3, v3);
    addTriangle(object, a, b, c);
    addTriangle(object, a, c, d);
}

core::Object makeFloorObject()
{
    core::Object object;
    object.id = core::F;
    object.type = core::ShapeType::Mesh;

    // y=0 地面，法线 +y；u 方向覆盖 6 个棋盘格，v 方向覆盖 4 个棋盘格。
    const core::Vec3 p0(0.0f, 0.0f, 8.0f);
    const core::Vec3 p1(12.0f, 0.0f, 8.0f);
    const core::Vec3 p2(12.0f, 0.0f, 0.0f);
    const core::Vec3 p3(0.0f, 0.0f, 0.0f);
    addQuad(object, p0, p1, p2, p3, core::Vec3(0.0f, 1.0f, 0.0f),
            0.0f, 4.0f, 6.0f, 4.0f, 6.0f, 0.0f, 0.0f, 0.0f);

    object.mat.albedo = core::Vec3(1.0f, 1.0f, 1.0f);
    object.mat.ks = core::Vec3(0.02f, 0.02f, 0.02f);
    object.mat.shininess = 8.0f;
    object.mat.textureIndex = 0;
    return object;
}

core::Object makeWallObject()
{
    core::Object object;
    object.id = core::W;
    object.type = core::ShapeType::Mesh;

    // 南墙 W：z=8，法线 -z；编号网格 UV 不重复。
    const core::Vec3 p0(12.0f, 0.0f, 8.0f);
    const core::Vec3 p1(0.0f, 0.0f, 8.0f);
    const core::Vec3 p2(0.0f, 5.0f, 8.0f);
    const core::Vec3 p3(12.0f, 5.0f, 8.0f);
    addQuad(object, p0, p1, p2, p3, core::Vec3(0.0f, 0.0f, -1.0f),
            0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f);

    object.mat.albedo = core::Vec3(1.0f, 1.0f, 1.0f);
    object.mat.ks = core::Vec3(0.01f, 0.01f, 0.01f);
    object.mat.shininess = 8.0f;
    object.mat.textureIndex = 1;
    return object;
}

core::Object makeSphereObject()
{
    constexpr int stacks = 10;
    constexpr int slices = 16;
    constexpr float radius = 1.10f;
    const core::Vec3 center(7.0f, 1.30f, 5.6f);

    core::Object object;
    object.id = core::E1;
    object.type = core::ShapeType::Mesh;

    const auto spherePoint = [&](int stack, int slice) -> core::Vec3 {
        const float theta = core::kPi * static_cast<float>(stack) /
                            static_cast<float>(stacks);
        const float phi = 2.0f * core::kPi * static_cast<float>(slice) /
                          static_cast<float>(slices);
        const float sinTheta = std::sin(theta);
        return center + core::Vec3(
            radius * sinTheta * std::cos(phi),
            radius * std::cos(theta),
            radius * sinTheta * std::sin(phi));
    };

    const auto sphereVertex = [&](int stack, int slice) -> core::TriVertex {
        const core::Vec3 position = spherePoint(stack, slice);
        return makeVertex(
            position, position - center,
            static_cast<float>(slice) / static_cast<float>(slices),
            static_cast<float>(stack) / static_cast<float>(stacks));
    };

    for (int stack = 0; stack < stacks; ++stack) {
        for (int slice = 0; slice < slices; ++slice) {
            const int nextSlice = (slice + 1) % slices;

            const core::TriVertex v00 = sphereVertex(stack, slice);
            const core::TriVertex v01 = sphereVertex(stack, nextSlice);
            const core::TriVertex v10 = sphereVertex(stack + 1, slice);
            const core::TriVertex v11 = sphereVertex(stack + 1, nextSlice);

            if (stack != 0) {
                addTriangle(object, v00, v01, v10);
            }
            if (stack != stacks - 1) {
                addTriangle(object, v01, v11, v10);
            }
        }
    }

    object.mat.albedo = core::Vec3(0.10f, 0.42f, 0.78f);
    object.mat.ks = core::Vec3(0.95f, 0.98f, 1.0f);
    object.mat.shininess = 64.0f;
    object.mat.textureIndex = -1;
    return object;
}

core::Object makeBlockerObject(float x)
{
    const core::Vec3 center(x, 0.80f, 4.30f);
    constexpr float h = 0.55f;

    core::Object object;
    object.id = core::B;
    object.type = core::ShapeType::Mesh;

    const core::Vec3 px(h, 0.0f, 0.0f);
    const core::Vec3 py(0.0f, h, 0.0f);
    const core::Vec3 pz(0.0f, 0.0f, h);

    const core::Vec3 c0 = center - px - py - pz;
    const core::Vec3 c1 = center + px - py - pz;
    const core::Vec3 c2 = center - px + py - pz;
    const core::Vec3 c3 = center + px + py - pz;
    const core::Vec3 c4 = center - px - py + pz;
    const core::Vec3 c5 = center + px - py + pz;
    const core::Vec3 c6 = center - px + py + pz;
    const core::Vec3 c7 = center + px + py + pz;

    // 六个面均按外表面逆时针绕序。
    addQuad(object, c4, c5, c6, c7, core::Vec3(0, 0, 1), 0, 0, 1, 0, 1, 1, 0, 1); // +z
    addQuad(object, c1, c0, c2, c3, core::Vec3(0, 0, -1), 0, 0, 1, 0, 1, 1, 0, 1); // -z
    addQuad(object, c0, c4, c6, c2, core::Vec3(-1, 0, 0), 0, 0, 1, 0, 1, 1, 0, 1); // -x
    addQuad(object, c5, c1, c3, c7, core::Vec3(1, 0, 0), 0, 0, 1, 0, 1, 1, 0, 1); // +x
    addQuad(object, c2, c6, c7, c3, core::Vec3(0, 1, 0), 0, 0, 1, 0, 1, 1, 0, 1); // +y
    addQuad(object, c0, c1, c5, c4, core::Vec3(0, -1, 0), 0, 0, 1, 0, 1, 1, 0, 1); // -y

    object.mat.albedo = core::Vec3(0.78f, 0.17f, 0.07f);
    object.mat.ks = core::Vec3(0.20f, 0.20f, 0.20f);
    object.mat.shininess = 24.0f;
    object.mat.textureIndex = -1;
    return object;
}

core::SceneState makeDemoScene()
{
    core::SceneState scene;

    scene.camera.pos = core::Vec3(4.5f, 1.60f, 0.55f);
    scene.camera.forward =
        (core::Vec3(4.5f, 1.15f, 6.5f) - scene.camera.pos).normalized();
    scene.camera.up = core::Vec3(0.0f, 1.0f, 0.0f);
    scene.camera.fovYdeg = 68.0f;
    scene.camera.nearPlane = 0.1f;
    scene.camera.farPlane = 50.0f;

    scene.ambient = core::Vec3(0.12f, 0.12f, 0.12f);
    scene.background = core::Vec3(0.0033f, 0.0052f, 0.0144f);

    core::Light light;
    light.pos = kDefaultLightPos;
    light.color = core::Vec3(1.0f, 1.0f, 1.0f);
    light.intensity = 1.0f; // 当前冻结口径忽略
    scene.lights.push_back(light);

    const core::Texture checker = shading::loadTextureFromFile(
        "assets/textures/checker.png",
        core::TextureWrapMode::Repeat,
        core::TextureWrapMode::Repeat);
    const core::Texture grid = shading::loadTextureFromFile(
        "assets/textures/grid_numbers.png",
        core::TextureWrapMode::ClampToEdge,
        core::TextureWrapMode::ClampToEdge);
    scene.textures.push_back(checker);
    scene.textures.push_back(grid);

    scene.objects.push_back(makeFloorObject());
    scene.objects.push_back(makeWallObject());
    scene.objects.push_back(makeSphereObject());
    scene.objects.push_back(makeBlockerObject(3.5f));
    return scene;
}

void setBlockerX(core::SceneState& scene, float x)
{
    core::Object* blocker = scene.findObject(core::B);
    if (!blocker) {
        return;
    }

    const core::Material savedMaterial = blocker->mat;
    *blocker = makeBlockerObject(x);
    blocker->mat = savedMaterial;
}

struct AppState {
    core::SceneState scene;
    shading::ShadowMap shadowMap;
    shading::RenderSettings settings;
    minihall::FrameBuffer framebuffer;

    bool showShadowMap = false;
    bool shadowsEnabled = true;
    bool lightSelected = false;   // false = B，true = L
    float blockerX = 3.5f;

    shading::ShadowMapConfig shadowConfig;
};

void rebuildShadowMap(AppState& app)
{
    app.shadowConfig.resolution = kShadowResolution;
    app.shadowConfig.target = kShadowTarget;
    app.shadowMap = shading::buildShadowMap(app.scene, 0, app.shadowConfig);
}

void renderCurrent(AppState& app)
{
    app.settings.shadowsEnabled = app.shadowsEnabled;

    if (app.showShadowMap) {
        shading::renderShadowMapPreview(app.shadowMap, app.framebuffer);
    } else {
        shading::renderScene(
            app.scene,
            app.shadowsEnabled ? &app.shadowMap : nullptr,
            app.settings,
            kWidth, kHeight,
            app.framebuffer);
    }
}

std::wstring asciiToWide(const char* text)
{
    if (!text) {
        return std::wstring();
    }
    return std::wstring(text, text + std::strlen(text));
}

void updateWindowTitle(HWND hwnd, const AppState& app)
{
    std::wstring title = L"MiniHall C | ";
    if (app.showShadowMap) {
        title += L"Shadow Map Preview";
    } else {
        title += asciiToWide(shading::shadingModeName(app.settings.mode));
        title += app.shadowsEnabled ? L" | Shadows ON" : L" | Shadows OFF";
    }
    title += app.lightSelected ? L" | Move: Light L" : L" | Move: Blocker B";
    title += L" | 1/2/3  L/B  Arrows  V  H  R  Esc";
    SetWindowTextW(hwnd, title.c_str());
}

void handleAppKey(AppState& app, WPARAM key)
{
    switch (key) {
    case '1':
        app.settings.mode = shading::ShadingMode::Flat;
        app.showShadowMap = false;
        break;
    case '2':
        app.settings.mode = shading::ShadingMode::Gouraud;
        app.showShadowMap = false;
        break;
    case '3':
        app.settings.mode = shading::ShadingMode::Phong;
        app.showShadowMap = false;
        break;
    case 'L':
    case 'l':
        app.lightSelected = true;
        break;
    case 'B':
    case 'b':
        app.lightSelected = false;
        break;
    case 'H':
    case 'h':
        app.shadowsEnabled = !app.shadowsEnabled;
        break;
    case 'V':
    case 'v':
        app.showShadowMap = !app.showShadowMap;
        break;
    case 'R':
    case 'r':
        app.scene.lights[0].pos = kDefaultLightPos;
        app.blockerX = 3.5f;
        setBlockerX(app.scene, app.blockerX);
        app.settings.mode = shading::ShadingMode::Phong;
        app.shadowsEnabled = true;
        app.showShadowMap = false;
        app.lightSelected = false;
        rebuildShadowMap(app);
        break;
    case VK_LEFT:
        if (app.lightSelected) {
            app.scene.lights[0].pos.x =
                std::max(0.5f, app.scene.lights[0].pos.x - 0.30f);
        } else {
            app.blockerX = std::max(2.5f, app.blockerX - 0.50f);
            setBlockerX(app.scene, app.blockerX);
        }
        rebuildShadowMap(app);
        break;
    case VK_RIGHT:
        if (app.lightSelected) {
            app.scene.lights[0].pos.x =
                std::min(11.5f, app.scene.lights[0].pos.x + 0.30f);
        } else {
            app.blockerX = std::min(4.5f, app.blockerX + 0.50f);
            setBlockerX(app.scene, app.blockerX);
        }
        rebuildShadowMap(app);
        break;
    case VK_UP:
        if (app.lightSelected) {
            app.scene.lights[0].pos.y =
                std::min(5.0f, app.scene.lights[0].pos.y + 0.20f);
            rebuildShadowMap(app);
        }
        break;
    case VK_DOWN:
        if (app.lightSelected) {
            app.scene.lights[0].pos.y =
                std::max(1.0f, app.scene.lights[0].pos.y - 0.20f);
            rebuildShadowMap(app);
        }
        break;
    default:
        break;
    }

    renderCurrent(app);
}

bool savePPM(const std::string& path, const minihall::FrameBuffer& fb)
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

LRESULT CALLBACK windowProcedure(HWND hwnd,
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
        auto* app = reinterpret_cast<AppState*>(
            GetWindowLongPtrW(hwnd, GWLP_USERDATA));
        if (!app) {
            return 0;
        }

        PAINTSTRUCT paint;
        const HDC dc = BeginPaint(hwnd, &paint);
        const minihall::FrameBuffer& fb = app->framebuffer;

        BITMAPINFO info = {};
        info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        info.bmiHeader.biWidth = fb.width;
        info.bmiHeader.biHeight = -fb.height;
        info.bmiHeader.biPlanes = 1;
        info.bmiHeader.biBitCount = 32;
        info.bmiHeader.biCompression = BI_RGB;

        StretchDIBits(dc,
                      0, 0, fb.width, fb.height,
                      0, 0, fb.width, fb.height,
                      fb.color.data(), &info,
                      DIB_RGB_COLORS, SRCCOPY);
        EndPaint(hwnd, &paint);
        return 0;
    }

    if (message == WM_KEYDOWN) {
        if (wParam == VK_ESCAPE) {
            PostMessageW(hwnd, WM_CLOSE, 0, 0);
            return 0;
        }

        auto* app = reinterpret_cast<AppState*>(
            GetWindowLongPtrW(hwnd, GWLP_USERDATA));
        if (app) {
            handleAppKey(*app, wParam);
            updateWindowTitle(hwnd, *app);
            InvalidateRect(hwnd, nullptr, FALSE);
        }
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

void showApp(AppState& app)
{
    const wchar_t* className = L"PBLFlatGouraudPhongWindow";
    const HINSTANCE instance = GetModuleHandleW(nullptr);

    WNDCLASSW windowClass = {};
    windowClass.lpfnWndProc = windowProcedure;
    windowClass.hInstance = instance;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);
    windowClass.hbrBackground =
        reinterpret_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    windowClass.lpszClassName = className;
    RegisterClassW(&windowClass);

    RECT rect = { 0, 0, kWidth, kHeight };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    const HWND hwnd = CreateWindowExW(
        0, className, L"MiniHall C", WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT,
        rect.right - rect.left, rect.bottom - rect.top,
        nullptr, nullptr, instance, &app);
    if (!hwnd) {
        return;
    }

    updateWindowTitle(hwnd, app);
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    MSG message;
    while (GetMessageW(&message, nullptr, 0, 0)) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
}

bool applyModeArgument(const std::string& value, shading::ShadingMode& mode)
{
    if (value == "flat") {
        mode = shading::ShadingMode::Flat;
        return true;
    }
    if (value == "gouraud") {
        mode = shading::ShadingMode::Gouraud;
        return true;
    }
    if (value == "phong") {
        mode = shading::ShadingMode::Phong;
        return true;
    }
    return false;
}

} // namespace

int main(int argc, char** argv)
{
    AppState app;
    app.scene = makeDemoScene();
    app.settings.mode = shading::ShadingMode::Phong;
    app.settings.shadowsEnabled = true;
    app.shadowsEnabled = true;

    bool headless = false;
    bool forceShadowPreview = false;
    std::string outPath = "build/scene_preview.ppm";

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--headless") {
            headless = true;
        } else if (arg == "--shadow-map") {
            forceShadowPreview = true;
        } else if (arg.rfind("--mode=", 0) == 0) {
            if (!applyModeArgument(arg.substr(7), app.settings.mode)) {
                std::cerr << "Unknown mode: " << arg << '\n';
                return 2;
            }
        } else if (arg.rfind("--out=", 0) == 0) {
            outPath = arg.substr(6);
        } else if (arg.rfind("--blocker-x=", 0) == 0) {
            app.blockerX = std::stof(arg.substr(12));
            app.blockerX = std::clamp(app.blockerX, 2.5f, 4.5f);
            setBlockerX(app.scene, app.blockerX);
        } else if (arg.rfind("--light-x=", 0) == 0) {
            app.scene.lights[0].pos.x = std::stof(arg.substr(10));
        } else if (arg == "--no-shadows") {
            app.shadowsEnabled = false;
        }
    }

    rebuildShadowMap(app);
    app.showShadowMap = forceShadowPreview;
    renderCurrent(app);

    if (headless) {
        const bool saved = savePPM(outPath, app.framebuffer);
        std::cout << "C render: mode="
                  << (forceShadowPreview
                          ? "ShadowMap"
                          : shading::shadingModeName(app.settings.mode))
                  << ", output=" << (saved ? outPath : "save failed")
                  << ", blockerX=" << app.blockerX
                  << ", lightX=" << app.scene.lights[0].pos.x
                  << '\n';
        return saved ? 0 : 1;
    }

    std::cout << "Controls:\n"
              << "  1 = Flat, 2 = Gouraud, 3 = Phong\n"
              << "  L = select light, B = select blocker\n"
              << "  Left/Right = move selected x, Up/Down = light y\n"
              << "  V = shadow-map preview, H = shadows on/off, R = reset, Esc = exit\n";

    showApp(app);
    return 0;
}
