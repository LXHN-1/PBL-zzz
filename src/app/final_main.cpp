// ============================================================================
//  src/app/final_main.cpp  ——  迷你三维展厅：最终主程序（负责人：A / 何植涛）
//
//  本轮定位（final 版）：场景主体只有一件——assets/布光版房间.obj（Blender 建的
//  房间）。原来的"三展品（双环/小黄鸭/苹果）+ 展台 + 南墙 + 地面"全部下线，
//  场景里只剩两件东西：
//    * 房间本体 —— 挂 id = F（接收阴影、但按 shadow_map 的 isShadowCaster
//      规则不作为投射体，小地图也跳过它）；
//    * 挡光物 B —— 房间外可移动的方块，阴影图/实验用的遮挡演示靠它。
//
//  职责边界（与《A成员_main函数编写提示词》一致）：
//    * 只做：场景装配、资源加载、阴影图创建、路线/导航/光追对象创建、主循环、
//            输入处理、视图切换、保存 PPM、贴屏。
//    * 本文件不实现任何渲染算法：三维矩阵/裁剪/光栅化用 B 的管线（经 C 的
//      shading::renderScene 调度），光照/纹理/阴影/sRGB 用 C 的公共接口，
//      求交/反射/调试图用 D 的 RayTracer，路线/相机/小地图用 D 的 Nav2D。
//    * 全组只有一份 core::SceneState；光栅与光追读的是同一个对象、同一个相机。
//
//  房间模型的三个已知事实（决定了下面的写法）：
//    1) 约 177 万三角形 / 250 MB，一次加载就吃掉大量内存，光栅一帧接近 1 秒；
//       光追（320×240 × 每像素全场景求交）不可行，只在小模型或 LOD 上演示。
//    2) mtl 里 28 张 map_Kd 全是建模机上的绝对路径，仓库里没有贴图文件，
//       所以统一走纯色 albedo，不做逐物体纹理。
//    3) 模型的坐标系是 Blender 那套（单位≈米、地面在 y≈-0.21），所以先做
//       绕序校正，再等比归一化装进 12×8 米的展厅，底面落在 y = 0。
//
//  未冻结项一律写作集中配置 + 命令行覆盖，并用 TODO(A)： 标注，不写死成最终答案。
// ============================================================================
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// 先包含项目头文件：<windows.h> 会把 near/far 定义成宏，影响 core/math3d.h 的形参名。
#include "core/SceneState.h"
#include "core/bezier_surface.h"
#include "core/mesh.h"
#include "PipelineTypes.h"
#include "shading/color_utils.h"
#include "shading/renderer.h"
#include "shading/shadow_map.h"
#include "shading/texture.h"
#include "raytrace/RayTracer.h"
#include "nav2d/Nav2D.h"

#include <windows.h>

namespace {

// ============================================================================
//  0. 常量
// ============================================================================
constexpr int    kWindowWidth         = 800;
constexpr int    kWindowHeight        = 600;
constexpr int    kDefaultRenderWidth  = 400;   // 交互时的光栅化分辨率（窗口 2 倍贴屏）
constexpr int    kDefaultRenderHeight = 300;
constexpr int    kShadowResolution    = 512;
constexpr int    kMinimapWidth        = 150;
constexpr int    kMinimapHeight       = 100;
constexpr int    kTimerId             = 1;
constexpr UINT   kTimerIntervalMs     = 16;
constexpr size_t kRayTriangleWarn     = 12000;   // 超过这个三角形数，光追会明显变慢，需二次确认
constexpr size_t kRayTriangleRefuse   = 400000;  // 超过这个数直接拒绝光追（房间 350 万面走不动）

// ============================================================================
//  1. Windows 路径与文本小工具
//     说明：core::loadOBJ / stb 用的是窄字符 ifstream/fopen，Windows 上按 ANSI
//     代码页解释；本工程以 /utf-8 编译，所以中文资源名要按需要做一次 UTF-8→ANSI
//     转换。资源路径再按若干可能的工作目录前缀做一次探测，保证 VS 调试与双击
//     exe 两种启动方式都能找到 assets/。
// ============================================================================
std::wstring utf8ToWide(const std::string& text)
{
    if (text.empty()) {
        return std::wstring();
    }
    const int length = MultiByteToWideChar(CP_UTF8, 0, text.c_str(),
                                           static_cast<int>(text.size()), nullptr, 0);
    if (length <= 0) {
        return std::wstring();
    }
    std::wstring wide(static_cast<size_t>(length), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.c_str(), static_cast<int>(text.size()),
                        &wide[0], length);
    return wide;
}

std::string wideToAnsi(const std::wstring& wide)
{
    if (wide.empty()) {
        return std::string();
    }
    const int length = WideCharToMultiByte(CP_ACP, 0, wide.c_str(),
                                           static_cast<int>(wide.size()),
                                           nullptr, 0, nullptr, nullptr);
    if (length <= 0) {
        return std::string();
    }
    std::string ansi(static_cast<size_t>(length), '\0');
    WideCharToMultiByte(CP_ACP, 0, wide.c_str(), static_cast<int>(wide.size()),
                        &ansi[0], length, nullptr, nullptr);
    return ansi;
}

std::string exeDirectory()
{
    wchar_t buffer[MAX_PATH] = {};
    const DWORD length = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
    if (length == 0 || length >= MAX_PATH) {
        return std::string();
    }
    std::wstring path(buffer, buffer + length);
    const size_t slash = path.find_last_of(L"\\/");
    if (slash == std::wstring::npos) {
        return std::string();
    }
    return wideToAnsi(path.substr(0, slash));
}

bool fileExists(const std::string& utf8Path)
{
    const std::wstring wide = utf8ToWide(utf8Path);
    if (wide.empty()) {
        return false;
    }
    const DWORD attributes = GetFileAttributesW(wide.c_str());
    return attributes != INVALID_FILE_ATTRIBUTES &&
           (attributes & FILE_ATTRIBUTE_DIRECTORY) == 0;
}

// 相对路径 -> 实际可用路径（依次尝试：当前目录、上级目录、exe 所在目录及其上级）
std::string resolveAssetPath(const std::string& relative)
{
    if (relative.empty() || fileExists(relative)) {
        return relative;
    }

    static const char* const kParentPrefixes[] = { "../", "../../", "../../../" };
    for (const char* prefix : kParentPrefixes) {
        const std::string candidate = std::string(prefix) + relative;
        if (fileExists(candidate)) {
            return candidate;
        }
    }

    const std::string exeDir = exeDirectory();
    if (!exeDir.empty()) {
        static const char* const kExeSuffixes[] = { "", "\\..", "\\..\\..", "\\..\\..\\.." };
        for (const char* suffix : kExeSuffixes) {
            const std::string candidate = exeDir + suffix + "\\" + relative;
            if (fileExists(candidate)) {
                return candidate;
            }
        }
    }
    return relative;
}

bool ensureDirectory(const std::wstring& widePath)
{
    const DWORD attributes = GetFileAttributesW(widePath.c_str());
    if (attributes != INVALID_FILE_ATTRIBUTES &&
        (attributes & FILE_ATTRIBUTE_DIRECTORY) != 0) {
        return true;
    }
    return CreateDirectoryW(widePath.c_str(), nullptr) != 0;
}

// OBJ 加载：先按 UTF-8 名直接试，失败再按当前 ANSI 代码页试一次（中文文件名）。
bool loadObjMesh(const std::string& utf8Path, core::Mesh& mesh, std::string& err)
{
    core::Mesh first;
    std::string firstErr;
    if (core::loadOBJ(utf8Path, first, firstErr) && !first.vertices.empty()) {
        mesh = std::move(first);
        return true;
    }

    core::Mesh second;
    std::string secondErr;
    const std::string ansiPath = wideToAnsi(utf8ToWide(utf8Path));
    if (!ansiPath.empty() && ansiPath != utf8Path &&
        core::loadOBJ(ansiPath, second, secondErr) && !second.vertices.empty()) {
        mesh = std::move(second);
        return true;
    }

    err = firstErr;
    if (!secondErr.empty()) {
        err += " / " + secondErr;
    }
    if (err.empty()) {
        err = "无法读取 OBJ";
    }
    return false;
}

// ============================================================================
//  2. 网格装配工具（只做数据整理，不含渲染算法）
// ============================================================================
struct Bounds {
    core::Vec3 min;
    core::Vec3 max;
    bool valid = false;
};

// 稳健包围盒：按分位数裁掉少量"离群顶点"再取包围盒。
// 说明：布光版房间.obj 里只有 142 个顶点（约占 0.008%）跑到了 ±200 的远处
//       （Blender 里留下的废点/曲线残骸），直接取 min/max 会让包围盒从
//       22×15 膨胀到 283×174，归一化后整间房被压成一个小点。所以先按每轴
//       取 lo/hi 分位，用分位盒来定缩放和落点，几何本身一个三角形都不删。
Bounds computeRobustBounds(const std::vector<core::Vec3>& positions, float lo, float hi)
{
    Bounds bounds;
    if (positions.empty()) {
        return bounds;
    }

    // 百万级顶点全排序太慢，按固定步长抽 100 万左右的样本定位分位就够。
    const size_t stride = std::max<size_t>(1, positions.size() / 1000000u);
    std::vector<float> axis[3];
    for (int k = 0; k < 3; ++k) {
        axis[k].reserve(positions.size() / stride + 1);
    }
    for (size_t i = 0; i < positions.size(); i += stride) {
        const core::Vec3& position = positions[i];
        axis[0].push_back(position.x);
        axis[1].push_back(position.y);
        axis[2].push_back(position.z);
    }

    bounds.valid = true;
    for (int k = 0; k < 3; ++k) {
        std::vector<float>& values = axis[k];
        const size_t lowIndex = static_cast<size_t>(
            std::clamp(lo, 0.0f, 1.0f) * static_cast<float>(values.size() - 1));
        const size_t highIndex = static_cast<size_t>(
            std::clamp(hi, 0.0f, 1.0f) * static_cast<float>(values.size() - 1));
        std::nth_element(values.begin(), values.begin() + lowIndex, values.end());
        const float lowValue = values[lowIndex];
        std::nth_element(values.begin(), values.begin() + highIndex, values.end());
        const float highValue = values[highIndex];
        if (k == 0) { bounds.min.x = lowValue; bounds.max.x = highValue; }
        if (k == 1) { bounds.min.y = lowValue; bounds.max.y = highValue; }
        if (k == 2) { bounds.min.z = lowValue; bounds.max.z = highValue; }
    }
    return bounds;
}

// ============================================================================
//  2.5 房间 OBJ 专用加载（按 usemtl 分组 + mtl 的 Kd 当 albedo）
//      核心的 core::loadOBJ 不认 usemtl/mtllib，整间房会退化成同一个颜色；
//      布光版房间有 104 个材质（76 个带 Kd 颜色），所以这里写一个只服务房间的
//      加载器，一次顺序遍历同时做三件事：
//        1) 收 v / vt / vn 三个原始数组（不在解析期展开，省一半内存）；
//        2) 按当前 usemtl 把三角形分进不同 group，各 group 用各自的 Kd 上色；
//        3) 记下全部顶点位置，供分位包围盒（computeRobustBounds）定缩放。
//      250 MB 的文件用 1 MB 缓冲顺序读，不做字符串找行，避免 900 万次 getline。
// ============================================================================
struct RoomGroup {
    std::string                 material;
    core::Vec3                  albedo{ 0.80f, 0.78f, 0.74f };
    bool                        hasKd = false;
    std::vector<core::Triangle> tris;
};

struct RoomLoadResult {
    std::vector<RoomGroup>  groups;
    std::vector<core::Vec3> positions;   // 原始顶点位置（归一化算包围盒用）
    size_t                  triangleCount = 0;
    std::string             error;
    bool                    ok = false;
};

struct MtlColor {
    core::Vec3 kd{ 0.80f, 0.78f, 0.74f };
    bool       hasKd  = false;
    bool       hasMap = false;
};

class ObjLineReader {
public:
    explicit ObjLineReader(const std::string& path)
        : buffer_(kBufferSize)
    {
        // 中文文件名：先按 UTF-8 直接开，失败再按 ANSI 代码页转一次（窄字符 ifstream 的限制）
        stream_.open(path, std::ios::binary);
        if (!stream_.is_open()) {
            const std::string ansiPath = wideToAnsi(utf8ToWide(path));
            if (!ansiPath.empty() && ansiPath != path) {
                stream_.clear();
                stream_.open(ansiPath, std::ios::binary);
            }
        }
        buffered_ = stream_.is_open();
    }

    bool good() const { return buffered_; }

    bool readLine(std::string& line)
    {
        line.clear();
        while (true) {
            if (cursor_ == length_) {
                stream_.read(buffer_.data(), static_cast<std::streamsize>(buffer_.size()));
                length_ = static_cast<size_t>(stream_.gcount());
                cursor_ = 0;
                if (length_ == 0) {
                    return !line.empty();
                }
            }
            const char* begin = buffer_.data() + cursor_;
            const void* found = std::memchr(begin, '\n', length_ - cursor_);
            if (found) {
                const char* end = static_cast<const char*>(found);
                line.append(begin, static_cast<size_t>(end - begin));
                cursor_ += static_cast<size_t>(end - begin) + 1;
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                return true;
            }
            line.append(begin, length_ - cursor_);
            cursor_ = length_;
        }
    }

private:
    static constexpr size_t kBufferSize = 1u << 20;
    std::ifstream       stream_;
    std::vector<char>   buffer_;      // 1 MB 走堆，不能放栈上（默认栈只有 1 MB）
    size_t              length_ = 0;
    size_t              cursor_ = 0;
    bool                buffered_ = false;
};

// 跳过空格类字符（空格 / 制表符）
inline void skipSpaces(const char*& p)
{
    while (*p == ' ' || *p == '\t' || *p == '\r') {
        ++p;
    }
}

inline bool readFloat(const char*& p, float& out)
{
    skipSpaces(p);
    char* end = nullptr;
    const float value = std::strtof(p, &end);
    if (end == p) {
        return false;
    }
    out = value;
    p = end;
    return true;
}

inline bool readInt(const char*& p, int& out)
{
    skipSpaces(p);
    char* end = nullptr;
    const long value = std::strtol(p, &end, 10);
    if (end == p) {
        return false;
    }
    out = static_cast<int>(value);
    p = end;
    return true;
}

// 解析 mtl：只取 newmtl 的名字、Kd 颜色、是否有 map_Kd（贴图文件仓库里没有，只做标记）
bool parseMtlColors(const std::string& utf8Path,
                    std::map<std::string, MtlColor>& out)
{
    ObjLineReader reader(utf8Path);
    if (!reader.good()) {
        return false;
    }

    std::string line;
    std::string current;
    while (reader.readLine(line)) {
        if (line.rfind("newmtl ", 0) == 0) {
            current = line.substr(7);
            while (!current.empty() && (current.back() == ' ' || current.back() == '\t')) {
                current.pop_back();
            }
            out[current] = MtlColor();
        } else if (!current.empty() && line.rfind("Kd ", 0) == 0) {
            const char* p = line.c_str() + 3;
            float rgb[3] = { 0.8f, 0.8f, 0.8f };
            bool ok = true;
            for (int i = 0; i < 3 && ok; ++i) {
                ok = readFloat(p, rgb[i]);
            }
            if (ok) {
                MtlColor& entry = out[current];
                entry.kd = core::Vec3(rgb[0], rgb[1], rgb[2]);
                entry.hasKd = true;
            }
        } else if (!current.empty() && line.rfind("map_Kd ", 0) == 0) {
            out[current].hasMap = true;
        }
    }
    return true;
}

// 房间 OBJ 顺序解析：一次遍历拿到分组三角形 + 原始顶点位置
bool loadRoomObj(const std::string& utf8Path, RoomLoadResult& result)
{
    ObjLineReader reader(utf8Path);
    if (!reader.good()) {
        result.error = "无法打开文件";
        return false;
    }

    std::vector<core::Vec3> normals;
    std::vector<core::Vec3> uvs;
    std::map<std::string, size_t> groupIndex;
    std::string currentMaterial;
    std::string line;

    std::vector<int> faceV;
    std::vector<int> faceT;
    std::vector<int> faceN;
    faceV.reserve(8);
    faceT.reserve(8);
    faceN.reserve(8);

    auto groupOf = [&](const std::string& name) -> RoomGroup& {
        auto found = groupIndex.find(name);
        if (found != groupIndex.end()) {
            return result.groups[found->second];
        }
        RoomGroup group;
        group.material = name;
        result.groups.push_back(std::move(group));
        groupIndex[name] = result.groups.size() - 1;
        return result.groups.back();
    };

    while (reader.readLine(line)) {
        if (line.size() < 2) {
            continue;
        }
        const char c0 = line[0];
        const char c1 = line[1];

        if (c0 == 'v' && c1 == ' ') {
            const char* p = line.c_str() + 2;
            core::Vec3 position(0.0f, 0.0f, 0.0f);
            if (readFloat(p, position.x) && readFloat(p, position.y) && readFloat(p, position.z)) {
                result.positions.push_back(position);
            }
        } else if (c0 == 'v' && c1 == 't') {
            const char* p = line.c_str() + 3;
            core::Vec3 uv(0.0f, 0.0f, 0.0f);
            if (readFloat(p, uv.x) && readFloat(p, uv.y)) {
                uvs.push_back(uv);
            }
        } else if (c0 == 'v' && c1 == 'n') {
            const char* p = line.c_str() + 3;
            core::Vec3 normal(0.0f, 0.0f, 0.0f);
            if (readFloat(p, normal.x) && readFloat(p, normal.y) && readFloat(p, normal.z)) {
                normals.push_back(normal);
            }
        } else if (c0 == 'f' && c1 == ' ') {
            faceV.clear();
            faceT.clear();
            faceN.clear();

            const char* p = line.c_str() + 2;
            while (true) {
                skipSpaces(p);
                if (*p == '\0') {
                    break;
                }
                int vIndex = 0;
                int tIndex = 0;
                int nIndex = 0;
                if (!readInt(p, vIndex)) {
                    break;
                }
                if (*p == '/') {
                    ++p;
                    if (*p != '/') {
                        readInt(p, tIndex);
                    }
                    if (*p == '/') {
                        ++p;
                        readInt(p, nIndex);
                    }
                }
                faceV.push_back(vIndex);
                faceT.push_back(tIndex);
                faceN.push_back(nIndex);
            }

            const int faceVertexCount = static_cast<int>(faceV.size());
            if (faceVertexCount < 3) {
                continue;
            }

            // OBJ 索引 1 起；负数表示从末尾倒数
            auto toZeroBased = [](int index, size_t count) -> int {
                if (index > 0) {
                    return index - 1;
                }
                if (index < 0) {
                    return static_cast<int>(count) + index;
                }
                return -1;
            };

            RoomGroup& group = groupOf(currentMaterial);
            for (int i = 1; i + 1 < faceVertexCount; ++i) {
                const int corners[3] = { 0, i, i + 1 };
                core::Triangle triangle;
                bool valid = true;
                for (int k = 0; k < 3; ++k) {
                    const int corner = corners[k];
                    const int positionIndex = toZeroBased(faceV[corner],
                                                          result.positions.size());
                    if (positionIndex < 0 ||
                        static_cast<size_t>(positionIndex) >= result.positions.size()) {
                        valid = false;
                        break;
                    }
                    core::TriVertex& vertex = triangle.v[k];
                    vertex.pos = result.positions[static_cast<size_t>(positionIndex)];

                    vertex.normal = core::Vec3(0.0f, 0.0f, 0.0f);
                    const int normalIndex = toZeroBased(faceN[corner], normals.size());
                    if (normalIndex >= 0 && static_cast<size_t>(normalIndex) < normals.size()) {
                        vertex.normal = normals[static_cast<size_t>(normalIndex)];
                    }

                    vertex.uv = core::Vec3(0.0f, 0.0f, 0.0f);
                    const int uvIndex = toZeroBased(faceT[corner], uvs.size());
                    if (uvIndex >= 0 && static_cast<size_t>(uvIndex) < uvs.size()) {
                        vertex.uv = uvs[static_cast<size_t>(uvIndex)];
                    }
                }
                if (!valid) {
                    continue;
                }
                group.tris.push_back(triangle);
                ++result.triangleCount;
            }
        } else if (line.rfind("usemtl ", 0) == 0) {
            currentMaterial = line.substr(7);
            while (!currentMaterial.empty() &&
                   (currentMaterial.back() == ' ' || currentMaterial.back() == '\t')) {
                currentMaterial.pop_back();
            }
        }
    }

    result.ok = result.triangleCount > 0;
    if (!result.ok) {
        result.error = "OBJ 里没有可用三角面";
    }
    return result.ok;
}

// 房间是 Blender 导出的，绕序可能整体反了：用"面几何法线 vs 顶点法线"投票决定。
void fixRoomWinding(std::vector<RoomGroup>& groups)
{
    long long agree = 0;
    long long disagree = 0;
    for (const RoomGroup& group : groups) {
        for (const core::Triangle& triangle : group.tris) {
            const core::Vec3 geometric =
                (triangle.v[1].pos - triangle.v[0].pos).cross(
                    triangle.v[2].pos - triangle.v[0].pos);
            const core::Vec3 averaged = triangle.v[0].normal + triangle.v[1].normal +
                                        triangle.v[2].normal;
            if (geometric.length() < 1e-9f || averaged.length() < 1e-6f) {
                continue;
            }
            if (geometric.dot(averaged) < 0.0f) {
                ++disagree;
            } else {
                ++agree;
            }
        }
    }
    if (disagree <= agree) {
        return;
    }
    for (RoomGroup& group : groups) {
        for (core::Triangle& triangle : group.tris) {
            std::swap(triangle.v[1], triangle.v[2]);
        }
    }
}

// 零法线兜底 + 应用模型矩阵（平移/旋转/等比缩放），一次遍历做完
void transformRoomGroups(std::vector<RoomGroup>& groups, const core::Mat4& model)
{
    for (RoomGroup& group : groups) {
        for (core::Triangle& triangle : group.tris) {
            const core::Vec3 geometric =
                (triangle.v[1].pos - triangle.v[0].pos).cross(
                    triangle.v[2].pos - triangle.v[0].pos);
            core::Vec3 fallback(0.0f, 1.0f, 0.0f);
            if (geometric.length() > 1e-9f) {
                fallback = geometric.normalized();
            }
            for (int k = 0; k < 3; ++k) {
                if (triangle.v[k].normal.length() < 1e-6f) {
                    triangle.v[k].normal = fallback;
                }
                triangle.v[k].pos = model.transformPoint(triangle.v[k].pos);
                triangle.v[k].normal = transformNormal(model, triangle.v[k].normal).normalized();
            }
        }
    }
}

// 用 OBJ 自带顶点法线判断整体绕序是否与面几何法线相反；相反则交换后两个索引。
// 说明：B 的管线固定按逆时针为正面做背面剔除，某些导出器（Blender/C4D 的
//       不同选项）会给出反向绕序，不校正的话展品会整片被剔掉。
void fixWindingByNormals(core::Mesh& mesh)
{
    int agree = 0;
    int disagree = 0;
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const core::Vertex& a = mesh.vertices[mesh.indices[i]];
        const core::Vertex& b = mesh.vertices[mesh.indices[i + 1]];
        const core::Vertex& c = mesh.vertices[mesh.indices[i + 2]];
        const core::Vec3 geometric = (b.pos - a.pos).cross(c.pos - a.pos);
        const core::Vec3 averaged = a.normal + b.normal + c.normal;
        if (geometric.length() < 1e-9f || averaged.length() < 1e-6f) {
            continue;
        }
        if (geometric.dot(averaged) < 0.0f) {
            ++disagree;
        } else {
            ++agree;
        }
    }
    if (disagree <= agree) {
        return;
    }
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        std::swap(mesh.indices[i + 1], mesh.indices[i + 2]);
    }
}

// Mesh（世界空间）-> core::Object::tris；缺法线的角点用几何法线兜底。
void appendMeshTriangles(const core::Mesh& mesh, core::Object& object)
{
    object.tris.reserve(object.tris.size() + mesh.indices.size() / 3);
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        if (mesh.indices[i] >= mesh.vertices.size() ||
            mesh.indices[i + 1] >= mesh.vertices.size() ||
            mesh.indices[i + 2] >= mesh.vertices.size()) {
            continue;
        }

        core::Triangle triangle;
        for (int k = 0; k < 3; ++k) {
            const core::Vertex& source = mesh.vertices[mesh.indices[i + k]];
            triangle.v[k].pos = source.pos;
            triangle.v[k].normal = source.normal;
            triangle.v[k].uv = source.uv;
        }

        const core::Vec3 geometric =
            (triangle.v[1].pos - triangle.v[0].pos).cross(
                triangle.v[2].pos - triangle.v[0].pos);
        core::Vec3 fallback(0.0f, 1.0f, 0.0f);
        if (geometric.length() > 1e-9f) {
            fallback = geometric.normalized();
        }
        for (int k = 0; k < 3; ++k) {
            if (triangle.v[k].normal.length() < 1e-6f) {
                triangle.v[k].normal = fallback;
            }
        }
        object.tris.push_back(triangle);
    }
}

// ============================================================================
//  3. 场景配置（final 版：场景主体只有一件事——assets/布光版房间.obj）
//     TODO(A)：房间的缩放/落点/灯位仍可调，按最终展示效果冻结。
// ============================================================================
enum class Preset {
    Room,     // assets/布光版房间.obj：原始模型（约 177 万三角形）
    RoomLod   // assets/布光版房间_lod.obj：离线减面版（文件存在才有；交互与光追都快）
};

struct RoomConfig {
    std::string objFile;           // 相对 assets/ 的文件名
    std::string mtlFile;           // 相对 assets/ 的 mtl 文件名（颜色来源）

    // 归一化：等比缩放后让房间正好装进 12×8 米的展厅，底面落在 y = 0
    bool       fitToHall    = true;
    float      fitWidth     = core::kHallWidth;
    float      fitDepth     = core::kHallDepth;
    float      uniformScale = 1.0f;                       // fitToHall = false 时生效
    float      boundsLo     = 0.002f;                     // 分位盒下界（裁极少数离群点）
    float      boundsHi     = 0.998f;                     // 分位盒上界
    core::Vec3 floorCenter{ 0.5f * core::kHallWidth, 0.0f, 0.5f * core::kHallDepth };
    float      rotYDeg      = 0.0f;                       // 绕 y 旋转，调整朝向

    core::Vec3 albedo{ 0.80f, 0.78f, 0.74f };
    core::Vec3 ks{ 0.06f, 0.06f, 0.06f };
    float      shininess = 16.0f;
};

struct SceneConfig {
    RoomConfig room;

    // 主灯：房间是开顶的（Blender 里没做天花板），灯放在屋顶上方从斜上方打进房间，
    // 这样床、鸭子、抱枕都落在各自的阴影里，阴影图也铺得满。
    core::Vec3 lightPos{ 4.60f, 3.60f, 3.00f };
    core::Vec3 lightColor{ 1.00f, 0.97f, 0.92f };
    core::Vec3 ambient{ 0.16f, 0.16f, 0.17f };
    core::Vec3 background{ 0.004f, 0.005f, 0.008f };

    core::Vec3 shadowTarget{ 5.60f, 0.80f, 3.60f };
    float      shadowFovYdeg = 120.0f;
    float      shadowNear    = 1.0f;
    float      shadowFar     = 12.0f;
};

RoomConfig makeRoomConfig(Preset preset)
{
    RoomConfig room;
    room.objFile = (preset == Preset::RoomLod) ? "布光版房间_lod.obj"
                                              : "布光版房间.obj";
    room.mtlFile = "布光版房间.mtl";
    return room;
}

SceneConfig makeSceneConfig(Preset preset)
{
    SceneConfig config;
    config.room = makeRoomConfig(preset);
    return config;
}

// ============================================================================
//  4. （已下线）挡光物 B：本轮场景换成"布光版房间"后，房间本体自己就是投影体，
//      不再需要额外的方块；原来的 makeBlockerObject / addQuad 已删除。
// ============================================================================

// ============================================================================
//  5. 房间：加载 OBJ → 绕序校正 → 等比归一化（装进 12×8 展厅）→ 世界空间三角形
// ============================================================================
// 模型矩阵：平移(floorCenter) · 绕 y 旋转 · 均匀缩放 · 把"底面中心"搬到原点
// （缩放按 x/z 的长边取等比，保证房间比例不变形；y 方向天然落在 0 上方）
core::Mat4 makeRoomModel(const Bounds& bounds, float uniformScale,
                         const RoomConfig& config)
{
    core::Vec3 pivot(0.0f, 0.0f, 0.0f);
    if (bounds.valid) {
        pivot = core::Vec3(
            0.5f * (bounds.min.x + bounds.max.x),
            bounds.min.y,
            0.5f * (bounds.min.z + bounds.max.z));
    }

    const float scale = (uniformScale > 1e-9f) ? uniformScale : 1.0f;
    const core::Mat4 rotation = core::matRotate(
        core::Vec3(0.0f, 1.0f, 0.0f), config.rotYDeg * core::kPi / 180.0f);
    const core::Mat4 outer = core::matModel(config.floorCenter, rotation,
                                            core::Vec3(scale, scale, scale));
    const core::Mat4 inner = core::matTranslation(
        core::Vec3(-pivot.x, -pivot.y, -pivot.z));
    return core::Mat4::multiply(outer, inner);
}

// ============================================================================
//  6. 最终场景工厂（房间里只有两件东西：房间本体 = F，挡光物 = B）
// ============================================================================
// 归一化缩放：等比，取 x/z 里较长的那条边贴满 fitWidth×fitDepth，短边留空
float computeRoomScale(const Bounds& bounds, const RoomConfig& config)
{
    if (!config.fitToHall || !bounds.valid) {
        return (config.uniformScale > 1e-9f) ? config.uniformScale : 1.0f;
    }
    const core::Vec3 size = bounds.max - bounds.min;
    const float sx = (size.x > 1e-6f) ? config.fitWidth / size.x : 1.0f;
    const float sz = (size.z > 1e-6f) ? config.fitDepth / size.z : 1.0f;
    return (sx < sz) ? sx : sz;
}

core::SceneState makeFinalScene(const SceneConfig& config,
                                std::vector<std::string>& log)
{
    core::SceneState scene;

    // ---- 相机（初值，之后每帧由 Navigator::camera() 覆盖）----
    scene.camera.pos = core::Vec3(2.0f, core::kCameraHeight, 1.0f);
    scene.camera.forward = core::Vec3(0.3f, -0.05f, 1.0f).normalized();
    scene.camera.up = core::Vec3(0.0f, 1.0f, 0.0f);
    scene.camera.fovYdeg = core::kDefaultFovYdeg;
    scene.camera.nearPlane = core::kDefaultNear;
    scene.camera.farPlane = core::kDefaultFar;

    scene.ambient = config.ambient;
    scene.background = config.background;

    // ---- 灯：当前 C/D 口径忽略 intensity 与距离衰减，保留字段备用 ----
    core::Light light;
    light.pos = config.lightPos;
    light.color = config.lightColor;
    light.intensity = 1.0f;
    scene.lights.push_back(light);

    // ---- 房间本体 ----
    // 挂 id = F：① 接收阴影但不作为投射体（见 shading/shadow_map 的 isShadowCaster），
    //            ② 小地图对它一律跳过，地图上只剩展厅外框 + 路线 + 箭头。
    // 颜色：按 usemtl 分组，每组取 mtl 里的 Kd 当 albedo（104 个材质里 76 个有 Kd）；
    //       28 个只写了 map_Kd 的材质，贴图文件在仓库里没有，退化成 config 里的中性色。
    std::map<std::string, MtlColor> mtlColors;
    const std::string mtlPath = resolveAssetPath("assets/" + config.room.mtlFile);
    if (!parseMtlColors(mtlPath, mtlColors) || mtlColors.empty()) {
        log.push_back("警告：mtl 没读到（" + mtlPath + "），房间将统一用中性色。");
    }

    const std::string roomPath = resolveAssetPath("assets/" + config.room.objFile);
    RoomLoadResult room;
    if (loadRoomObj(roomPath, room)) {
        fixRoomWinding(room.groups);

        // 用分位盒（不是 min/max）来定缩放：模型里有 142 个离群顶点会把包围盒撑大十几倍。
        const Bounds bounds = computeRobustBounds(room.positions, config.room.boundsLo,
                                                  config.room.boundsHi);

        const float scale = computeRoomScale(bounds, config.room);

        std::vector<core::Vec3>().swap(room.positions);   // 归一化算完就把顶点表还掉
        transformRoomGroups(room.groups, makeRoomModel(bounds, scale, config.room));

        size_t coloredGroups = 0;
        size_t usedGroups = 0;
        for (RoomGroup& group : room.groups) {
            if (group.tris.empty()) {
                continue;
            }
            core::Object object;
            object.id = core::F;
            object.type = core::ShapeType::Mesh;

            core::Vec3 albedo = config.room.albedo;
            const auto found = mtlColors.find(group.material);
            if (found != mtlColors.end() && found->second.hasKd) {
                albedo = found->second.kd;
                ++coloredGroups;
            }
            object.mat.albedo = albedo;
            object.mat.ks = config.room.ks;
            object.mat.shininess = config.room.shininess;
            object.mat.textureIndex = -1;
            object.tris = std::move(group.tris);

            scene.objects.push_back(std::move(object));
            ++usedGroups;
        }

        char buffer[512];
        std::snprintf(buffer, sizeof(buffer),
                      "房间 <- %s：%zu 个三角形，%zu 个材质分组（其中 %zu 组有 Kd 颜色），"
                      "归一化缩放 %.5f",
                      roomPath.c_str(), room.triangleCount, usedGroups, coloredGroups,
                      static_cast<double>(scale));
        log.push_back(buffer);
    } else {
        // 兜底：专用分组解析失败时退回组内 core::loadOBJ 的老路径。
        // 代价是整间房一个颜色，但至少不会只剩挡光物。
        core::Mesh fallbackMesh;
        std::string fallbackErr;
        if (loadObjMesh(roomPath, fallbackMesh, fallbackErr)) {
            fixWindingByNormals(fallbackMesh);
            std::vector<core::Vec3> positions;
            positions.reserve(fallbackMesh.vertices.size());
            for (const core::Vertex& vertex : fallbackMesh.vertices) {
                positions.push_back(vertex.pos);
            }
            const Bounds bounds = computeRobustBounds(positions, config.room.boundsLo,
                                                      config.room.boundsHi);
            const float scale = computeRoomScale(bounds, config.room);
            fallbackMesh.applyModel(makeRoomModel(bounds, scale, config.room));

            core::Object object;
            object.id = core::F;
            object.type = core::ShapeType::Mesh;
            object.mat.albedo = config.room.albedo;
            object.mat.ks = config.room.ks;
            object.mat.shininess = config.room.shininess;
            object.mat.textureIndex = -1;
            appendMeshTriangles(fallbackMesh, object);
            scene.objects.push_back(std::move(object));

            char buffer[512];
            std::snprintf(buffer, sizeof(buffer),
                          "房间（兜底整块路径）<- %s：%zu 个三角形，归一化缩放 %.5f",
                          roomPath.c_str(), fallbackMesh.triangleCount(),
                          static_cast<double>(scale));
            log.push_back(buffer);
            log.push_back("注意：分组解析报错（" + room.error + "），本次房间只有单一颜色。");
        } else {
            log.push_back("错误：房间模型加载失败（" + roomPath + "）：" + room.error +
                          " / " + fallbackErr + "；画面会是空的。");
        }
    }

    return scene;
}

// ============================================================================
//  7. 路线与导航（TODO(A)：控制点、P1 弧长、速度都要和 D 对齐后冻结）
// ============================================================================
struct RouteConfig {
    std::vector<pbl::Vec2> points;
    float walkSpeed        = 0.55f;   // 米/秒
    float pauseArcFraction = 0.97f;   // P1 位置 = 总弧长 × 该比例（未冻结前的占位）
    float pauseArcS        = -1.0f;   // >= 0 时直接按米数指定，优先级更高
};

RouteConfig makeRouteConfig()
{
    RouteConfig config;
    // 7 个控制点 = 2 段三次 Bézier（点数必须为 3k+1）。
    // 房间的开口朝 +x/+z 的右前侧，所以路线从右前角斜着"走进房间"：
    // 起步时整间房（绿熊、床、鸭子、窗帘、镜子、窗）都在画面里，末段向左略收，
    // 停在 (10.6, 6.4) 附近当 P1。走 2 米、0.55 m/s，约 3.7 秒到 P1。
    config.points = {
        pbl::Vec2(11.90f, 7.90f),
        pbl::Vec2(11.62f, 7.38f),
        pbl::Vec2(11.38f, 7.10f),
        pbl::Vec2(11.24f, 7.00f),
        pbl::Vec2(11.16f, 6.92f),
        pbl::Vec2(11.10f, 6.84f),
        pbl::Vec2(11.00f, 6.75f),
    };
    return config;
}

// ============================================================================
//  8. 应用状态与渲染调度
// ============================================================================
enum class ViewMode { Raster, Ray, ShadowMap };

const char* viewModeName(ViewMode mode)
{
    switch (mode) {
    case ViewMode::Raster:    return "Raster";
    case ViewMode::Ray:       return "Ray";
    case ViewMode::ShadowMap: return "ShadowMap";
    }
    return "?";
}

const char* rayModeName(pbl::ShadeMode mode)
{
    switch (mode) {
    case pbl::ShadeMode::Lit:      return "Lit";
    case pbl::ShadeMode::GeoNormal:return "GeoNormal";
    case pbl::ShadeMode::ObjectId: return "ObjectId";
    case pbl::ShadeMode::Albedo:   return "Albedo";
    }
    return "?";
}

struct AppState {
    core::SceneState scene;
    SceneConfig config;

    shading::ShadowMap       shadowMap;
    shading::ShadowMapConfig shadowConfig;
    shading::RenderSettings  settings;
    minihall::FrameBuffer    framebuffer;      // 光栅化：C 输出的 8 位 sRGB
    minihall::FrameBuffer    displayBuffer;    // 贴屏用（把光追/阴影图也统一成 8 位 ARGB）

    pbl::Framebuffer    rayFramebuffer;        // 光追：线性 RGB
    pbl::RenderOptions  rayOptions;
    bool                rayValid = false;
    bool                rayStale = true;       // 相机变了但还没重出光追图
    bool                rayHeavyConfirmed = false;
    bool                cameraOverride = false;  // --cam= 给了固定机位时不再用 Navigator 覆盖

    pbl::BezierRoute            route;
    std::unique_ptr<pbl::Navigator> navigator;
    std::unique_ptr<pbl::RayTracer> tracer;

    pbl::Canvas        minimap{ kMinimapWidth, kMinimapHeight };
    pbl::MiniMapStyle  minimapStyle;

    ViewMode    viewMode      = ViewMode::Raster;
    bool        shadowsEnabled = true;
    int         renderWidth   = kDefaultRenderWidth;
    bool        rayResExplicit = false;  // --res= 显式给了才让光追跟随，否则按核心常量 320×240
    int         renderHeight  = kDefaultRenderHeight;
    float       lastFrameMs   = 0.0f;
    ULONGLONG   lastTick      = 0;

    bool        needsRedraw   = true;
};

size_t countSceneTriangles(const core::SceneState& scene)
{
    size_t total = 0;
    for (const core::Object& object : scene.objects) {
        total += object.tris.size();
    }
    return total;
}

void rebuildShadowMap(AppState& app)
{
    app.shadowConfig.resolution = kShadowResolution;
    app.shadowConfig.target     = app.config.shadowTarget;
    app.shadowConfig.fovYdeg    = app.config.shadowFovYdeg;
    app.shadowConfig.nearPlane  = app.config.shadowNear;
    app.shadowConfig.farPlane   = app.config.shadowFar;

    // 房间本体平时挂 F（接收阴影、不进投射体集合、小地图也跳过它）；
    // 建阴影图时临时借一个"会投影"的 id（S），画完立刻还原成 F。
    // 这样既让 512² 深度图里真的有房间（床/鸭子/抱枕各自的影子），
    // 又不会让 Nav2D 的小地图被 105 个方块铺满。
    std::vector<core::Object*> restored;
    restored.reserve(app.scene.objects.size());
    for (core::Object& object : app.scene.objects) {
        if (object.id == core::F) {
            object.id = core::S;
            restored.push_back(&object);
        }
    }

    app.shadowMap = shading::buildShadowMap(app.scene, 0, app.shadowConfig);

    for (core::Object* object : restored) {
        object->id = core::F;
    }
}

void syncCamera(AppState& app)
{
    if (app.cameraOverride) {
        return;   // --cam= / --look= 指定了固定机位：出验收图时用，不被漫游覆盖
    }
    if (app.navigator) {
        app.scene.camera = app.navigator->camera();
        app.rayStale = true;
    }
}

void blitCanvasTo(minihall::FrameBuffer& target, const pbl::Canvas& canvas,
                  int originX, int originY)
{
    for (int y = 0; y < canvas.height(); ++y) {
        const int destinationY = originY + y;
        if (destinationY < 0 || destinationY >= target.height) {
            continue;
        }
        for (int x = 0; x < canvas.width(); ++x) {
            const int destinationX = originX + x;
            if (destinationX < 0 || destinationX >= target.width) {
                continue;
            }
            const pbl::Color3 color = canvas.pixel(x, y);
            target.color[static_cast<size_t>(destinationY) *
                             static_cast<size_t>(target.width) +
                         static_cast<size_t>(destinationX)] =
                0xFF000000u |
                (static_cast<uint32_t>(color.r) << 16) |
                (static_cast<uint32_t>(color.g) << 8) |
                static_cast<uint32_t>(color.b);
        }
    }
}

// 小地图叠加到"显示缓冲"左上角：光栅、光追两种视图都会叠（阴影图预览不叠）
void drawMinimap(AppState& app)
{
    if (!app.navigator) {
        return;
    }
    pbl::drawMiniMap(app.minimap, app.scene, app.route, *app.navigator, app.minimapStyle);
    blitCanvasTo(app.displayBuffer, app.minimap, 8, 8);
}

void composeFromRaster(AppState& app)
{
    app.displayBuffer = app.framebuffer;
}

void composeFromShadowMap(AppState& app)
{
    shading::renderShadowMapPreview(app.shadowMap, app.framebuffer);
    app.displayBuffer = app.framebuffer;
}

// 光追图是线性 RGB：显示前必须过一次 C 的 sRGB 编码，不能二次 gamma。
void composeFromRay(AppState& app)
{
    const int width  = app.rayFramebuffer.w;
    const int height = app.rayFramebuffer.h;
    if (width <= 0 || height <= 0) {
        app.displayBuffer.resize(app.renderWidth, app.renderHeight);
        app.displayBuffer.clear(shading::packLinearRgbToArgb(app.scene.background));
        return;
    }
    app.displayBuffer.resize(width, height);
    for (size_t i = 0; i < app.rayFramebuffer.pix.size(); ++i) {
        app.displayBuffer.color[i] =
            shading::packLinearRgbToArgb(app.rayFramebuffer.pix[i]);
    }
}

void renderRaster(AppState& app)
{
    app.settings.shadowsEnabled = app.shadowsEnabled;
    const ULONGLONG start = GetTickCount64();
    shading::renderScene(app.scene,
                         app.shadowsEnabled ? &app.shadowMap : nullptr,
                         app.settings,
                         app.renderWidth, app.renderHeight,
                         app.framebuffer);
    app.lastFrameMs = static_cast<float>(GetTickCount64() - start);
    composeFromRaster(app);
    drawMinimap(app);
    app.needsRedraw = false;
}

void renderShadowPreview(AppState& app)
{
    composeFromShadowMap(app);
    app.needsRedraw = false;
}

bool renderRay(AppState& app, bool confirmedHeavy)
{
    if (!app.tracer) {
        return false;
    }

    const size_t triangleCount = countSceneTriangles(app.scene);
    if (triangleCount > kRayTriangleRefuse) {
        std::cout << "场景共 " << triangleCount << " 个三角形（布光版房间原始模型），"
                  << "CPU 光追在这个量级上不可行（每像素都要和全场求交）。\n"
                  << "想看光追：把减面版 assets/布光版房间_lod.obj 放好，用 --preset=lod 启动；"
                  << "或用 --cam= 挑个小视角、--res= 降到 160x120 做示意。\n";
        return false;
    }
    if (!confirmedHeavy && triangleCount > kRayTriangleWarn) {
        std::cout << "场景共 " << triangleCount << " 个三角形，320×240 光追会非常慢"
                  << "（大致按 320×240×三角形数 计）。再按一次 P 强制执行。\n";
        return false;
    }

    // 规范要求"按 P 出 320×240"；只有显式 --res= 时才让光追跟着换尺寸（方便快速试跑）。
    app.rayOptions.width  = app.rayResExplicit ? app.renderWidth : core::kRenderWidth;
    app.rayOptions.height = app.rayResExplicit ? app.renderHeight : core::kRenderHeight;

    syncCamera(app);
    const ULONGLONG start = GetTickCount64();
    app.rayFramebuffer.resize(app.rayOptions.width, app.rayOptions.height);
    app.tracer->render(app.rayFramebuffer, app.rayOptions);
    const ULONGLONG elapsed = GetTickCount64() - start;

    std::cout << "光追完成：" << app.rayOptions.width << "×" << app.rayOptions.height
              << "，模式 " << rayModeName(app.rayOptions.mode)
              << "，间接光 " << (app.rayOptions.enableIndirect ? "ON" : "OFF")
              << "，耗时 " << elapsed << " ms\n";

    app.rayValid = true;
    app.rayStale = false;
    return true;
}

// ============================================================================
//  9. 输入处理
// ============================================================================
void resetScene(AppState& app)
{
    app.scene.lights[0].pos = app.config.lightPos;

    app.settings.mode = shading::ShadingMode::Phong;
    app.shadowsEnabled = true;
    app.viewMode = ViewMode::Raster;
    if (app.navigator) {
        app.navigator->reset();
        app.scene.camera = app.navigator->camera();
    }
    rebuildShadowMap(app);
    app.rayStale = true;
    app.needsRedraw = true;
}

void saveCurrentView(AppState& app, const std::string& explicitPath);

bool savePPM(const std::string& path, const minihall::FrameBuffer& framebuffer)
{
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }
    out << "P6\n" << framebuffer.width << ' ' << framebuffer.height << "\n255\n";
    for (const uint32_t argb : framebuffer.color) {
        const char rgb[3] = {
            static_cast<char>((argb >> 16) & 0xFFu),
            static_cast<char>((argb >> 8) & 0xFFu),
            static_cast<char>(argb & 0xFFu)
        };
        out.write(rgb, 3);
    }
    return static_cast<bool>(out);
}

// 实验③证据：一条"打中镜面物体"的主射线，分别记录关/开间接光的 ReflectionLog。
// 说明：ReflectionLog 只有命中镜面材质（E1）才会被填充，所以这里先按步长扫画面
//       找第一条命中镜面的主射线；扫不到（比如还没对准 E1）就退回画面中心那条。
void writeReflectionLogs(AppState& app)
{
    if (!app.tracer || !app.rayValid) {
        std::cout << "先按 P 生成光追图，再按 K 记录反射日志。\n";
        return;
    }

    const int width  = app.rayOptions.width;
    const int height = app.rayOptions.height;

    float chosenX = static_cast<float>(width) * 0.5f;
    float chosenY = static_cast<float>(height) * 0.5f;
    bool  hitMirror = false;

    constexpr float kFar = 1.0e30f;
    constexpr int   kStep = 2;
    for (int py = 0; py < height && !hitMirror; py += kStep) {
        for (int px = 0; px < width; px += kStep) {
            const pbl::Ray probe = app.tracer->makePrimaryRay(
                static_cast<float>(px), static_cast<float>(py), width, height);
            pbl::HitRecord record;
            if (!app.tracer->closestHit(probe, core::kEps, kFar, record)) {
                continue;
            }
            if (record.objectIndex >= 0 &&
                static_cast<size_t>(record.objectIndex) < app.scene.objects.size() &&
                app.scene.objects[static_cast<size_t>(record.objectIndex)].mat.isMirror) {
                chosenX = static_cast<float>(px);
                chosenY = static_cast<float>(py);
                hitMirror = true;
                break;
            }
        }
    }

    if (!hitMirror) {
        std::cout << "注意：画面里没扫到镜面物体（E1），反射日志会一直是空值，"
                     "建议先走到能看见 E1 的位置再按 K。\n";
    }

    const pbl::Ray ray = app.tracer->makePrimaryRay(chosenX, chosenY, width, height);
    std::cout << "反射日志取样像素：(" << chosenX << ", " << chosenY << ")"
              << (hitMirror ? "（命中镜面展品）" : "（画面中心，未命中镜面）") << "\n";

    ensureDirectory(L"logs");

    const bool modes[2] = { false, true };
    for (bool indirect : modes) {
        pbl::RenderOptions options = app.rayOptions;
        options.enableIndirect = indirect;

        pbl::ReflectionLog reflectionLog;
        app.tracer->tracePrimary(ray, options, &reflectionLog);

        const std::string path = indirect ? "logs/reflection_on.txt" : "logs/reflection_off.txt";
        std::ofstream out(path);
        if (out) {
            out << "indirect=" << (indirect ? 1 : 0) << "\n"
                << "valid=" << (reflectionLog.valid ? 1 : 0) << "\n"
                << "I=(" << reflectionLog.I.x << ", " << reflectionLog.I.y << ", "
                << reflectionLog.I.z << ")\n"
                << "N=(" << reflectionLog.N.x << ", " << reflectionLog.N.y << ", "
                << reflectionLog.N.z << ")\n"
                << "INdot=" << reflectionLog.INdot << "\n"
                << "R=(" << reflectionLog.R.x << ", " << reflectionLog.R.y << ", "
                << reflectionLog.R.z << ")\n"
                << "hitObjectId=" << reflectionLog.hitObjectId << "\n"
                << "tSecondary=" << reflectionLog.tSecondary << "\n"
                << "rgbLocal=(" << reflectionLog.rgbLocal.x << ", "
                << reflectionLog.rgbLocal.y << ", " << reflectionLog.rgbLocal.z << ")\n"
                << "rgbReflected=(" << reflectionLog.rgbReflected.x << ", "
                << reflectionLog.rgbReflected.y << ", " << reflectionLog.rgbReflected.z << ")\n"
                << "rgbFinal=(" << reflectionLog.rgbFinal.x << ", "
                << reflectionLog.rgbFinal.y << ", " << reflectionLog.rgbFinal.z << ")\n";
        }
        std::cout << "反射日志（indirect=" << (indirect ? 1 : 0) << "）："
                  << "I/N/R 见 " << path
                  << "，命中物体 " << reflectionLog.hitObjectId
                  << "，tSecondary=" << reflectionLog.tSecondary << "\n";
    }
}

void saveCurrentView(AppState& app, const std::string& explicitPath)
{
    ensureDirectory(L"build");

    std::string path = explicitPath;
    if (path.empty()) {
        static int counter = 0;
        char buffer[128];
        std::snprintf(buffer, sizeof(buffer),
                      "build/capture_%s_%03d.ppm", viewModeName(app.viewMode), ++counter);
        path = buffer;
    }

    bool saved = false;
    if (app.viewMode == ViewMode::Ray) {
        if (!app.rayValid) {
            std::cout << "还没有光追图，先按 P。\n";
            return;
        }
        saved = pbl::writePPM(path, app.rayFramebuffer);
    } else {
        minihall::FrameBuffer& framebuffer =
            (app.viewMode == ViewMode::Raster) ? app.framebuffer : app.displayBuffer;
        saved = savePPM(path, framebuffer);
    }
    std::cout << (saved ? "已保存：" : "保存失败：") << path << "\n";
}

void handleKey(AppState& app, HWND hwnd, WPARAM key)
{
    switch (key) {
    case '1':
        app.settings.mode = shading::ShadingMode::Flat;
        app.viewMode = ViewMode::Raster;
        app.needsRedraw = true;
        break;
    case '2':
        app.settings.mode = shading::ShadingMode::Gouraud;
        app.viewMode = ViewMode::Raster;
        app.needsRedraw = true;
        break;
    case '3':
        app.settings.mode = shading::ShadingMode::Phong;
        app.viewMode = ViewMode::Raster;
        app.needsRedraw = true;
        break;
    case VK_TAB: {
        const int next = (static_cast<int>(app.viewMode) + 1) % 3;
        app.viewMode = static_cast<ViewMode>(next);
        app.needsRedraw = true;
        break;
    }
    case 'V':
    case 'v':
        app.viewMode = (app.viewMode == ViewMode::ShadowMap) ? ViewMode::Raster
                                                            : ViewMode::ShadowMap;
        app.needsRedraw = true;
        break;
    case 'H':
    case 'h':
        app.shadowsEnabled = !app.shadowsEnabled;
        app.needsRedraw = true;
        break;
    case VK_SPACE:
        if (app.navigator) {
            app.navigator->togglePause();
            app.needsRedraw = true;
        }
        break;
    case 'R':
    case 'r':
        // R 只负责"回 P1"（D / 计划书要求），不再当 reset 用。
        if (app.navigator) {
            app.navigator->returnToP1();
            app.scene.camera = app.navigator->camera();
            app.rayStale = true;
            app.needsRedraw = true;
        }
        break;
    case VK_HOME:
        resetScene(app);
        break;
    case 'P':
    case 'p': {
        const bool heavy = countSceneTriangles(app.scene) > kRayTriangleWarn;
        const bool confirmed = heavy ? app.rayHeavyConfirmed : true;
        if (renderRay(app, confirmed)) {
            app.viewMode = ViewMode::Ray;
            app.rayHeavyConfirmed = false;
            app.needsRedraw = true;
        } else {
            app.rayHeavyConfirmed = heavy;
        }
        break;
    }
    case 'I':
    case 'i':
        app.rayOptions.enableIndirect = !app.rayOptions.enableIndirect;
        std::cout << "间接光：" << (app.rayOptions.enableIndirect ? "ON" : "OFF") << "\n";
        if (app.rayValid) {
            renderRay(app, true);
            app.needsRedraw = true;
        }
        break;
    case 'G':
    case 'g':
        app.rayOptions.mode = pbl::ShadeMode::GeoNormal;
        if (app.rayValid) { renderRay(app, true); app.needsRedraw = true; }
        break;
    case 'N':
    case 'n':
        app.rayOptions.mode = pbl::ShadeMode::ObjectId;
        if (app.rayValid) { renderRay(app, true); app.needsRedraw = true; }
        break;
    case 'O':
    case 'o':
        app.rayOptions.mode = pbl::ShadeMode::Albedo;
        if (app.rayValid) { renderRay(app, true); app.needsRedraw = true; }
        break;
    case 'A':
    case 'a':
        app.rayOptions.mode = pbl::ShadeMode::Lit;
        if (app.rayValid) { renderRay(app, true); app.needsRedraw = true; }
        break;
    case 'S':
    case 's':
        saveCurrentView(app, std::string());
        break;
    case 'K':
    case 'k':
        writeReflectionLogs(app);
        break;
    case VK_LEFT:
        app.scene.lights[0].pos.x =
            std::max(0.5f, app.scene.lights[0].pos.x - 0.30f);
        rebuildShadowMap(app);
        app.rayStale = true;
        app.needsRedraw = true;
        break;
    case VK_RIGHT:
        app.scene.lights[0].pos.x =
            std::min(11.5f, app.scene.lights[0].pos.x + 0.30f);
        rebuildShadowMap(app);
        app.rayStale = true;
        app.needsRedraw = true;
        break;
    case VK_UP:
        app.scene.lights[0].pos.y =
            std::min(5.0f, app.scene.lights[0].pos.y + 0.20f);
        rebuildShadowMap(app);
        app.rayStale = true;
        app.needsRedraw = true;
        break;
    case VK_DOWN:
        app.scene.lights[0].pos.y =
            std::max(1.0f, app.scene.lights[0].pos.y - 0.20f);
        rebuildShadowMap(app);
        app.rayStale = true;
        app.needsRedraw = true;
        break;
    default:
        break;
    }

    if (app.needsRedraw) {
        if (app.viewMode == ViewMode::Raster) {
            renderRaster(app);
        } else if (app.viewMode == ViewMode::ShadowMap) {
            renderShadowPreview(app);
        } else {
            composeFromRay(app);
            drawMinimap(app);
            app.needsRedraw = false;
        }
    }

    if (hwnd) {
        InvalidateRect(hwnd, nullptr, FALSE);
    }
}

// ============================================================================
// 10. 窗口与主循环
// ============================================================================
std::wstring asciiToWide(const char* text)
{
    if (!text) {
        return std::wstring();
    }
    return std::wstring(text, text + std::strlen(text));
}

void updateWindowTitle(HWND hwnd, const AppState& app)
{
    std::wstring title = L"MiniHall A | ";
    title += asciiToWide(viewModeName(app.viewMode));

    if (app.viewMode == ViewMode::Raster) {
        title += L" | ";
        title += asciiToWide(shading::shadingModeName(app.settings.mode));
        title += app.shadowsEnabled ? L" | Shadows ON" : L" | Shadows OFF";
        wchar_t buffer[32];
        std::swprintf(buffer, 32, L" | %.0f ms", app.lastFrameMs);
        title += buffer;
    } else if (app.viewMode == ViewMode::Ray) {
        title += L" | ";
        title += asciiToWide(rayModeName(app.rayOptions.mode));
        title += app.rayOptions.enableIndirect ? L" | Indirect ON" : L" | Indirect OFF";
        title += app.rayStale ? L" | 相机已移动，按 P 重出" : L"";
    } else {
        title += L" | 512x512 depth";
    }

    if (app.navigator) {
        title += app.navigator->paused() ? L" | [暂停]" : L" | [漫游中]";
    }
    SetWindowTextW(hwnd, title.c_str());
}

void blitFramebuffer(HWND hwnd, HDC dc, const minihall::FrameBuffer& framebuffer)
{
    if (framebuffer.width <= 0 || framebuffer.height <= 0) {
        return;
    }

    RECT client;
    GetClientRect(hwnd, &client);
    const int clientWidth  = client.right - client.left;
    const int clientHeight = client.bottom - client.top;
    if (clientWidth <= 0 || clientHeight <= 0) {
        return;
    }

    int scaleX = clientWidth / framebuffer.width;
    int scaleY = clientHeight / framebuffer.height;
    if (scaleX < 1) scaleX = 1;
    if (scaleY < 1) scaleY = 1;
    const int scale = std::min(scaleX, scaleY);

    const int destinationWidth  = framebuffer.width * scale;
    const int destinationHeight = framebuffer.height * scale;
    const int offsetX = (clientWidth - destinationWidth) / 2;
    const int offsetY = (clientHeight - destinationHeight) / 2;

    BITMAPINFO info = {};
    info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth = framebuffer.width;
    info.bmiHeader.biHeight = -framebuffer.height;   // 负号：行 0 在顶部
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    info.bmiHeader.biCompression = BI_RGB;

    SetStretchBltMode(dc, COLORONCOLOR);
    StretchDIBits(dc,
                  offsetX, offsetY, destinationWidth, destinationHeight,
                  0, 0, framebuffer.width, framebuffer.height,
                  framebuffer.color.data(), &info,
                  DIB_RGB_COLORS, SRCCOPY);
}

void tick(AppState& app, HWND hwnd)
{
    const ULONGLONG now = GetTickCount64();
    float dt = static_cast<float>(now - app.lastTick) / 1000.0f;
    app.lastTick = now;
    dt = std::clamp(dt, 0.0f, 0.25f);

    if (!app.navigator) {
        return;
    }

    const float before = app.navigator->arcS();
    app.navigator->update(dt);
    const bool walking = !app.navigator->paused() &&
                         std::fabs(app.navigator->arcS() - before) > 1e-6f;

    if (walking) {
        syncCamera(app);
        app.needsRedraw = true;
    }

    if (app.needsRedraw && app.viewMode == ViewMode::Raster) {
        renderRaster(app);
        updateWindowTitle(hwnd, app);
        InvalidateRect(hwnd, nullptr, FALSE);
    }
}

LRESULT CALLBACK windowProcedure(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
{
    if (message == WM_CREATE) {
        const auto* create = reinterpret_cast<const CREATESTRUCTW*>(lParam);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA,
                          reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return 0;
    }

    AppState* app = reinterpret_cast<AppState*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));

    switch (message) {
    case WM_PAINT: {
        if (!app) {
            return 0;
        }
        PAINTSTRUCT paint;
        const HDC dc = BeginPaint(hwnd, &paint);
        blitFramebuffer(hwnd, dc, app->displayBuffer);
        EndPaint(hwnd, &paint);
        return 0;
    }
    case WM_KEYDOWN: {
        if (wParam == VK_ESCAPE) {
            PostMessageW(hwnd, WM_CLOSE, 0, 0);
            return 0;
        }
        if (app) {
            handleKey(*app, hwnd, wParam);
            updateWindowTitle(hwnd, *app);
        }
        return 0;
    }
    case WM_TIMER: {
        if (app) {
            tick(*app, hwnd);
        }
        return 0;
    }
    case WM_CLOSE:
        DestroyWindow(hwnd);
        return 0;
    case WM_DESTROY:
        KillTimer(hwnd, kTimerId);
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }

    return DefWindowProcW(hwnd, message, wParam, lParam);
}

void showWindow(AppState& app)
{
    const wchar_t* className = L"PBLMiniHallWindow";
    const HINSTANCE instance = GetModuleHandleW(nullptr);

    WNDCLASSW windowClass = {};
    windowClass.lpfnWndProc = windowProcedure;
    windowClass.hInstance = instance;
    windowClass.hCursor = LoadCursor(nullptr, IDC_ARROW);
    windowClass.hbrBackground = reinterpret_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    windowClass.lpszClassName = className;
    RegisterClassW(&windowClass);

    RECT rect = { 0, 0, kWindowWidth, kWindowHeight };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    const HWND hwnd = CreateWindowExW(0, className, L"MiniHall A", WS_OVERLAPPEDWINDOW,
                                      CW_USEDEFAULT, CW_USEDEFAULT,
                                      rect.right - rect.left, rect.bottom - rect.top,
                                      nullptr, nullptr, instance, &app);
    if (!hwnd) {
        return;
    }

    app.lastTick = GetTickCount64();
    SetTimer(hwnd, kTimerId, kTimerIntervalMs, nullptr);

    updateWindowTitle(hwnd, app);
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    MSG message;
    while (GetMessageW(&message, nullptr, 0, 0)) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
}

} // namespace

// ============================================================================
// 11. 命令行与入口
// ============================================================================
namespace {

struct CommandLine {
    bool        headless = false;
    bool        help = false;
    bool        compare = false;
    bool        shadows = true;
    bool        indirect = false;
    ViewMode    view = ViewMode::Raster;
    Preset      preset = Preset::Room;
    int         renderWidth = kDefaultRenderWidth;
    bool        resExplicit = false;
    int         renderHeight = kDefaultRenderHeight;
    std::string outPath = "build/scene_preview.ppm";
    std::string rayOutPath = "build/ray_preview.ppm";
    std::string startMode = "p1";     // p1 | walk
    float       pauseArcS = -1.0f;
    bool        haveLightX = false;
    float       lightX = 4.0f;
    bool        haveLightY = false;
    float       lightY = core::kLightHeight;
    bool        haveCam = false;
    core::Vec3  camPos{ 0.0f, 0.0f, 0.0f };
    bool        haveLook = false;
    core::Vec3  lookAt{ 0.0f, 0.0f, 0.0f };
    shading::ShadingMode shadingMode = shading::ShadingMode::Phong;
    pbl::ShadeMode       rayMode = pbl::ShadeMode::Lit;
};

bool parseShadingMode(const std::string& value, shading::ShadingMode& mode)
{
    if (value == "flat" || value == "Flat") { mode = shading::ShadingMode::Flat; return true; }
    if (value == "gouraud" || value == "Gouraud") { mode = shading::ShadingMode::Gouraud; return true; }
    if (value == "phong" || value == "Phong") { mode = shading::ShadingMode::Phong; return true; }
    return false;
}

bool parseViewMode(const std::string& value, ViewMode& mode)
{
    if (value == "raster") { mode = ViewMode::Raster; return true; }
    if (value == "ray") { mode = ViewMode::Ray; return true; }
    if (value == "shadowmap" || value == "shadow") { mode = ViewMode::ShadowMap; return true; }
    return false;
}

bool parseRayMode(const std::string& value, pbl::ShadeMode& mode)
{
    if (value == "lit") { mode = pbl::ShadeMode::Lit; return true; }
    if (value == "geonormal") { mode = pbl::ShadeMode::GeoNormal; return true; }
    if (value == "objectid") { mode = pbl::ShadeMode::ObjectId; return true; }
    if (value == "albedo") { mode = pbl::ShadeMode::Albedo; return true; }
    return false;
}

bool parseVec3(const std::string& value, core::Vec3& out)
{
    float components[3] = { 0.0f, 0.0f, 0.0f };
    size_t start = 0;
    for (int i = 0; i < 3; ++i) {
        const size_t comma = value.find(',', start);
        const std::string piece = value.substr(
            start, (comma == std::string::npos) ? std::string::npos : comma - start);
        if (piece.empty()) {
            return false;
        }
        char* end = nullptr;
        components[i] = std::strtof(piece.c_str(), &end);
        if (end == piece.c_str()) {
            return false;
        }
        if (i < 2) {
            if (comma == std::string::npos) {
                return false;
            }
            start = comma + 1;
        }
    }
    out = core::Vec3(components[0], components[1], components[2]);
    return true;
}

bool parsePreset(const std::string& value, Preset& preset)
{
    if (value == "room" || value == "assets") { preset = Preset::Room; return true; }
    if (value == "lod" || value == "room-lod" || value == "lite") {
        preset = Preset::RoomLod;
        return true;
    }
    return false;
}

void printHelp()
{
    std::cout
        << "MiniHall A —— 迷你三维展厅主程序（光栅化 + 光追 + 漫游）\n\n"
        << "用法：PBL-zzz.exe [选项]\n\n"
        << "无窗口（跑实验图）：\n"
        << "  --headless                不建窗口，直接出图后退出\n"
        << "  --view=raster|ray|shadowmap  要输出哪个视图（默认 raster）\n"
        << "  --mode=Flat|Gouraud|Phong    光栅着色模式（默认 Phong）\n"
        << "  --shade=lit|geonormal|objectid|albedo  光追调试模式（默认 lit）\n"
        << "  --indirect                光追打开一次间接光（实验③）\n"
        << "  --no-shadows              光栅关闭阴影\n"
        << "  --out=路径                 光栅/阴影图 PPM 输出（默认 build/scene_preview.ppm）\n"
        << "  --ray-out=路径             光追 PPM 输出（默认 build/ray_preview.ppm）\n"
        << "  --compare                 同机位 320×240 光栅 + 光追各出一张（M1 对照）\n"
        << "  --res=宽x高                渲染分辨率（默认 400x300，光追也跟着走）\n\n"
        << "场景（本轮只做「布光版房间」一个）：\n"
        << "  --preset=room|lod          房间原始模型(约177万三角形) / 离线减面版（若存在）\n"
        << "  --light-x=5.2 --light-y=5.6 主灯位置\n"
        << "  --start=walk|p1            初始相机：路线起点漫游 / 直接停在 P1\n"
        << "  --cam=x,y,z --look=x,y,z   强制固定机位与视点（出构图/对照图用）\n"
        << "  --pause-s=米               手动指定 P1 弧长（默认按总弧长比例）\n\n"
        << "交互键：\n"
        << "  1/2/3 Flat/Gouraud/Phong    Tab 切 Raster/Ray/ShadowMap    V 阴影图\n"
        << "  H 阴影开关   Space 暂停/继续   R 回 P1   Home 重置场景\n"
        << "  方向键移动主灯（左右 x，上下灯高），阴影图会跟着重建\n"
        << "  P 出 320x240 光追图（原件 350 万面会被直接拒绝，先放 LOD 再用）\n"
        << "  I 间接光开关   G/N/O/A 法线/物体ID/基色/Lit   K 反射日志   S 存 PPM   Esc 退出\n";
}

CommandLine parseCommandLine(int argc, char** argv)
{
    CommandLine cli;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];

        auto valueOf = [&arg](size_t prefixLength) { return arg.substr(prefixLength); };

        if (arg == "--help" || arg == "-h") {
            cli.help = true;
        } else if (arg == "--headless") {
            cli.headless = true;
        } else if (arg == "--compare") {
            cli.compare = true;
        } else if (arg == "--shadow-map") {
            cli.view = ViewMode::ShadowMap;
        } else if (arg == "--no-shadows") {
            cli.shadows = false;
        } else if (arg == "--indirect") {
            cli.indirect = true;
        } else if (arg.rfind("--mode=", 0) == 0) {
            shading::ShadingMode mode = shading::ShadingMode::Phong;
            if (parseShadingMode(valueOf(7), mode)) {
                cli.shadingMode = mode;
            } else {
                std::cerr << "未知模式：" << arg << "\n";
            }
        } else if (arg.rfind("--view=", 0) == 0) {
            if (!parseViewMode(valueOf(7), cli.view)) {
                std::cerr << "未知视图：" << arg << "\n";
            }
        } else if (arg.rfind("--shade=", 0) == 0) {
            pbl::ShadeMode mode = pbl::ShadeMode::Lit;
            if (parseRayMode(valueOf(8), mode)) {
                cli.rayMode = mode;
            } else {
                std::cerr << "未知光追模式：" << arg << "\n";
            }
        } else if (arg.rfind("--preset=", 0) == 0) {
            if (!parsePreset(valueOf(9), cli.preset)) {
                std::cerr << "未知预设：" << arg << "\n";
            }
        } else if (arg.rfind("--out=", 0) == 0) {
            cli.outPath = valueOf(6);
        } else if (arg.rfind("--ray-out=", 0) == 0) {
            cli.rayOutPath = valueOf(10);
        } else if (arg.rfind("--res=", 0) == 0) {
            const std::string value = valueOf(6);
            const size_t separator = value.find('x');
            if (separator != std::string::npos) {
                cli.renderWidth = std::max(32, std::stoi(value.substr(0, separator)));
                cli.renderHeight = std::max(32, std::stoi(value.substr(separator + 1)));
                cli.resExplicit = true;
            }
        } else if (arg.rfind("--light-x=", 0) == 0) {
            cli.haveLightX = true;
            cli.lightX = std::stof(valueOf(10));
        } else if (arg.rfind("--light-y=", 0) == 0) {
            cli.haveLightY = true;
            cli.lightY = std::stof(valueOf(10));
        } else if (arg.rfind("--start=", 0) == 0) {
            cli.startMode = valueOf(8);
        } else if (arg.rfind("--cam=", 0) == 0) {
            if (parseVec3(valueOf(6), cli.camPos)) {
                cli.haveCam = true;
            } else {
                std::cerr << "机位格式应为 --cam=x,y,z：" << arg << "\n";
            }
        } else if (arg.rfind("--look=", 0) == 0) {
            if (parseVec3(valueOf(7), cli.lookAt)) {
                cli.haveLook = true;
            } else {
                std::cerr << "视点格式应为 --look=x,y,z：" << arg << "\n";
            }
        } else if (arg.rfind("--pause-s=", 0) == 0) {
            cli.pauseArcS = std::stof(valueOf(10));
        } else {
            std::cerr << "未知参数：" << arg << "（--help 看说明）\n";
        }
    }
    return cli;
}

// 应用命令行里的场景覆盖项
void applyCommandLineToScene(AppState& app, const CommandLine& cli,
                             std::vector<std::string>& log)
{
    if (cli.haveLightX) {
        app.scene.lights[0].pos.x = cli.lightX;
    }
    if (cli.haveLightY) {
        app.scene.lights[0].pos.y = cli.lightY;
    }
    log.push_back("主灯位置：(" + std::to_string(app.scene.lights[0].pos.x) + ", " +
                  std::to_string(app.scene.lights[0].pos.y) + ", " +
                  std::to_string(app.scene.lights[0].pos.z) + ")");

    rebuildShadowMap(app);
}

bool initializeApp(AppState& app, const CommandLine& cli, std::vector<std::string>& log)
{
    app.renderWidth  = cli.renderWidth;
    app.rayResExplicit = cli.resExplicit;
    app.renderHeight = cli.renderHeight;
    app.shadowsEnabled = cli.shadows;
    app.config = makeSceneConfig(cli.preset);

    app.scene = makeFinalScene(app.config, log);

    app.settings.mode = cli.shadingMode;
    app.settings.shadowsEnabled = app.shadowsEnabled;

    applyCommandLineToScene(app, cli, log);

    // ---- 路线 / 导航 ----
    const RouteConfig routeConfig = makeRouteConfig();
    app.route.setControlPoints(routeConfig.points);
    if (app.route.empty()) {
        log.push_back("错误：路线控制点数量不是 3k+1，BezierRoute 为空。");
        return false;
    }
    float pauseArc = routeConfig.pauseArcS;
    if (cli.pauseArcS >= 0.0f) {
        pauseArc = cli.pauseArcS;
    } else if (pauseArc < 0.0f) {
        pauseArc = routeConfig.pauseArcFraction * app.route.totalLength();
    }

    pbl::NavConfig navConfig;
    navConfig.eyeHeight = core::kCameraHeight;
    navConfig.fovYdeg   = core::kDefaultFovYdeg;
    navConfig.nearPlane = core::kDefaultNear;
    navConfig.farPlane  = core::kDefaultFar;
    navConfig.walkSpeed = routeConfig.walkSpeed;
    navConfig.pauseArcS = pauseArc;

    app.navigator = std::make_unique<pbl::Navigator>(app.route, navConfig);

    // 小地图：画布尺寸与世界到画布的比例要匹配 12×8 米的展厅
    app.minimapStyle.canvasW    = kMinimapWidth;
    app.minimapStyle.canvasH    = kMinimapHeight;
    app.minimapStyle.pxPerMeter = 12.0f;
    app.minimapStyle.originX    = 12.0f;
    app.minimapStyle.originY    = 10.0f;

    char buffer[256];
    std::snprintf(buffer, sizeof(buffer),
                  "路线：%d 段 Bézier，总弧长 %.2f 米，P1 弧长 %.2f 米，步速 %.2f m/s",
                  app.route.segmentCount(), app.route.totalLength(),
                  pauseArc, navConfig.walkSpeed);
    log.push_back(buffer);

    if (cli.startMode == "p1") {
        app.navigator->returnToP1();
    } else {
        app.navigator->reset();
    }
    app.scene.camera = app.navigator->camera();

    // ---- 固定机位覆盖（--cam= / --look=，主要用于出构图验收图和对照图）----
    if (cli.haveCam || cli.haveLook) {
        app.cameraOverride = true;
        if (cli.haveCam) {
            app.scene.camera.pos = cli.camPos;
        }
        if (cli.haveLook) {
            const core::Vec3 direction = cli.lookAt - app.scene.camera.pos;
            if (direction.length() > 1e-6f) {
                app.scene.camera.forward = direction.normalized();
            }
        }
        char cameraLine[256];
        std::snprintf(cameraLine, sizeof(cameraLine),
                      "固定机位：pos=(%.2f, %.2f, %.2f) forward=(%.2f, %.2f, %.2f)",
                      app.scene.camera.pos.x, app.scene.camera.pos.y,
                      app.scene.camera.pos.z, app.scene.camera.forward.x,
                      app.scene.camera.forward.y, app.scene.camera.forward.z);
        log.push_back(cameraLine);
    }

    // ---- 光追（只读同一份 scene，必须晚于 scene 装配）----
    app.tracer = std::make_unique<pbl::RayTracer>(app.scene);
    app.rayOptions.width  = core::kRenderWidth;
    app.rayOptions.height = core::kRenderHeight;
    app.rayOptions.mode   = cli.rayMode;
    app.rayOptions.enableDirect = true;
    app.rayOptions.enableIndirect = cli.indirect;
    app.rayOptions.enableShadows = app.shadowsEnabled;

    // ---- 首帧 ----
    renderRaster(app);
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    SetConsoleOutputCP(CP_UTF8);

    const CommandLine cli = parseCommandLine(argc, argv);
    if (cli.help) {
        printHelp();
        return 0;
    }

    auto app = std::make_unique<AppState>();
    std::vector<std::string> log;
    if (!initializeApp(*app, cli, log)) {
        for (const std::string& line : log) {
            std::cerr << line << "\n";
        }
        return 1;
    }

    for (const std::string& line : log) {
        std::cout << line << "\n";
    }
    std::cout << "场景物体数=" << app->scene.objects.size()
              << "，三角形总数=" << countSceneTriangles(app->scene) << "\n";
    char cameraBuffer[192];
    std::snprintf(cameraBuffer, sizeof(cameraBuffer),
                  "相机：pos=(%.2f, %.2f, %.2f) forward=(%.2f, %.2f, %.2f)"
                  " fovY=%.1f°\n",
                  app->scene.camera.pos.x, app->scene.camera.pos.y,
                  app->scene.camera.pos.z, app->scene.camera.forward.x,
                  app->scene.camera.forward.y, app->scene.camera.forward.z,
                  app->scene.camera.fovYdeg);
    std::cout << cameraBuffer;

    // ---- M1 同机位对照：光栅 + 光追都按 320×240 ----
    if (cli.compare) {
        minihall::FrameBuffer raster;
        app->settings.shadowsEnabled = app->shadowsEnabled;
        shading::renderScene(app->scene,
                             app->shadowsEnabled ? &app->shadowMap : nullptr,
                             app->settings,
                             core::kRenderWidth, core::kRenderHeight, raster);
        savePPM("build/compare_raster.ppm", raster);

        pbl::RenderOptions rayOptions = app->rayOptions;
        rayOptions.width  = core::kRenderWidth;
        rayOptions.height = core::kRenderHeight;
        pbl::Framebuffer rayFramebuffer;
        rayFramebuffer.resize(rayOptions.width, rayOptions.height);
        app->tracer->render(rayFramebuffer, rayOptions);
        pbl::writePPM("build/compare_ray.ppm", rayFramebuffer);

        std::cout << "M1 同机位对照已输出：build/compare_raster.ppm / build/compare_ray.ppm\n";
        return 0;
    }

    // ---- 无窗口出图 ----
    if (cli.headless) {
        ensureDirectory(L"build");
        if (cli.view == ViewMode::ShadowMap) {
            app->viewMode = ViewMode::ShadowMap;
            renderShadowPreview(*app);
            const bool saved = savePPM(cli.outPath, app->displayBuffer);
            std::cout << "输出=" << (saved ? cli.outPath : "保存失败") << "\n";
            return saved ? 0 : 1;
        }
        if (cli.view == ViewMode::Ray) {
            const bool ok = renderRay(*app, true);
            const bool saved = ok && pbl::writePPM(cli.rayOutPath, app->rayFramebuffer);
            std::cout << "输出=" << (saved ? cli.rayOutPath : "失败/保存失败") << "\n";
            return saved ? 0 : 1;
        }

        app->settings.shadowsEnabled = app->shadowsEnabled;
        const bool saved = savePPM(cli.outPath, app->displayBuffer);
        std::cout << "光栅：模式=" << shading::shadingModeName(app->settings.mode)
                  << "，输出=" << (saved ? cli.outPath : "保存失败")
                  << "，主灯x=" << app->scene.lights[0].pos.x
                  << "，耗时 " << app->lastFrameMs << " ms\n";
        return saved ? 0 : 1;
    }

    std::cout << "按键：1/2/3 着色，Tab 视图，Space 暂停，R 回P1，Home 重置，"
              << "方向键移动主灯，P 光追，I 间接光，G/N/O/A 调试，"
              << "K 反射日志，S 存图，Esc 退出\n";
    showWindow(*app);
    return 0;
}
