// mesh.h  —— 负责人：何植涛（成员A，几何与曲面 / src/core）
// 数据结构：按"面 + 角点属性"组织。每个三角形的三个角点各自带一份法线和 UV，
// 不做跨面顶点合并——这就是抽问里"为什么法线/UV 按角点存"的答案：
//   硬边两侧、UV 接缝处，同一个空间位置在不同面上需要不同法线 / 不同 UV，
//   合并成共享顶点会把这些差异抹掉，所以按角点逐份存。
#ifndef CORE_MESH_H
#define CORE_MESH_H

#include "math3d.h"
#include <string>
#include <vector>

namespace core {

// 三角形的一个角点（顶点）
struct Vertex {
    Vec3 pos    = Vec3(0, 0, 0);  // 局部空间坐标
    Vec3 normal = Vec3(0, 0, 0);  // 角点法线（单位向量）；全零表示缺法线，由管线补几何法线
    Vec3 uv     = Vec3(0, 0, 0);  // .x=u, .y=v；.z 预留；全零表示缺 UV
};

struct Mesh {
    std::vector<Vertex>    vertices; // 角点顶点数组
    std::vector<unsigned int> indices; // 三角形索引，每 3 个一组

    size_t triangleCount() const { return indices.size() / 3; }

    // 对所有顶点应用模型矩阵：位置变换到世界/观察空间；法线用旋转部分（M 的 3x3）变换。
    void applyModel(const Mat4& model);
};

// 加载 OBJ 文件。支持 v / vt / vn / f，支持负索引；多边形面自动三角扇化。
// 返回是否成功；失败时 mesh 保持为空并在 err 里写原因。
bool loadOBJ(const std::string& path, Mesh& mesh, std::string& err);

} // namespace core

#endif // CORE_MESH_H
