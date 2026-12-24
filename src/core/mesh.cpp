// mesh.cpp  —— 负责人：何植涛（负责模块：几何与曲面 / src/core）
#include "mesh.h"

#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>

namespace core {

namespace {
    // OBJ 索引：1 为起点；负数表示从末尾倒数（-1 = 最后一个）。
    int resolveIndex(int raw, size_t count) {
        if (raw > 0) return raw - 1;
        return static_cast<int>(count) + raw;
    }
}

bool loadOBJ(const std::string& path, Mesh& mesh, std::string& err) {
    std::ifstream in(path);
    if (!in) { err = "无法打开文件: " + path; return false; }

    std::vector<Vec3> positions;
    std::vector<Vec3> uvs;
    std::vector<Vec3> normals;

    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;

        if (tag == "v") {
            float x, y, z; ss >> x >> y >> z;
            positions.push_back(Vec3(x, y, z));
        } else if (tag == "vt") {
            float u, v; ss >> u >> v;
            uvs.push_back(Vec3(u, v, 0));
        } else if (tag == "vn") {
            float x, y, z; ss >> x >> y >> z;
            normals.push_back(Vec3(x, y, z).normalized());
        } else if (tag == "f") {
            // 读这一个面的所有角点（v[/vt][/vn]），再做三角扇化
            std::vector<Vertex> face;
            std::string token;
            while (ss >> token) {
                std::replace(token.begin(), token.end(), '/', ' ');
                std::istringstream fs(token);
                int vi = 0, ti = 0, ni = 0;
                fs >> vi;
                if (!(fs >> ti)) ti = 0;
                if (!(fs >> ni)) ni = 0;

                Vertex vert;
                if (vi > 0) {
                    int p = resolveIndex(vi, positions.size());
                    vert.pos = positions[p];
                }
                if (ti > 0) {
                    int t = resolveIndex(ti, uvs.size());
                    vert.uv = uvs[t];
                }
                if (ni > 0) {
                    int n = resolveIndex(ni, normals.size());
                    vert.normal = normals[n];
                }
                face.push_back(vert);
            }

            // 扇化：三角形 (0, i, i+1)，i 从 1 到 n-2
            for (size_t i = 1; i + 1 < face.size(); ++i) {
                unsigned int base = static_cast<unsigned int>(mesh.vertices.size());
                mesh.vertices.push_back(face[0]);
                mesh.vertices.push_back(face[i]);
                mesh.vertices.push_back(face[i + 1]);
                mesh.indices.push_back(base);
                mesh.indices.push_back(base + 1);
                mesh.indices.push_back(base + 2);
            }
        }
        // usemtl / mtllib / o / g / s / 注释 等在此忽略
    }

    if (mesh.vertices.empty()) { err = "OBJ 里没有有效面片: " + path; return false; }
    return true;
}

void Mesh::applyModel(const Mat4& model) {
    for (Vertex& v : vertices) {
        // 位置：整体模型矩阵作用
        v.pos = model.transformPoint(v.pos);

        // 法线：只取 3x3 旋转/缩放部分变换，再重新归一化。
        // 注意：非均匀缩放时严格做法线逆转置矩阵；本工程模型以平移/旋转为主，
        // 这里先按 3x3 变换后归一化，足够展厅展品使用。
        Vec3 n = v.normal;
        Vec3 rn(
            model(0, 0) * n.x + model(1, 0) * n.y + model(2, 0) * n.z,
            model(0, 1) * n.x + model(1, 1) * n.y + model(2, 1) * n.z,
            model(0, 2) * n.x + model(1, 2) * n.y + model(2, 2) * n.z);
        v.normal = rn.normalized();
    }
}

} // namespace core
