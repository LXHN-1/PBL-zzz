// mesh.cpp  —— 负责人：何植涛（成员A，几何与曲面 / src/core）
#include "mesh.h"

#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <cctype>

namespace core {

namespace {
    // OBJ 索引：1 为起点；负数表示从末尾倒数（-1 = 最后一个）。
    // 返回解析后的 0 基下标；越界时返回 -1。
    int resolveIndex(int raw, size_t count) {
        int idx = (raw > 0) ? raw - 1 : static_cast<int>(count) + raw;
        if (idx < 0 || idx >= static_cast<int>(count)) return -1;
        return idx;
    }

    // 把角点令牌 "v" / "v/vt" / "v/vt/vn" / "v//vn" 按 '/' 分段，保留空段。
    // 空段对应下标 0（表示缺该属性）。
    void splitFaceToken(const std::string& token, int& vi, int& ti, int& ni) {
        vi = ti = ni = 0;
        std::vector<std::string> parts;
        std::string cur;
        for (char ch : token) {
            if (ch == '/') { parts.push_back(cur); cur.clear(); }
            else cur += ch;
        }
        parts.push_back(cur);

        auto readPart = [](const std::string& s, int& out) {
            if (s.empty()) return;
            out = std::stoi(s);
        };
        if (parts.size() >= 1) readPart(parts[0], vi);
        if (parts.size() >= 2) readPart(parts[1], ti);
        if (parts.size() >= 3) readPart(parts[2], ni);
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
            std::vector<Vertex> face;
            std::string token;
            while (ss >> token) {
                int vi = 0, ti = 0, ni = 0;
                splitFaceToken(token, vi, ti, ni);

                Vertex vert;
                if (vi != 0) {
                    int p = resolveIndex(vi, positions.size());
                    if (p < 0) { err = "OBJ 顶点索引越界: " + token; return false; }
                    vert.pos = positions[p];
                }
                if (ti != 0) {
                    int t = resolveIndex(ti, uvs.size());
                    if (t < 0) { err = "OBJ 纹理索引越界: " + token; return false; }
                    vert.uv = uvs[t];
                }
                if (ni != 0) {
                    int n = resolveIndex(ni, normals.size());
                    if (n < 0) { err = "OBJ 法线索引越界: " + token; return false; }
                    vert.normal = normals[n];
                }
                face.push_back(vert);
            }

            // 三角扇化：三角形 (0, i, i+1)，i 从 1 到 n-2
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
        // 位置：模型矩阵作用（仿射变换，w=1）
        v.pos = model.transformPoint(v.pos);

        // 法线：用左上 3×3 的逆转置矩阵变换，再归一化（非均匀缩放也正确）。
        v.normal = transformNormal(model, v.normal);
    }
}

} // namespace core
