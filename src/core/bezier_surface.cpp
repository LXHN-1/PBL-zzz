// bezier_surface.cpp  —— 负责人：何植涛（成员A，几何与曲面 / src/core）
#include "bezier_surface.h"

namespace core {

float bernstein(int k, float t) {
    float u = 1.0f - t;
    switch (k) {
        case 0: return u * u * u;          // (1-t)^3
        case 1: return 3.0f * t * u * u;   // 3t(1-t)^2
        case 2: return 3.0f * t * t * u;   // 3t^2(1-t)
        default:return t * t * t;          // t^3
    }
}

float bernsteinDeriv(int k, float t) {
    float u = 1.0f - t;
    switch (k) {
        case 0: return -3.0f * u * u;
        case 1: return  3.0f * u * u - 6.0f * t * u;
        case 2: return  6.0f * t * u - 3.0f * t * t;
        default:return  3.0f * t * t;
    }
}

Mesh makeBezierSurface(const Vec3 ctrl[4][4], int densityU, int densityV) {
    if (densityU < 1) densityU = 1;
    if (densityV < 1) densityV = 1;

    Mesh mesh;
    int cols = densityU + 1;   // u 方向网格点数
    int rows = densityV + 1;   // v 方向网格点数

    // 1) 先把网格点逐个算出来（位置、法线、UV）
    for (int j = 0; j < rows; ++j) {
        float v = (float)j / densityV;
        for (int i = 0; i < cols; ++i) {
            float u = (float)i / densityU;

            Vec3 pos(0, 0, 0);
            Vec3 dU(0, 0, 0); // ∂B/∂u
            Vec3 dV(0, 0, 0); // ∂B/∂v

            for (int ci = 0; ci < 4; ++ci) {
                for (int cj = 0; cj < 4; ++cj) {
                    float bi  = bernstein(ci, u);
                    float bj  = bernstein(cj, v);
                    float dbi = bernsteinDeriv(ci, u);
                    float dbj = bernsteinDeriv(cj, v);

                    const Vec3& P = ctrl[ci][cj];
                    pos  = pos  + P * (bi * bj);
                    dU   = dU   + P * (dbi * bj);
                    dV   = dV   + P * (bi * dbj);
                }
            }

            // u 沿 +x、v 沿 +z；dU×dV = x×z = -y（朝下），故取 dV×dU 使法线朝 +y。
            Vec3 normal = dV.cross(dU).normalized();

            Vertex vert;
            vert.pos = pos;
            vert.normal = normal;
            vert.uv = Vec3(u, v, 0);
            mesh.vertices.push_back(vert);
        }
    }

    // 2) 每个网格单元拆成两个三角形；绕序保证从外侧（上方）看为逆时针，
    //    几何法线朝 +y，与顶点法线同向。
    for (int j = 0; j < densityV; ++j) {
        for (int i = 0; i < densityU; ++i) {
            unsigned int a = (unsigned int)(j * cols + i);
            unsigned int b = a + 1;
            unsigned int c = a + cols;
            unsigned int d = c + 1;
            // 三角形 (a, c, b)：(c-a)×(b-a) = z×x = +y
            mesh.indices.push_back(a); mesh.indices.push_back(c); mesh.indices.push_back(b);
            // 三角形 (b, c, d)：(c-b)×(d-b) = +y
            mesh.indices.push_back(b); mesh.indices.push_back(c); mesh.indices.push_back(d);
        }
    }

    return mesh;
}

void defaultPedestalControls(Vec3 ctrl[4][4], float width, float depth, float arch) {
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            float u = i / 3.0f;
            float v = j / 3.0f;
            float x = (u - 0.5f) * width;
            float z = (v - 0.5f) * depth;
            // 中间(i,j 靠近 1.5)拱起，四周略低
            float hump = std::sin(u * kPi) * std::sin(v * kPi);
            float y = arch * hump;
            ctrl[i][j] = Vec3(x, y, z);
        }
    }
}

} // namespace core
