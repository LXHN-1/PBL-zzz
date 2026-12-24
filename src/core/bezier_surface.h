// bezier_surface.h  —— 负责人：何植涛（成员A，几何与曲面 / src/core）
// 任务：自编算法生成一块自由曲面（展台 S），采样密度可调。
// 方法：双三次 Bézier 曲面，4×4 控制点，沿 u/v 两个方向按密度细分，
//       输出三角网格 Mesh（位置 / 法线 / UV），直接喂给共用管线。
#ifndef CORE_BEZIER_SURFACE_H
#define CORE_BEZIER_SURFACE_H

#include "math3d.h"
#include "mesh.h"

namespace core {

// 三次 Bernstein 基函数 B_k(t)，k = 0..3
float bernstein(int k, float t);
// Bernstein 基函数导数 B_k'(t)
float bernsteinDeriv(int k, float t);

// 由 4×4 控制点生成曲面三角网格。
// densityU / densityV：u、v 方向的细分段数（密度滑条值），越大网格越密。
// ctrl[i][j]：i 对应 u 方向，j 对应 v 方向，取值 0..3。
Mesh makeBezierSurface(const Vec3 ctrl[4][4], int densityU, int densityV);

// 生成一块默认展台曲面控制点（近似一张中间微拱、四周下垂的台面）。
// width/depth 为台面长宽，arch 为中间拱起高度。
void defaultPedestalControls(Vec3 ctrl[4][4], float width, float depth, float arch);

} // namespace core

#endif // CORE_BEZIER_SURFACE_H
