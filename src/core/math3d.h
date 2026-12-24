// math3d.h  —— 负责人：何植涛（成员A，几何与曲面 / src/core）
// 说明：三维计算全部自己写，不依赖第三方数学库。
// 矩阵采用列主序（和 OpenGL 习惯一致），数组 m[16] = m[col*4 + row]。
// 顶点变换顺序：clip = P · V · M · v，即 先模型(M)、再视点(V)、再投影(P)。
#ifndef CORE_MATH3D_H
#define CORE_MATH3D_H

#include <cmath>
#include <vector>
#include <cassert>

namespace core {

constexpr float kPi     = 3.14159265358979323846f;
constexpr float kEps    = 1e-4f;   // 光追射线 t 下限
constexpr float kSelfEps= 1e-3f;   // 阴影/反射射线起点偏移

// ---------- 三维向量 ----------
struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3() {}
    Vec3(float x, float y, float z) : x(x), y(y), z(z) {}

    Vec3  operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3  operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3  operator-() const             { return Vec3(-x, -y, -z); }
    Vec3  operator*(float s) const       { return Vec3(x * s, y * s, z * s); }
    Vec3& operator+=(const Vec3& o)      { x += o.x; y += o.y; z += o.z; return *this; }

    float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }

    Vec3 cross(const Vec3& o) const {
        return Vec3(y * o.z - z * o.y,
                    z * o.x - x * o.z,
                    x * o.y - y * o.x);
    }

    float length() const { return std::sqrt(dot(*this)); }

    Vec3 normalized() const {
        float l = length();
        if (l < 1e-8f) return Vec3(0, 0, 0);
        return Vec3(x / l, y / l, z / l);
    }
};

// ---------- 四维向量（齐次坐标） ----------
struct Vec4 {
    float x = 0, y = 0, z = 0, w = 1;
    Vec4() {}
    Vec4(float x, float y, float z, float w) : x(x), y(y), z(z), w(w) {}
};

// ---------- 4x4 矩阵（列主序） ----------
struct Mat4 {
    float m[16];

    Mat4() { setIdentity(); }

    void setIdentity() {
        for (int i = 0; i < 16; ++i) m[i] = 0.0f;
        m[0] = m[5] = m[10] = m[15] = 1.0f;
    }

    // 取元素：列 col，行 row
    float  operator()(int col, int row) const { return m[col * 4 + row]; }
    float& operator()(int col, int row)       { return m[col * 4 + row]; }

    // 矩阵相乘：返回 A · B（先作用 B，再作用 A）
    static Mat4 multiply(const Mat4& A, const Mat4& B) {
        Mat4 R;
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) {
                float sum = 0.0f;
                for (int k = 0; k < 4; ++k)
                    sum += A(k, r) * B(c, k);
                R(c, r) = sum;
            }
        }
        return R;
    }

    // 齐次坐标变换，返回完整 (x,y,z,w)，不做透视除法。
    // 投影变换后必须用本接口取 w，由光栅/裁剪代码自行做透视除法。
    Vec4 transformVec4(const Vec3& p) const {
        float x = m[0] * p.x + m[4] * p.y + m[8]  * p.z + m[12];
        float y = m[1] * p.x + m[5] * p.y + m[9]  * p.z + m[13];
        float z = m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14];
        float w = m[3] * p.x + m[7] * p.y + m[11] * p.z + m[15];
        return Vec4(x, y, z, w);
    }

    // 仅用于仿射变换（模型/视图）：返回三维结果，w 视为 1。
    // 不能用于投影矩阵。
    Vec3 transformPoint(const Vec3& p) const {
        Vec4 r = transformVec4(p);
        return Vec3(r.x, r.y, r.z);
    }
};

// ---------- 模型变换矩阵 ----------
inline Mat4 matTranslation(const Vec3& t) {
    Mat4 M;
    M(3, 0) = t.x;
    M(3, 1) = t.y;
    M(3, 2) = t.z;
    return M;
}

inline Mat4 matScale(const Vec3& s) {
    Mat4 M;
    M(0, 0) = s.x;
    M(1, 1) = s.y;
    M(2, 2) = s.z;
    return M;
}

// 绕单位轴 axis 旋转 angle 弧度（罗德里格斯公式）
inline Mat4 matRotate(const Vec3& axis, float angle) {
    Vec3 k = axis.normalized();
    float c = std::cos(angle);
    float s = std::sin(angle);
    float t = 1.0f - c;

    Mat4 R;
    R(0, 0) = t * k.x * k.x + c;
    R(0, 1) = t * k.x * k.y + s * k.z;
    R(0, 2) = t * k.x * k.z - s * k.y;

    R(1, 0) = t * k.x * k.y - s * k.z;
    R(1, 1) = t * k.y * k.y + c;
    R(1, 2) = t * k.y * k.z + s * k.x;

    R(2, 0) = t * k.x * k.z + s * k.y;
    R(2, 1) = t * k.y * k.z - s * k.x;
    R(2, 2) = t * k.z * k.z + c;
    return R;
}

// 模型矩阵 = 平移 · 旋转 · 缩放（局部缩放 → 旋转 → 摆位）
inline Mat4 matModel(const Vec3& pos, const Mat4& rot, const Vec3& scale) {
    return Mat4::multiply(matTranslation(pos),
             Mat4::multiply(rot, matScale(scale)));
}

// ---------- 视点变换矩阵 ----------
// 由相机位置 eye、前方方向 forward、上方向 up 构造视图矩阵。
inline Mat4 matLookAtDir(const Vec3& eye, const Vec3& forward, const Vec3& up) {
    Vec3 f = forward.normalized();            // 相机前方
    Vec3 s = f.cross(up).normalized();         // 相机右方
    Vec3 u = s.cross(f);                       // 相机上方向

    // 列主序：每一列分别是右、上、前（取反）方向
    Mat4 V;
    V(0, 0) = s.x;  V(1, 0) = s.y;  V(2, 0) = s.z;
    V(0, 1) = u.x;  V(1, 1) = u.y;  V(2, 1) = u.z;
    V(0, 2) = -f.x; V(1, 2) = -f.y; V(2, 2) = -f.z;

    // 视图矩阵的平移项直接写成 -R·eye：
    //   V = [ R  -R·eye ]
    //       [ 0     1   ]
    // 注意不能再拿一个已经存了 -R·eye 的平移矩阵去左乘 R，否则会重复旋转。
    V(3, 0) = -s.dot(eye);
    V(3, 1) = -u.dot(eye);
    V(3, 2) =  f.dot(eye);

    return V;
}

// eye 相机位置；target 观察目标；up 上方向。
inline Mat4 matLookAt(const Vec3& eye, const Vec3& target, const Vec3& up) {
    return matLookAtDir(eye, target - eye, up);
}

// ---------- 投影变换矩阵（透视） ----------
// 弧度版本，仅供内部/明确需要弧度的调用方使用，不要和度版本混用。
inline Mat4 matPerspectiveRad(float fovY, float aspect, float near, float far) {
    float f = 1.0f / std::tan(fovY * 0.5f);
    Mat4 P;
    P(0, 0) = f / aspect;
    P(1, 1) = f;
    P(2, 2) = (far + near) / (near - far);
    P(2, 3) = -1.0f;                                   // m[11]
    P(3, 2) = (2.0f * far * near) / (near - far);      // m[14]
    P(3, 3) = 0.0f;
    return P;
}

// fovYdeg：垂直视场角，单位【度】；aspect = 宽/高；near/far 必须 >0。
inline Mat4 matPerspective(float fovYdeg, float aspect, float near, float far) {
    float fovY = fovYdeg * kPi / 180.0f;
    return matPerspectiveRad(fovY, aspect, near, far);
}

// ---------- 法线变换：3x3 逆转置 ----------
// 非均匀缩放下，法线必须用模型矩阵左上 3×3 的逆转置矩阵变换，再归一化。
inline Vec3 transformNormal(const Mat4& m, const Vec3& n) {
    float a[3][3];
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            a[r][c] = m(c, r);

    float det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
              - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
              + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if (std::fabs(det) < 1e-12f) return n.normalized();

    float inv[3][3];
    inv[0][0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) / det;
    inv[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / det;
    inv[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / det;
    inv[1][0] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) / det;
    inv[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / det;
    inv[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / det;
    inv[2][0] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) / det;
    inv[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / det;
    inv[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / det;

    // 逆转置 inv^T · n：r 行 = Σ_c inv[c][r] · n[c]
    Vec3 r(
        inv[0][0] * n.x + inv[1][0] * n.y + inv[2][0] * n.z,
        inv[0][1] * n.x + inv[1][1] * n.y + inv[2][1] * n.z,
        inv[0][2] * n.x + inv[1][2] * n.y + inv[2][2] * n.z);
    return r.normalized();
}

// ---------- 矩阵栈（对应课程"矩阵栈"实验） ----------
// 用法：push() 保存当前矩阵 → 改模型变换 → pop() 恢复。
class MatrixStack {
public:
    MatrixStack() { stack_.push_back(Mat4()); }

    void push()                { stack_.push_back(stack_.back()); }
    void pop()                 { assert(stack_.size() > 1); stack_.pop_back(); }
    Mat4& top()                { return stack_.back(); }
    const Mat4& top() const    { return stack_.back(); }
    void setTop(const Mat4& m) { stack_.back() = m; }

private:
    std::vector<Mat4> stack_;
};

} // namespace core

#endif // CORE_MATH3D_H
