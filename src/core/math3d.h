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

    // 把矩阵作用到齐次坐标点（w=1），返回三维结果；透视除法由管线后面做
    Vec3 transformPoint(const Vec3& p) const {
        float x = m[0] * p.x + m[4] * p.y + m[8]  * p.z + m[12];
        float y = m[1] * p.x + m[5] * p.y + m[9]  * p.z + m[13];
        float z = m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14];
        // w 一般为 1（平移/旋转/缩放）；投影变换的 w 在管线中单独取
        return Vec3(x, y, z);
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
    Mat4 M = Mat4::multiply(matTranslation(pos),
             Mat4::multiply(rot, matScale(scale)));
    return M;
}

// ---------- 视点变换矩阵（lookAt） ----------
// eye 相机位置；target 观察目标；up 上方向。
inline Mat4 matLookAt(const Vec3& eye, const Vec3& target, const Vec3& up) {
    Vec3 f = (target - eye).normalized();      // 相机前方
    Vec3 s = f.cross(up).normalized();         // 相机右方
    Vec3 u = s.cross(f);                      // 相机上方向

    Mat4 R;
    R(0, 0) = s.x;  R(0, 1) = s.y;  R(0, 2) = s.z;
    R(1, 0) = u.x;  R(1, 1) = u.y;  R(1, 2) = u.z;
    R(2, 0) = -f.x; R(2, 1) = -f.y; R(2, 2) = -f.z;

    Mat4 T;
    T(3, 0) = -s.dot(eye);
    T(3, 1) = -u.dot(eye);
    T(3, 2) =  f.dot(eye);

    return Mat4::multiply(R, T);
}

// ---------- 投影变换矩阵（透视） ----------
// fovY 弧度；aspect = 宽/高；near/far 近远裁剪面（必须 >0）。
inline Mat4 matPerspective(float fovY, float aspect, float near, float far) {
    float f = 1.0f / std::tan(fovY * 0.5f);
    Mat4 P;
    P(0, 0) = f / aspect;
    P(1, 1) = f;
    P(2, 2) = (far + near) / (near - far);
    P(3, 2) = -1.0f;
    P(2, 3) = (2.0f * far * near) / (near - far);
    P(3, 3) = 0.0f;
    return P;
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
