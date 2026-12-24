# D 成员本次工作说明：nav2d 与 raytrace 函数级解读

- 负责人：D（光追与导航）
- 日期：2026-12-24
- 代码位置：`src/raytrace/`、`src/nav2d/`
- 测试位置：`tests/test_ray.cpp`、`tests/test_nav2d.cpp`
- 依赖：A 冻结的 `src/core/SceneState.h`（`core::SceneState`、`core::Camera`、`core::Triangle`、`core::Texture` 等）

> 当前状态：D 的 raytrace 和 nav2d 已写入 `PBL-zzz`，两套回归测试全部通过。
> 光照/材质/显示编码现已按 **C 的 `src/shading` 口径**对齐：Blinn 半程向量、`baseColor/specularColor/shininess`、`ambientStrength`、sRGB 分段传递函数。D 仍然只读 A 的 `core::SceneState`，两者通过下面的映射衔接。

---

## 0. 先看整体

```text
                         core::SceneState（A 冻结，唯一场景）
                                  │
              ┌───────────────────┴───────────────────┐
              │                                       │
        core::Camera                            core::Light
              │                                       │
        D：RayTracer                            D：Navigator
        makePrimaryRay                          BezierRoute + 状态机
              │                                       │
        closestHit                              core::Camera
              │                                       │
        tracePrimary                            drawMiniMap
              │                                       │
        Framebuffer（线性 RGB）                  Canvas（8 位二维像素）
              │                                       │
     C 的 linearToSrgb → PPM / 贴屏            app 贴屏
```

两条路径都只读同一份 `SceneState`：

- 光栅化（B）+ 着色（C）读取 `SceneState`；
- 光追（D）读取同一份 `SceneState`；
- 漫游（D）通过 `Navigator::camera()` 更新 `SceneState::camera`；
- 同一个相机 / 同一个灯光 / 同一个物体，保证“同机位”和实验③可复现。

两张本次测试输出（合成场景，不是最终展厅）：

![raytrace ObjectId 调试图](images/raytrace_m1_objectid.png)

![nav2d 小地图测试图](images/nav2d_minimap.png)

---

# 一、raytrace：`src/raytrace/RayTracer.h/.cpp`

## 1.1 先认识数据结构

| 结构 | 作用 |
|---|---|
| `Ray` | 射线。`o` 起点，`d` 单位方向；构造时自动归一化，所以 `t` 就是欧氏距离 |
| `HitRecord` | 一次求交的结果：`t`、命中点 `P`、法线 `N`、物体编号、UV、重心坐标 `baryU/baryV` |
| `Framebuffer` | CPU 线性 RGB 帧缓冲，行 0 是图像最上一行 |
| `RenderOptions` | 宽高、着色模式、直接光/间接光/阴影开关 |
| `ReflectionLog` | 实验③证据：一次镜面反射的 `I`、`N`、`R`、`hitObjectId`、`tSecondary`、线性 RGB |
| `ShadeMode` | `Lit` 正式光照；`GeoNormal / ObjectId / Albedo` 三种调试模式 |

### 为什么 `HitRecord::N` 要翻面？

D 的求交函数在出口统一保证 `N·d < 0`，即法线朝向射线来的一侧。这样：

- `N·L` 对背面自动为负，不需要每处再判断；
- 镜面反射 `R = I - 2(I·N)N` 的 `I·N < 0` 恒成立；
- 球内、双面三角形的情况也能用同一套着色代码。

## 1.2 函数逐个说明

### 基础数学

| 函数 | 作用 | 输入 / 输出 |
|---|---|---|
| `Ray::Ray(o, d)` | 构造射线并把方向归一化 | 输入起点/方向；输出单位方向射线 |
| `reflect(I, N)` | 反射方向 `R = I - 2(I·N)N` | `I` 入射方向（指向表面），`N` 单位法线；输出反射方向 |
| `sampleTexture(tex, u, v)` | CPU 纹理采样 | 输入 `core::Texture` 与 UV；输出线性 RGB。repeat wrap + bilinear，`v=0` 对应图像底部、`v=1` 对应顶部 |
| `mul(a, b)` | 逐分量乘 | 颜色调制 / 材质系数相乘；不是向量点乘 |
| `debugColor(id)` | 给 `E1..F` 生成固定伪彩色 | ObjectId 调试模式用 |

### 射线生成与求交

| 函数 | 作用 | 输入 / 输出 |
|---|---|---|
| `RayTracer::RayTracer(scene)` | 保存只读场景引用 | 不复制 `SceneState`，不修改场景 |
| `makePrimaryRay(px, py, w, h)` | 像素中心 → 主射线 | 输入像素坐标和宽高；输出 `Ray`（起点相机位置，方向单位） |
| `intersectSphere(ray, center, radius, tMin, tMax, rec)` | 射线-球二次方程求交 | 命中返回 true，并填 `t/P/N`；先取小根，相机在球内时取大根 |
| `intersectTriangle(ray, tri, id, objIndex, primIndex, tMin, tMax, rec)` | 射线-三角形 Möller–Trumbore | 命中填 `t/P/N/uv/baryU/baryV`；双面求交 |
| `closestHit(ray, tMin, tMax, rec)` | 遍历所有物体，找最小正 `t` | 球用 `intersectSphere`，网格用 `intersectTriangle`；没有命中返回 false |
| `tracePrimary(ray, opt, log)` | 单条主射线的完整处理 | 命中后按模式返回调试色或 Lit 颜色；镜面物体可选一次反射 |
| `render(fb, opt)` | 逐像素渲染整帧 | 只写线性 RGB，不做显示编码 |
| `writePPM(path, fb)` | 写二进制 P6 PPM | 写前调用 C 的 `shading::linearToSrgb` + 量化到 0..255 |

### 光照与阴影

| 函数 | 作用 | 输入 / 输出 |
|---|---|---|
| `occluded(origin, L, lightDist)` | 阴影射线是否被挡 | 从 `P+N*kSelfEps` 朝灯走，区间 `(kEps, lightDist-kSelfEps)`；碰到任何物体就返回 true |
| `albedoAt(rec, mat)` | 取命中点的基色 | 有合法纹理索引时 `mat.albedo * sampleTexture(...)`，否则 `mat.albedo` |
| `shadeDirect(rec, V, withShadows)` | 按 C 口径的 Blinn 直接光 | `baseColor * light.color * ambientStrength` + `baseColor * light.color * (N·L)` + `specularColor * light.color * (N·H)^n`；被遮挡的灯跳过 |
| `ambientOnly(rec, mat)` | `enableDirect=false` 时只保留 C 口径的 ambient | 每盏灯 `baseColor * light.color * ambientStrength` |
| `tracePrimary(...)` 的镜面分支 | 一次镜面间接光 | `R = reflect(I,N)`；次射线最近命中；次命中只调用 `shadeDirect`，不再递归 |

### 数学公式

**射线-球**（`d` 已归一化）：

```text
|o + t d - c|² = r²
oc = o - c
b = oc·d
c0 = oc·oc - r²
t = -b ± sqrt(b² - c0)
```

小根在 `(tMin,tMax)` 内就取小根，否则取大根；若仍在区间外则不命中。法线 `N = normalize(P - c)`，再翻向射线来侧。

**射线-三角形**（Möller–Trumbore）：

```text
e1 = v1 - v0, e2 = v2 - v0
p = d × e2, det = e1·p
若 |det| < 1e-8：平行，拒绝
tv = o - v0
u = (tv·p)/det
q = tv × e1
v = (d·q)/det
t = (e2·q)/det

u >= 0, v >= 0, u+v <= 1, t ∈ (tMin,tMax) 才命中
```

法线：`N = normalize((1-u-v)n0 + u n1 + v n2)`；没有顶点法线时用 `normalize(e1×e2)`。UV 同样做重心插值。

**主射线**：

```text
nx = (px+0.5)/w*2 - 1
ny = 1 - (py+0.5)/h*2
right = normalize(forward × up)
up'   = right × forward
d     = normalize(forward + nx*aspect*tan(fovY/2)*right
                           + ny*tan(fovY/2)*up')
```

**按 C 口径的 Blinn 直接光**：

```text
baseColor     = Material::albedo（有纹理时再乘纹理）
specularColor = Material::ks
ambientStrength = SceneState::ambient.x（C 的 Light 是逐灯 scalar，这里映射为全局值）
light.color   = Light::color（C 的 Light 没有 intensity，当前忽略 D 的 intensity）

I = Σ_灯 [
      baseColor * light.color * ambientStrength
    + baseColor * light.color * max(0,N·L)
    + specularColor * light.color * max(0,N·H)^shininess
    ]

H = normalize(L + V)
V = 指向观察者（主射线里 = -ray.d）
```

被阴影射线挡住的灯只跳过 diffuse/specular，ambient 仍保留。D 的当前实现无距离衰减；`kShadowBias` 不进入光追（光追用 shadow ray 可见性）。

**与 A 的 `core::Material` 字段映射**：

| C 的 `shading::Material` | A 的 `core::Material` |
|---|---|
| `baseColor` | `albedo`（有纹理时 `albedo * texture`） |
| `specularColor` | `ks` |
| `shininess` | `shininess` |
| `Light.ambientStrength` | `SceneState::ambient.x` |
| `Light.color` | `Light::color` |

`core::Material::ka`、`kd` 和 `core::Light::intensity` 目前按 C 的口径被忽略；最终场景数据应把 `ambient` 设成 C 的 `ambientStrength` 值，把 `ks` 设成 C 的 `specularColor`。

**一次镜面反射**：

```text
I = 主射线方向（指向表面）
R = I - 2(I·N)N
secRay = P + N*kSelfEps → R
reflected = 次射线命中点的直接光（不再递归反射）
final = (1-k)*local + k*reflected    （k = material.reflectivity）
```

`ReflectionLog` 无论 `enableIndirect` 开还是关都会填，方便实验③“开/关各一份”对照。

### 调试模式

| 模式 | 输出 | 用途 |
|---|---|---|
| `GeoNormal` | `N*0.5 + 0.5` | 看法线连续、翻面、黑斑 |
| `ObjectId` | 每个 `ObjectId` 固定伪彩色 | 与光栅化轮廓/遮挡做 diff |
| `Albedo` | 材质基色 / 纹理 | 看材质分区、UV、纹理 |
| `Lit` | 按 C 口径的 Blinn 直接光（+ 可选反射） | M3 正式图 |

## 1.3 光追数据流

```text
render(fb,opt)
  for y,x:
    r = makePrimaryRay(x,y,w,h)
    fb(x,y) = tracePrimary(r,opt,nullptr)
                │
                ├─ closestHit(r)
                │     ├─ sphere: intersectSphere
                │     └─ mesh:   for tri intersectTriangle
                │
                ├─ 模式判断 GeoNormal/ObjectId/Albedo
                │
                ├─ Lit:
                │    shadeDirect(rec, -r.d, withShadows)
                │       ├─ albedoAt (纹理/基色)
                │       ├─ 每盏灯：shadow ray → occluded
                │       └─ diffuse + specular
                │
                └─ 若 isMirror:
                     R = reflect(I,N)
                     secRay = P+N*eps → R
                     closestHit(secRay)
                     reflected = shadeDirect(secHit)
                     enableIndirect ? mix : local
                     log ← I,N,R,hitId,t,local,reflected,final
```

## 1.4 颜色与实验③口径

- 内部全程线性 RGB；
- 只有 `writePPM` 和贴屏前调用 C 的 `shading::linearToSrgb`（标准 sRGB 分段函数）；
- `ReflectionLog` 的 `rgbLocal/rgbReflected/rgbFinal` 都是线性值；
- 实验③对比 E1 球面反射 E3（橙色）与移开 E3 后反射 W（棋盘格）时，必须保持同机位，只改 E3 的位置；
- 反射次射线不要递归；否则不再是“一次间接光”。

---

# 二、nav2d：`src/nav2d/Nav2D.h/.cpp`

## 2.1 先认识数据结构

| 结构 | 作用 |
|---|---|
| `Vec2` | 画布二维点；`x` 向右、`y` 向下 |
| `Color3` | 8 位 RGB |
| `Canvas` | CPU 8 位 RGB 画布；行 0 是图像最上一行 |
| `Mat3` | 3×3 齐次矩阵；列向量约定 `P' = M·P` |
| `BezierRoute` | 多段三次 Bézier；控制点每段 4 个，相邻段共享端点 |
| `Navigator` | 漫游状态机 + 相机输出 |
| `MiniMapStyle` | 小地图颜色、比例、原点 |

## 2.2 函数逐个说明

### Canvas

| 函数 | 作用 |
|---|---|
| `Canvas(w,h)` | 分配 `w*h*3` 字节 RGB 缓冲，初始全黑 |
| `clear(c)` | 整幅填色 |
| `put(x,y,c)` | 画一个像素；越界直接丢弃 |
| `pixel(x,y)` | 取一个像素；越界返回黑色 |
| `data()` | 暴露 RGB 字节指针，app 用 `glDrawPixels` 或自己贴屏 |

### 2D 齐次变换

| 函数 | 作用 |
|---|---|
| `Mat3::identity()` | 单位矩阵 |
| `Mat3::translate(tx,ty)` | 平移 |
| `Mat3::rotate(rad)` | 旋转；数学逆时针为正。画布 y 向下时视觉上反向，画箭头时这是有意的 |
| `Mat3::scale(sx,sy)` | 缩放 |
| `Mat3::multiply(a,b)` | 复合矩阵：先作用 `b`，再作用 `a` |
| `Mat3::apply(p)` | `(x',y') = M·(x,y,1)` |

小地图的世界到画布变换：

```text
P_map = T(originX, originY) · S(pxPerMeter, pxPerMeter) · (x,z)
```

世界 `z` 向南为正，画布 `y` 向下，所以“北在上”天然成立，不需要翻转 y。

### 二维裁剪与图元

| 函数 | 作用 |
|---|---|
| `clipLineLiangBarsky(a,b,xmin,ymin,xmax,ymax)` | 参数法线段裁剪；可见时把 `a,b` 改成裁剪后端点并返回 true |
| `drawLine(cv,a,b,c)` | 先 Liang–Barsky 到画布，再用 Bresenham 整数画线 |
| `drawCircle(cv,c,r,color)` | 中点圆 + 八对称 |
| `clipPolygonSutherlandHodgman(poly,...)` | 对矩形左/右/上/下四条边逐次裁剪多边形 |
| `fillPolygon(cv,poly,color)` | S-H 裁剪 + 扫描线 even-odd 填充；扫描线取像素中心 `y+0.5` |

**Liang–Barsky**：

```text
P(t) = A + t(B-A), t∈[0,1]
p = (-dx, dx, -dy, dy)
q = (Ax-xmin, xmax-Ax, Ay-ymin, ymax-Ay)

p<0：入边，t0 = max(t0, q/p)
p>0：出边，t1 = min(t1, q/p)
p=0 且 q<0：整段在外
t0 > t1：不可见
```

**扫描线 even-odd**：

```text
对每个像素中心 yc = y + 0.5：
  对每条边 A→B：
    A.y <= yc < B.y 或 B.y <= yc < A.y 时求交点 x
  xs 排序后两两配对 [x0,x1]
  填充 x ∈ [ceil(x0-0.5), floor(x1-0.5)]
```

半开区间保证顶点只计一次；偶数条交点按 even-odd 规则成对填充。

### BézierRoute

| 函数 | 作用 |
|---|---|
| `setControlPoints(ctrl)` | 设置控制点；点数必须为 `3k+1`，否则清空。设置后自动重建弧长表 |
| `segmentCount()` | 段数 `k` |
| `deCasteljau(p0,p1,p2,p3,t)` | 三次 Bézier 的三层线性插值求值 |
| `evaluate(seg,t)` | 第 `seg` 段的点 |
| `derivative(seg,t)` | 一阶导数 `B'(t)`，未归一化 |
| `buildArcLengthTable(samplesPerSegment=128)` | 沿每段采样，累加相邻点弦长，建立 `(s,seg,t,pos)` 查找表 |
| `totalLength()` | 整条路线弧长 |
| `positionAt(s)` | 按弧长 `s` 二分查找 + 相邻采样点线性插值 |
| `tangentAt(s)` | 按弧长定位后取该采样点导数并归一化 |

**de Casteljau**：

```text
B(t) = (1-t)^3 P0 + 3(1-t)^2 t P1
     + 3(1-t)t^2 P2 + t^3 P3
```

实现不用高次幂，而是 4 点 → 3 点 → 2 点 → 1 点逐层相邻线性插值，数值稳定。

**导数**：

```text
B'(t) = 3(1-t)^2(P1-P0)
      + 6(1-t)t(P2-P1)
      + 3t^2(P3-P2)
```

**为什么弧长参数化**：Bézier 的 `t` 均匀不代表路程均匀；`s += |P(t_i)-P(t_{i-1})|` 的弦长表近似弧长，按 `s` 推进才能匀速漫游。

### Navigator

| 函数 | 作用 |
|---|---|
| `Navigator(route,cfg)` | 保存路线指针和配置；不复制路线 |
| `reset()` | `s=0`，进入 Walking |
| `update(dt)` | Walking 时 `s += walkSpeed*dt`；到达终点自动暂停 |
| `togglePause()` | Walking ↔ Paused |
| `pause()/resume()` | 直接设状态 |
| `returnToP1()` | `s = clamp(pauseArcS,0,total)` 并 Paused |
| `paused()/arcS()` | 查状态/当前弧长 |
| `position2D()` | 当前 `(x,z)` |
| `pausePoint2D()` | P1 的 `(x,z)` |
| `headingRad()` | `atan2(t.z, t.x)`，当前切线方向角 |
| `camera()` | 输出 `core::Camera`：`pos=(x,eyeHeight,z)`，`forward=(cosθ,0,sinθ)`，`up=(0,1,0)`，并填 FOV/near/far |

状态机：

```text
reset/起点 → Walking --(s>=total)--> Paused
                 ↑                    │
                 └── togglePause ─────┘
returnToP1：s=pauseArcS，强制 Paused（给光追冻结当前帧）
```

### 小地图

| 函数 | 作用 |
|---|---|
| `worldToMapMatrix(style)` | 返回 `T(origin)·S(pxPerMeter)` |
| `drawMiniMap(cv,scene,route,nav,style)` | 依次画背景、展厅、展品、路线、P1、当前相机箭头 |

`drawMiniMap` 图层：

1. `cv.clear(bg)`；
2. 展厅 `12×8` 四个角点过 W2M，`fillPolygon` 填充 + `drawLine` 描边；
3. 展品：`ShapeType::Sphere` 画中点圆；网格取 `tris` 的 xz 包围矩形，`fillPolygon`；
   - 特殊处理：A 的标准里 E1 是 OBJ 三角网格，但语义上是镜面球，所以 E1 仍画圆（由包围盒中心/半径得到）；
4. 路线：按弧长 240 等分取点，逐段 `drawLine`；
5. P1：蓝色实心小方块；
6. 当前相机：局部箭头 `{10,0},{-6,6},{-6,-6}` 经 `T(p_map)·R(θ)` 旋转平移，`fillPolygon`。

## 2.3 与 A 的标准衔接

- `Navigator::camera()` 返回 `core::Camera`，`nearPlane/farPlane` 来自 `NavConfig`；
- `drawMiniMap` 读取 `core::SceneState::objects`，不新建场景；
- `Mat3` 只用于二维画布，不混用三维 `core::Mat4`；
- 世界坐标是 `(x,z)` 平面，画布坐标是 `(x,y)`，两者通过 W2M 转换。

---

# 三、集成注意

## 3.1 与 A 的 `SceneState`

- 三维几何统一 `core::Vec3`，D 中 `pbl` 只是 `using core::Vec3`，不新增 `pbl::Vec3`；
- 物体编号用 `core::E1`…`core::F`；
- 网格用 `core::ShapeType::Mesh`；
- E1 正式场景是 OBJ 网格；`ShapeType::Sphere` 只给 D 的射线-球单测；
- 相机 FOV 用度，`near/far` 从 `core::Camera` 读。

## 3.2 与 B 的光栅化

- 光追和光栅化用同一 `SceneState::camera`、同宽高；
- M1 同机位对照建议固定 320×240；
- 两边颜色都从线性 RGB 出发，显示前同用 C 的 sRGB 编码；
- B 的 `Exp1Test.cpp` 目前仍然用 `z=-1`、`near=0.4` 的旧测试坐标，尚未更新；D 的模块不依赖它，但实验①最终要改。

## 3.3 与 C 的着色（已按 C 对齐）

D 的 `shadeDirect` 已改为与 C 的 `flat_shading` 相同的口径：

- Blinn 高光：`H = normalize(L + V)`，`(N·H)^shininess`；
- `baseColor = Material::albedo`；`specularColor = Material::ks`；
- 无 `kd`：diffuse 直接 `baseColor * light.color * (N·L)`；
- ambient：每盏灯 `baseColor * light.color * ambientStrength`，`ambientStrength = SceneState::ambient.x`；
- 无距离衰减；
- `Light::intensity` 暂忽略（C 的 Light 没有该字段）；
- 显示编码复用 C 的 `shading::linearToSrgb`，不再使用 D 自己的 gamma 2.2。

如果 C 之后给 `Light`/`Material` 增加 `intensity`、纹理或其它字段，D 需要同步这里：

- `RayTracer::shadeDirect`
- `sampleTexture`
- `RayTracer::albedoAt`
- `RayTracer::writePPM`

---

# 四、编译与测试

在 VS 开发者命令行中，从仓库根目录：

```bat
cl /nologo /std:c++17 /EHsc /utf-8 /W3 /I src /I src\pipeline ^
   tests\test_ray.cpp src\raytrace\RayTracer.cpp src\shading\color_utils.cpp ^
   /Fe:test_ray.exe
test_ray.exe

cl /nologo /std:c++17 /EHsc /utf-8 /W3 /I src ^
   tests\test_nav2d.cpp src\nav2d\Nav2D.cpp ^
   /Fe:test_nav2d.exe
test_nav2d.exe
```

当前结果：

```text
ALL RAY TESTS PASSED (0 failed)
ALL NAV2D TESTS PASSED (0 failed)
```

`test_ray.cpp` 覆盖：

- 球 4 例、三角形 4 例；
- 反射 2 例、主射线 1 例；
- 合成场景直接光、一次镜面反射、`ReflectionLog`；
- 阴影射线开/关；
- 纹理采样、Albedo 模式；
- `render` 帧缓冲尺寸、`writePPM` 写文件。

`test_nav2d.cpp` 覆盖：

- Mat3 变换 2 例；
- Bézier 10 项；
- Liang–Barsky 3 例、S-H 1 例；
- 画线/填充/圆 3 项；
- Navigator 状态机、`core::Camera` 输出 5 项；
- 小地图冒烟测试 1 项。

---

# 五、几个容易问到的点

### 1. 为什么球求交先取小根？

`t` 小的交点离射线起点近，是可见表面。相机在球内时小根为负（在起点背后），所以改取大根。三角求交同理用 `(tMin,tMax)` 收紧。

### 2. 为什么法线在 `intersectTriangle` 出口翻面？

光追对双面三角形求交；着色时法线必须朝向射线来侧，否则背面会出现 `N·L` 全负、反射射线进入物体内部。

### 3. 为什么阴影射线要加 `N*kSelfEps`？

避免射线在命中点自相交（shadow acne）。光追的阴影是“射线可见性”，不是阴影图深度比较，所以 `kShadowBias` 不参与这里。

### 4. 为什么一次反射不再递归？

作业要求“一次间接光”。次射线命中点只调 `shadeDirect`，不再走 `tracePrimary`，所以不会二次、三次反射；开销固定。

### 5. 为什么 `positionAt` 不直接用 `t` 插值？

Bézier 的 `t` 是参数不是弧长。控制点密集处 `t` 走得慢；用弦长表按 `s` 推进才是匀速。跨段时对采样点位置插值，避免跨段 `t` 跳变。

### 6. 为什么小地图 y 不翻转？

世界 `z` 向南为正，画布 `y` 向下；北在 `z=0`，画布上方，所以 `z` 直接映射到 `y` 就得到“北在上”。

### 7. 为什么 `V= -ray.d`？

主射线方向从相机指向表面；`V` 是“从表面指向观察者”，所以是射线方向取反。次射线里用 `-R` 作为次命中点的 `V`。
 

---

## 六、当前仓库状态

- `src/raytrace/RayTracer.h/.cpp`：已放入仓库，现已按 C 的 shading 口径对齐；
- `src/nav2d/Nav2D.h/.cpp`：已放入仓库，编译通过；
- `tests/test_ray.cpp`、`tests/test_nav2d.cpp`：已放入仓库，两套测试全部通过；
- 本次 D 修改后需要重新提交/推送；
- B 的 `Exp1Test.cpp` 旧坐标 `z=-1`、`near=0.4` 仍需 B 更新；
- C 目前只有 Flat 着色；后续 C 增加 Gouraud/Phong、纹理、阴影图时，应继续沿用本说明里的同一套 `baseColor/specularColor/shininess/ambientStrength/sRGB` 口径。
