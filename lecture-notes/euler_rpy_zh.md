# 滚转–俯仰–偏航

> **定义来源**：Drake `pydrake.math.RollPitchYaw`，三个角按 \([r, p, y]\) 存放。Craig 的 ZYZ 见第 2 章，符号是 \(\alpha,\beta,\gamma\)。  
> **关联笔记**：[解析雅可比和几何雅可比](./analytic_vs_geometric_jacobian_zh.md) · [带约束的微分逆运动学](./diff_ik_constraints_zh.md) · [Craig 改进型 DH](./craig_dh_zh.md) · [万向节锁](./gimbal_lock_zh.md)

欧拉角用三个转角表示一个旋转，每次绕一根坐标轴，名字记下轴的顺序。这样的顺序有 12 种。本课和 Drake 用的是其中一种：滚转 roll、俯仰 pitch、偏航 yaw，轴依次是 \(X\)、\(Y\)、\(Z\)。三次转轴各不相同，这类角也叫 Tait–Bryan 角。

## 三次转动

四套坐标系一开始重合：空间系 \(A\)，体系 \(D\)，以及两个只用来看中间过程的系 \(B\)、\(C\)。Drake 把结果写成

$$
R_{AD} = R_z(y)\, R_y(p)\, R_x(r).
$$

三次都是右手旋转。

1. 体系 \(D\) 绕 \(D_x = C_x\) 转 roll \(r\)。转完之后 \(D\) 和 \(C\) 不再重合。
2. 把 \(D\) 和 \(C\) 焊在一起，绕 \(C_y = B_y\) 转 pitch \(p\)。这一步 \(B\) 还和 \(A\) 重合，所以转轴就是空间 \(Y\)。
3. 把 \(D\)、\(C\)、\(B\) 焊在一起，绕 \(B_z = A_z\) 转 yaw \(y\)。转轴是空间 \(Z\)。

矩阵乘在向量上时，先乘最右边的 \(R_x(r)\)。下图按这个顺序画了 \(r=40^\circ\)、\(p=28^\circ\)、\(y=50^\circ\)，角度只为把三次转动分开。彩色轴是该步结束时的体系，橙、绿、蓝分别是体系的 \(X\)、\(Y\)、\(Z\)。标了字母的那根是这一步的转轴，弧上的箭头是右手正向。灰色是另外两根空间轴。体系 \(XY\) 平面上的小块板用来看朝向。

![三次右手转动：先绕 X 转 roll 40°，再绕 Y 转 pitch 28°，再绕 Z 转 yaw 50°。彩色轴是每步结束时的体系，标了字母的轴是该步的转轴。](./euler_rpy.svg)

## 旋转矩阵

$$
R_x(r)=\begin{bmatrix}1&0&0\\0&\cos r&-\sin r\\0&\sin r&\cos r\end{bmatrix},\quad
R_y(p)=\begin{bmatrix}\cos p&0&\sin p\\0&1&0\\-\sin p&0&\cos p\end{bmatrix},\quad
R_z(y)=\begin{bmatrix}\cos y&-\sin y&0\\\sin y&\cos y&0\\0&0&1\end{bmatrix}.
$$

乘开：

$$
R_{AD}=\begin{bmatrix}
c_y c_p & c_y s_p s_r - s_y c_r & c_y s_p c_r + s_y s_r \\
s_y c_p & s_y s_p s_r + c_y c_r & s_y s_p c_r - c_y s_r \\
-s_p & c_p s_r & c_p c_r
\end{bmatrix},
$$

其中 \(c_r=\cos r\)，\(s_r=\sin r\)，pitch、yaw 同样简写。角度用弧度。Drake 里 `RollPitchYaw(r, p, y).vector()` 返回的就是 \([r, p, y]\)。

同一张矩阵还可以沿体系自己的轴来读，顺序倒过来：先绕体轴 \(Z\) 转 yaw，再绕转完之后的体轴 \(Y\) 转 pitch，最后绕新的体轴 \(X\) 转 roll。空间轴顺序 \(X\)-\(Y\)-\(Z\)，和体轴顺序 \(Z\)-\(Y\)-\(X\)，乘出来是同一个 \(R_{AD}\)。

## 和角速度

姿态若直接存成 \((r, p, y)\)，对时间求导得到的 \((\dot r, \dot p, \dot y)\) 不是角速度。两者之间有一张只依赖当前这三个角的线性映射。几何雅可比左边用的是角速度；解析雅可比左边可以就是这三个角的导数。差别写在[解析雅可比和几何雅可比](./analytic_vs_geometric_jacobian_zh.md)。

[带约束的微分逆运动学](./diff_ik_constraints_zh.md)里的 \(E(q)\) 做的就是这件事：把 \(\frac{d}{dt}[\mathrm{roll}, \mathrm{pitch}, \mathrm{yaw}, x, y, z]\) 映到空间速度。平移那一块是单位阵。

\(p = \pm \pi/2\) 时 \(\cos p = 0\)，roll 和 yaw 转到同一根轴上，三个角里只剩两个独立量。这就是这个轴序的万向节锁。\(E(q)\) 在这里掉秩，所以那一节里 \(E^{-1}\) 会炸。正负号、反解公式和滚转偏航怎样并成一个角，写在[万向节锁](./gimbal_lock_zh.md)。

## Craig 的 ZYZ

Craig《Introduction to Robotics》第 2 章写的欧拉角是 ZYZ，用的是转完之后的新轴。他用 \(\alpha,\beta,\gamma\)。这三个数和上面的 \((r, p, y)\) 对不上，不能填进 `RollPitchYaw`。

$$
R = R_z(\alpha)\, R_y(\beta)\, R_z(\gamma).
$$

这是他写在书里的顺序。三套轴一开始重合，然后：

1. 绕当前 \(Z\) 转 \(\alpha\)。这一步当前 \(Z\) 还和最初的空间 \(Z\) 重合。
2. 绕已经转开的 \(Y'\) 转 \(\beta\)。\(Y'\) 离开了原来的空间 \(Y\)。
3. 绕新的 \(Z''\) 转 \(\gamma\)。\(\beta \neq 0\) 时，\(Z''\) 也离开了原来的空间 \(Z\)。

后两转绕的是新轴，这就是 Craig 的定义。矩阵写成 \(R_z(\alpha)\,R_y(\beta)\,R_z(\gamma)\) 之后，从右边乘起会得到另一串动作：先绕最初的 \(Z\) 转 \(\gamma\)，再绕最初的 \(Y\) 转 \(\beta\)，再绕最初的 \(Z\) 转 \(\alpha\)。那一串绕的是最初的轴，乘出来和上面相同。Craig 把绕固定轴的转法另称为 fixed angles，不把它当作这段 ZYZ 的定义。

下图按体轴顺序画了 \(\alpha=35^\circ\)、\(\beta=50^\circ\)、\(\gamma=40^\circ\)。灰色三轴一直停在空间系。彩色轴是该步结束时的体系。标了字母的那根是这一步真正绕着转的轴：第 1 步还是空间 \(Z\)，第 2 步是已经转开的 \(Y'\)，第 3 步是再转开的 \(Z''\)。

![ZYZ 三次转动：先绕 Z 转 α=35°，再绕新的 Y′ 转 β=50°，再绕新的 Z″ 转 γ=40°。灰色轴停在空间系，彩色轴是每步结束时的体系。](./euler_zyz.svg)

$$
R=\begin{bmatrix}
c_\alpha c_\beta c_\gamma - s_\alpha s_\gamma &
-c_\alpha c_\beta s_\gamma - s_\alpha c_\gamma &
c_\alpha s_\beta \\
s_\alpha c_\beta c_\gamma + c_\alpha s_\gamma &
-s_\alpha c_\beta s_\gamma + c_\alpha c_\gamma &
s_\alpha s_\beta \\
-s_\beta c_\gamma &
s_\beta s_\gamma &
c_\beta
\end{bmatrix}.
$$

\(\beta = 0\) 时两根 \(Z\) 还重合，\(R = R_z(\alpha+\gamma)\)，单独的 \(\alpha\) 和 \(\gamma\) 看不出来。\(\beta = \pi\) 时两根 \(Z\) 反向共线，能看出来的是 \(\alpha-\gamma\)。这是 ZYZ 自己的万向节锁，位置在 \(\beta\)，不在上一节的 \(p=\pm\pi/2\)。

## 两套角差在哪

差在两处：绕的是不是最初那三根轴，以及轴字母重复不重复。

### 绕最初的轴，字母各一次

Drake 的 `RollPitchYaw` 写的是

$$
R_{AD} = R_z(y)\, R_y(p)\, R_x(r).
$$

从右边乘起，三转都绕最初的空间轴：原 \(X\) 转 roll \(r\)，原 \(Y\) 转 pitch \(p\)，原 \(Z\) 转 yaw \(y\)。字母是 \(X\)、\(Y\)、\(Z\)，各出现一次。本课的 \(E(q)\) 用的就是这一组 \([r, p, y]\)。

同一张矩阵还可以沿体轴倒着读：先绕 \(Z\) 转 yaw，再绕已经转开的 \(Y\) 转 pitch，再绕新的 \(X\) 转 roll。字母仍是各一次，后两转离开了最初的轴。Drake 文档写的是前一种，三转都在最初的轴上。

### 绕转完之后的新轴，字母 \(Z\) 用两次

Craig 第 2 章写下的 ZYZ 是

$$
R = R_z(\alpha)\, R_y(\beta)\, R_z(\gamma),
$$

顺序按转完之后的轴来：

1. 绕当前 \(Z\) 转 \(\alpha\)。这一步它还和最初的空间 \(Z\) 重合。
2. 绕已经转开的 \(Y'\) 转 \(\beta\)。
3. 绕新的 \(Z''\) 转 \(\gamma\)。

后两转绕的是新轴。第一转和第三转的字母都是 \(Z\)。

从右边乘起会得到另一串：原 \(Z\) 转 \(\gamma\)，再原 \(Y\) 转 \(\beta\)，再原 \(Z\) 转 \(\alpha\)。那一串才都绕最初的轴，乘出来相同。Craig 把绕固定轴的转法叫 fixed angles，ZYZ 的定义是上面这三步新轴。

| | 滚转–俯仰–偏航 | ZYZ |
| --- | --- | --- |
| 书里写的三转 | 原 \(X\)，再原 \(Y\)，再原 \(Z\) | 当前 \(Z\)，再已转开的 \(Y'\)，再新的 \(Z''\) |
| 字母 | \(X\)、\(Y\)、\(Z\) 各一次 | \(Z\) 用两次，中间是 \(Y\) |
| 万向节锁 | \(p=\pm\pi/2\)，roll 和 yaw 共轴 | \(\beta=0\) 只剩 \(\alpha+\gamma\)；\(\beta=\pi\) 只剩 \(\alpha-\gamma\) |
| 右下角元 | \(\cos p\cos r\) | \(\cos\beta\) |

三个角都取 \(0.4\,\mathrm{rad}\) 时，右下角分别是 \(\cos^2 0.4 = 0.848\) 和 \(\cos 0.4 = 0.921\)。同一组数代进两套公式，得到的旋转不一样。\((r, p, y)\) 填不进 ZYZ，\((\alpha, \beta, \gamma)\) 也填不进 `RollPitchYaw`。
