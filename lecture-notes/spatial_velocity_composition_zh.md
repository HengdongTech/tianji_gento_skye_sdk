# 平移速度怎么相加

> **主题**：把刚体位姿对时间求导，得到平移速度的合成公式；$\dot{R}R^{T}$ 为什么是角速度的叉积  
> **参考教材**：MIT《Robotic Manipulation》— [Differential kinematics (Jacobians)](https://manipulation.csail.mit.edu/pick.html#jacobian)，式 (15)(16)  
> **关联笔记**：[kinematic_tree_body_parent_transform_zh.md](./kinematic_tree_body_parent_transform_zh.md)

空间速度（twist）把角速度和线速度放在一起：

$$
{}^{A}V^{B}_{C}
=
\begin{bmatrix}
{}^{A}\omega^{B}_{C} \\
{}^{A}\mathrm{v}^{B}_{C}
\end{bmatrix}.
$$

${}^{A}\omega^{B}_{C}$ 是坐标系 $B$ 相对 $A$ 的角速度，写在坐标系 $C$ 里。${}^{A}\mathrm{v}^{B}_{C}$ 是对应的平移速度。下标是“在哪个坐标系里表达”。省略下标时，表达坐标系和参考坐标系相同，例如 ${}^{A}\mathrm{v}^{B}$ 就是 ${}^{A}\mathrm{v}^{B}_{A}$。

---

## 1. 从位置合成开始

$C$ 相对 $A$ 的位置，可以经过中间坐标系 $B$ 写出来：

$$
{}^{A}p^{C}
=
{}^{A}X^{B}\,{}^{B}p^{C}
=
{}^{A}p^{B}
+
{}^{A}R^{B}\,{}^{B}p^{C}.
$$

三项的含义：

| 符号 | 含义 |
| --- | --- |
| ${}^{A}p^{B}$ | $B$ 的原点在 $A$ 里的位置 |
| ${}^{A}R^{B}$ | 把 $B$ 中的向量转到 $A$ 中 |
| ${}^{B}p^{C}$ | $C$ 相对 $B$ 的位置，写在 $B$ 里 |

---

## 2. 对时间求导，得到式 (15)

位置对时间的导数是平移速度。乘积 ${}^{A}R^{B}\,{}^{B}p^{C}$ 要用乘法法则，旋转矩阵自己也在变：

$$
{}^{A}\mathrm{v}^{C}
=
{}^{A}\mathrm{v}^{B}
+
{}^{A}\dot{R}^{B}\,{}^{B}p^{C}
+
{}^{A}R^{B}\,{}^{B}\mathrm{v}^{C}.
$$

再把所有向量改成在 $A$ 里表达。用 ${}^{B}p^{C}={}^{B}R^{A}\,{}^{B}p^{C}_{A}$，以及 ${}^{B}\mathrm{v}^{C}_{A}={}^{A}R^{B}\,{}^{B}\mathrm{v}^{C}$：

$$
{}^{A}\mathrm{v}^{C}
=
{}^{A}\mathrm{v}^{B}_{A}
+
{}^{A}\dot{R}^{B}\,{}^{B}R^{A}\,{}^{B}p^{C}_{A}
+
{}^{B}\mathrm{v}^{C}_{A}.
\tag{15}
$$

中间那一项来自旋转。后面三步是在认它。

---

## 3. $\dot{R}R^{T}$ 是反对称矩阵

旋转矩阵满足 $R^{-1}=R^{T}$，而且 ${}^{B}R^{A}=({}^{A}R^{B})^{T}$，所以

$$
{}^{A}\dot{R}^{B}\,{}^{B}R^{A}
=
\dot{R}R^{T}
=
\dot{R}R^{-1}.
$$

这里暂时省掉坐标系上下标。由 $RR^{T}=I$ 对时间求导：

$$
\dot{R}R^{T}+R\dot{R}^{T}=0.
$$

移项，并用 $(AB)^{T}=B^{T}A^{T}$：

$$
\dot{R}R^{T}
=
-R\dot{R}^{T}
=
-(\dot{R}R^{T})^{T}.
$$

满足 $S^{T}=-S$ 的矩阵是反对称矩阵。所以 $\dot{R}R^{T}$ 永远反对称。

---

## 4. 三个独立分量就是角速度

$3\times 3$ 反对称矩阵只有三个独立数。把角速度 ${}^{A}\omega^{B}=(\omega_{x},\omega_{y},\omega_{z})$ 排成

$$
[{}^{A}\omega^{B}]_{\times}
=
\begin{bmatrix}
0 & -\omega_{z} & \omega_{y} \\
\omega_{z} & 0 & -\omega_{x} \\
-\omega_{y} & \omega_{x} & 0
\end{bmatrix},
$$

它乘一个向量，结果就是叉积：

$$
[{}^{A}\omega^{B}]_{\times}\,p
=
{}^{A}\omega^{B}\times p.
$$

因此式 (15) 的旋转项是

$$
{}^{A}\dot{R}^{B}\,{}^{B}R^{A}\,{}^{B}p^{C}_{A}
=
{}^{A}\omega^{B}_{A}\times{}^{B}p^{C}_{A}.
$$

$C$ 相对 $B$ 的位置向量绕 ${}^{A}\omega^{B}$ 转，线速度等于角速度叉这个位置。代回去，在 $A$ 里表达的速度合成是

$$
{}^{A}\mathrm{v}^{C}_{A}
=
{}^{A}\mathrm{v}^{B}_{A}
+
{}^{B}\mathrm{v}^{C}_{A}
+
{}^{A}\omega^{B}_{A}\times{}^{B}p^{C}_{A}.
$$

---

## 5. 左乘 ${}^{F}R^{A}$，改到坐标系 $F$

左右两边同时左乘 ${}^{F}R^{A}$。每一项只换表达坐标系：

$$
\begin{aligned}
{}^{F}R^{A}\,{}^{A}\mathrm{v}^{C}_{A}
&=
{}^{A}\mathrm{v}^{C}_{F},
\\
{}^{F}R^{A}\,{}^{A}\mathrm{v}^{B}_{A}
&=
{}^{A}\mathrm{v}^{B}_{F},
\\
{}^{F}R^{A}\,{}^{B}\mathrm{v}^{C}_{A}
&=
{}^{B}\mathrm{v}^{C}_{F}.
\end{aligned}
$$

叉积被同一个旋转作用时，可以分别转到两个向量上。$R\in\mathrm{SO}(3)$ 满足 $R(u\times v)=(Ru)\times(Rv)$，所以

$$
{}^{F}R^{A}
\big(
{}^{A}\omega^{B}_{A}\times{}^{B}p^{C}_{A}
\big)
=
{}^{A}\omega^{B}_{F}\times{}^{B}p^{C}_{F}.
$$

合在一起就是教材里的平移速度合成公式：

$$
{}^{A}\mathrm{v}^{C}_{F}
=
{}^{A}\mathrm{v}^{B}_{F}
+
{}^{B}\mathrm{v}^{C}_{F}
+
{}^{A}\omega^{B}_{F}\times{}^{B}p^{C}_{F}.
$$

角速度自己也用同一个矩阵换表达坐标系：${}^{A}\omega^{B}_{F}={}^{F}R^{A}\,{}^{A}\omega^{B}_{A}$。

---

## 6. 式 (16)：对调参考系之后还留着一项叉积

令 $C=A$。$A$ 相对自己的速度是 0：

$$
0
=
{}^{A}\mathrm{v}^{B}_{F}
+
{}^{B}\mathrm{v}^{A}_{F}
+
{}^{A}\omega^{B}_{F}\times{}^{B}p^{A}_{F}.
$$

于是

$$
-{}^{A}\mathrm{v}^{B}_{F}
=
{}^{B}\mathrm{v}^{A}_{F}
+
{}^{A}\omega^{B}_{F}\times{}^{B}p^{A}_{F}.
\tag{16}
$$

$B$ 和 $A$ 的原点不重合。$B$ 在转时，$A$ 的原点相对 $B$ 还有切向速度，所以对调“谁相对谁”之后，平移速度除了变号，还留着这一项叉积。角速度没有这项：

$$
{}^{A}\omega^{B}_{F}=-{}^{B}\omega^{A}_{F}.
$$
