# 解析雅可比和几何雅可比

> **主题**：同一个正运动学对关节量求导时，左边可以放两种不同的变化量  
> **参考教材**：MIT《Robotic Manipulation》— [Differential kinematics (Jacobians)](https://manipulation.csail.mit.edu/pick.html#jacobian)，式 (10)  
> **关联笔记**：[spatial_velocity_composition_zh.md](./spatial_velocity_composition_zh.md) · [kinematic_tree_body_parent_transform_zh.md](./kinematic_tree_body_parent_transform_zh.md)  
> **本地例子**：[book/pick/qdot_vs_v.ipynb](../../manipulaton-learning-notes/book/pick/qdot_vs_v.ipynb) · [book/pick/jacobian.ipynb](../../manipulaton-learning-notes/book/pick/jacobian.ipynb)

正运动学写成

$$
X^{B}=f_{\mathrm{kin}}^{B}(q).
$$

式 (10) 把这个函数对 $q$ 求偏导：

$$
dX^{B}
=
\frac{\partial f_{\mathrm{kin}}^{B}(q)}{\partial q}\,dq
=
J^{B}(q)\,dq.
$$

**解析雅可比**就是这个偏导矩阵。左边的 $dX^{B}$ 跟着位姿的存储方式走。旋转可以存成旋转矩阵、四元数或滚转–俯仰–偏航，求导之后的分量个数和含义都不一样。四元数有 4 个分量，它的导数不是角速度。

**几何雅可比**把左边换成空间速度。空间速度固定是 6 个数，3 个角速度加 3 个平移速度：

$$
{}^{A}V^{B}
=
\begin{bmatrix}
{}^{A}\omega^{B} \\
{}^{A}\mathrm{v}^{B}
\end{bmatrix}
=
J^{B}(q)\,v.
$$

它描述坐标系正在转、正在动的速度，不再跟着旋转参数的写法改变。

---

## 两种雅可比怎么换算

旋转参数的导数和角速度之间有一个线性映射。$q$ 用单位四元数时，这个差别会直接出现在向量长度上：一个自由刚体的位置 $q$ 有 7 个数（4 个四元数加 3 个平移），速度 $v$ 只有 6 个数（3 个角速度加 3 个平移速度）。所以一般

$$
\dot{q}\neq v.
$$

Drake 用这两个函数在它们之间转换：

- `MapQDotToVelocity`：$\dot{q}\mapsto v$
- `MapVelocityToQDot`：$v\mapsto\dot{q}$

---

## Drake 里调用哪一个

`MultibodyPlant` 直接提供的是几何雅可比。三个函数都还可以选择对 $\dot{q}$ 求导，还是对 $v$ 求导：

| 函数 | 左边是什么 |
| --- | --- |
| `CalcJacobianAngularVelocity` | 角速度，3 行 |
| `CalcJacobianTranslationalVelocity` | 平移速度，3 行 |
| `CalcJacobianSpatialVelocity` | 空间速度，6 行 |

解析雅可比没有单独的接口。要对 $f_{\mathrm{kin}}(q)$ 做自动微分，计算量更大。

抓取和放置用几何雅可比。它直接给出关节速度和夹爪空间速度的线性关系 $V^{G}=J^{G}(q)\,v$。
