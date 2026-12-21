# 带约束的微分逆运动学

> **教材**：MIT《Robotic Manipulation》第 3 章 [Differential inverse kinematics with constraints](https://manipulation.csail.mit.edu/pick.html#diff_ik_w_constraints)，式 (20)–(25)  
> **笔记本**：[book/pick/qp_diff_ik.ipynb](../../manipulaton-learning-notes/book/pick/qp_diff_ik.ipynb)  
> **本仓库接口**：`manipulation/systems.py` 里的 `AddIiwaDifferentialIK`  
> **关联笔记**：[伪逆控制器](./pseudoinverse_controller_zh.md) · [滚转–俯仰–偏航](./euler_rpy_zh.md)

伪逆控制器在很多姿势上够用。靠近奇异、或者关节速度顶到限位时，它给出的关节速度不能直接交给 iiwa。这一节把同一件事写成一个小的优化，再把关节位置、速度、加速度写进约束。后面几章命令末端，用的就是这个控制器，而不是裸的伪逆。

## 伪逆在什么地方坏掉

两件事。

奇异附近，$J_G(q)$ 的最小奇异值变小，伪逆里对应的数变大。末端一个看起来正常的空间速度，会要出很大的关节速度。判据和 iiwa 上的例子在[伪逆控制器](./pseudoinverse_controller_zh.md)的「雅可比的可逆性」一节。

另一件更隐蔽。真机的关节角、速度、加速度、力矩都有限。关节阻抗模式下，iiwa 不知道你的末端目标。某个关节速度跟不上时，驱动器按关节各自截断。截断之后 $J_G v$ 不再等于原来的末端速度，夹爪会偏离你要的方向，而不是简单地沿原轨迹走慢一点。

速度限位本来就是对速度的线性不等式。位置和加速度限位用一步欧拉近似后，也变成对速度的线性不等式（式 (22)），三者可以放进同一次求解。力矩约束要完整的动力学，这里先不写；形式上也是往同一个规划里加约束。

## 式 (20)：伪逆就是一个最小二乘

决策变量是关节速度 $v$，最优解记为 $v^\star$。

$$
\min_{v}\ \bigl\| J_G(q)\,v - V^{G_d} \bigr\|_2^2,
\qquad
v^\star = \bigl[J_G(q)\bigr]^{+}\,V^{G_d}.
$$

$V^{G_d}$ 落在 $J_G$ 的列空间里时，有精确解，残差为 0。不在列空间里时（只可能发生在行秩小于 6 时），伪逆给出残差二范数最小的解。这两条都是这个无约束最小二乘的最优性。

还有一条不是最小二乘本身给的。$J_G$ 只有 6 行、却有 7 列，最小二乘的最优解永远不唯一，是一整个仿射子空间。伪逆在这个子空间里取范数最小的点：

$$
v^{*}_{\mathrm{pinv}}
=
\arg\min_{v\,\in\,v^{*}+\ker J_G}\|v\|.
$$

这是附加的选点规则。式 (23) 的关节回中要替换的就是这条规则。

这个代价把 rad/s 的三行和 m/s 的三行直接平方相加。末端误差里转动和平移各占多少，取决于单位，也取决于 $G$ 原点放在哪里。精确解存在时这无所谓；一旦有残差，换单位就会换解。

加了约束之后一般没有闭式解。控制器每次求值都解一次数值规划。Drake 里这种规划叫 mathematical program；没有目标、只有约束时，这个名字比 optimization 更贴切。凸优化的系统讲法是 Boyd、Vandenberghe 的 *Convex Optimization*（2004，[在线书](https://web.stanford.edu/~boyd/cvxbook/)），第 1 章就够建立后面要用的语言。Drake 侧的最短入口是 [MathematicalProgram 教程](https://drake.mit.edu/tutorials/mathematical_program.html)。

## 式 (21)：先加上关节速度限位

$$
\begin{aligned}
\min_{v}\quad & \bigl\| J_G(q)\,v - V^{G_d} \bigr\|_2^2 \\
\text{s.t.}\quad & v_{\min} \le v \le v_{\max}
\end{aligned}
$$

读法：在关节速度限位内，让夹爪空间速度尽量靠近 $V^{G_d}$。

先算伪逆、再把越界的分量剪到 $\pm v_{\max}$，和这个规划不是同一个解。剪裁是逐关节做的，剪完的 $J_G v$ 一般既不是原目标，也不是限位内离目标最近的那个末端速度。QP 在可行集里直接最小化末端误差。代价的 Hessian 是 $2J_G^\top J_G$，把各关节耦合在一起：某个关节顶到限位时，其余关节会重新分配去补它丢掉的那部分末端速度，剪裁则不会补。

目标是凸二次的，约束是线性的，所以是凸二次规划（QP）。决策变量只有关节那么多维，可以放在控制周期里解。

### 笔记本里的那张图

[qp_diff_ik.ipynb](../../manipulaton-learning-notes/book/pick/qp_diff_ik.ipynb) 用平面两连杆，把这个 QP 画在二维关节速度平面上，横纵轴是两个关节速度，网格是 $[-5,5]^2$。教材 “Jacobian-based control with velocity constraints” 的 Colab 链接就是这份笔记本。

Meshcat 里的外形是 iiwa14，橙色环也还在，但 `two_link_iiwa14.urdf` 把关节 1、3、5、6 焊在 0°，关节 7 焊在 −90°。能转的只有关节 2 和关节 4，对应滑条 `q0`、`q1`。任务只留世界系的 $x$ 和 $z$，雅可比是 $2\times 2$，没有零空间。绿色的网不是工作空间，是关节速度平面上的目标函数，和手臂画在同一个窗口里。

`plot_mathematical_program`（`manipulation/meshcat_utils.py`）的画法：

- 红色线框：盒子约束的不可行区；
- 绿色线框：目标曲面，只在可行区画；
- 绿色小球：求解器给出的最优点，高度是最优代价；
- 品红色线框：不是盒子的约束，这个笔记本里没有。

`MakeMathematicalProgram` 里决策变量 `v` 是 2 维，限位是坐标轴对齐的正方形 $[-3, 3]^2$。雅可比只留世界系 $x$ 和 $z$ 两行平移（丢掉 $y$），目标速度也是这二维：

```python
v = prog.NewContinuousVariables(2, "v")
v_max = 3.0

error = J_G @ v - np.asarray(v_Gdesired)
prog.AddCost(error.dot(error))
prog.AddBoundingBoxConstraint(-v_max, v_max, v)
```

这里 $J_G$ 是 $2\times 2$，可逆时无约束极小值在 $v = J_G^{-1} v^{G_d}$。它落在正方形外时，QP 的解在边界上：在以 $J_G^\top J_G$ 为度量的距离下，正方形里离无约束解最近的点。这个点一般不是把无约束解按坐标剪进正方形得到的那个点。

第二段动画让关节轨迹从 $q=(-\pi/2+1,\ 2)$ 经过 $q_2=0$（臂伸直）走到 $(-\pi/2-1,\ -2)$ 再回来，目标速度是 $v^{G_d}=(1,0)$。靠近 $q_2=0$ 时 $J_G$ 的一个奇异值趋于 0，绿色曲面变成一道沿某个方向很长的山谷：沿山谷方向改关节速度，末端速度几乎不变，代价也几乎不变。目标速度在那个难以产生的方向上有分量时，无约束解沿山谷跑得很远，正方形把它截住。正好在 $q_2=0$ 上，无约束极小值不再是一个点，而是整条谷底。

## 式 (22)：位置和加速度也写成对 $v_n$ 的线性不等式

约束必须对决策变量线性，QP 的难度才不明显上升。位置和加速度本身不是速度的线性函数。前向欧拉只做一件事：这一小步里速度当作不变，所以下一步位置大约是现在的位置再加上 $h$ 乘这一步的速度。$h$ 越短，这条切线越贴着真实轨迹。控制器用它把位置、加速度限位改写成对「下一步速度」的线性不等式。

输入除了当前关节角 $q$，还要当前关节速度 $v$。决策变量改记为 $v_n$，即这一步要发出的速度。

$$
\begin{aligned}
\min_{v_n}\quad & \bigl\| J_G(q)\,v_n - V^{G_d} \bigr\|_2^2 \\
\text{s.t.}\quad & v_{\min} \le v_n \le v_{\max}, \\
& q_{\min} \le q + h\,v_n \le q_{\max}, \\
& \dot v_{\min} \le \frac{v_n - v}{h} \le \dot v_{\max}.
\end{aligned}
$$

后两行可以改写成 $v_n$ 的盒子，再和速度限位取交集：

$$
\frac{q_{\min} - q}{h} \le v_n \le \frac{q_{\max} - q}{h},
\qquad
v + h\,\dot v_{\min} \le v_n \le v + h\,\dot v_{\max}.
$$

$q$ 已经贴着 $q_{\max}$ 时，上界 $(q_{\max}-q)/h$ 接近 0，这一步就不许再往限位外走。加速度限位则把 $v_n$ 限制在当前速度的邻域里，下界是 $v + h\,\dot v_{\min}$，上界是 $v + h\,\dot v_{\max}$。

$h$ 往两个方向拉这两组约束：

| $h$ | 位置盒子 $(q_{\max}-q)/h$ | 加速度窗口 $v \pm h\,\dot v$ |
| --- | --- | --- |
| 大 | 变窄，离限位还远就开始减速，偏保守 | 变宽，几乎不起作用 |
| 小 | 很宽，直到贴近限位才收紧 | 很窄 |

两者都只看一步，谁也不知道再往后几步要刹车。

所以这两组约束可以互相矛盾。设某个关节以速度 $v>0$ 冲向上限，并且

$$
v + h\,\dot v_{\min} \;>\; \frac{q_{\max} - q}{h},
$$

那么加速度允许的最小速度，仍然大于位置允许的最大速度，这一步无可行解。一步欧拉看不到制动距离。要从约束上排除这种情况，需要随剩余距离收紧速度上限，例如按 $\sqrt{2\,\lvert\dot v_{\min}\rvert\,(q_{\max}-q)}$ 限速；后面 Drake 新接口的速度衰减是另一种做法。

这三组盒子仍然是逐关节的。关节之间的配合来自目标里的 $J_G$，不是来自这些不等式。

## 式 (23)：零空间里的关节回中

$J_G$ 是 $6\times 7$，秩最多 6，比列数少，所以 $\ker J_G$ 至少一维。行满秩时它正好一维：精确实现 $V^{G_d}$ 的关节速度是一条直线。掉秩时零空间更大。不管哪种情况，式 (21)、(22) 的最优解都可能不唯一，约束只会切掉这条直线的一部分。凸求解器会自己挑一个，常见的是无约束时的最小范数，或约束的解析中心。与其把选择权留给求解器，不如把问题写成有唯一全局最优。

做法是加一个次任务：关节空间比例控制

$$
v \approx K(q_0 - q),
$$

把臂拉向名义姿势。这里的 $q$ 是这一拍测到的关节角。$q_0$ 是选定的名义姿势，臂在不耽误末端任务时该回去的那一组角度。$q_0 - q$ 是每个关节还差多少；乘上增益 $K$，差得越远，这一拍就越想转得快。本仓库的 `AddIiwaDifferentialIK` 把 $q_0$ 设成植物默认姿势，$K = 10 I_7$。

这个速度不能直接发出去，否则会改末端速度。只让它在 $J_G$ 的零空间里起作用。

记 $P(q)$ 为把广义速度映进 $\ker J(q)$ 的线性映射。老写法用投影

$$
P = I - J^{+} J.
$$

$J P = 0$，所以给任何速度加上 $P w$ 都不改变 $J v$。现在的线性代数库也可以直接给 $\ker J$ 一组标准正交基；Drake 的实现用的是这种基，行向量张成零空间，而不是上面这个 $n\times n$ 的投影矩阵。设基矩阵为 $B$，则

$$
I-J^{+}J = B^{\top}B,
\qquad
\|B^{\top}B\,e\| = \|Be\|,
$$

两种写法给出同一个二次代价。

两种写法都要先判定数值秩。靠近奇异时，最小奇异值要按某个阈值判作 0 还是非 0，零空间的维数会在这个阈值处跳变，$P$ 也跟着跳。

次任务写成软约束 $P v_n \approx P K(q_0 - q)$。括号里是两个关节速度的差：$v_n$ 是这一拍真正要发出的速度，$K(q_0-q)$ 是只想回 $q_0$ 时各关节该转多快。$P(q)$ 把这个差投进零空间，会改变末端速度的那一部分不计入误差。优化只要求：在不影响夹爪的那些关节方向上，$v_n$ 尽量像回中速度。

$$
\begin{aligned}
\min_{v_n}\quad & \bigl\| J_G(q)\,v_n - V^{G_d} \bigr\|_2^2
+ \varepsilon \bigl\| P(q)\bigl(v_n - K(q_0 - q)\bigr) \bigr\|_2^2 \\
\text{s.t.}\quad & \text{上面的约束}
\end{aligned}
$$

没有约束、并且 $P$ 真的映进 $\ker J_G$ 时，次任务不改变主任务的残差，$\varepsilon$ 可以拿掉：主任务的最优集是仿射子空间 $v^\star + \ker J_G$，次任务只在这个子空间里再挑一个点。

### 两个目标什么时候打架

有约束时这两项目标会抢同一个可行集。教材练习 [Competing objectives](https://manipulation.csail.mit.edu/pick.html#competing_objectives) 用一个二维例子看这件事。无约束时

$$
\min_{x,y}\ (x - 5)^2 + (y + 3)^2
$$

的解是 $(5,-3)$，两项互不影响。加上 $x - y \le 6$ 之后，无约束解的 $5-(-3)=8$ 越界，约束在最优点是紧的。KKT 条件给出唯一解 $(x^\star, y^\star) = (4, -2)$：为了把 $y$ 拉向 $-3$，$x$ 从 $5$ 被拽走了。把第二项乘上 $1/100$：

$$
\begin{aligned}
\min_{x,y}\quad & (x - 5)^2 + \tfrac{1}{100}(y + 3)^2 \\
\text{s.t.}\quad & x - y \le 6
\end{aligned}
$$

紧约束仍是 $x - y = 6$，解变成 $y^\star = -103/101 \approx -1.02$，$x^\star = y^\star + 6 \approx 4.98$。$x$ 回到 $5$ 附近。$y$ 既不是 $-3$，也不是完全去掉第二项时得到的值。

去掉第二项后，最优解只要求 $x=5$，$y$ 只需满足 $y \ge -1$，解不唯一；本机 Drake 选中的 Clarabel 返回 $y \approx 0$，和教材给的 $y^\star = 0$ 一致。这又是「把选择权留给求解器」的例子。约束没被激活时（无约束解已经可行），两项仍然不打架。

| 规划 | $(x^\star, y^\star)$ |
| --- | --- |
| 无约束 | $(5,\ -3)$ |
| 加 $x-y\le 6$，两项等权 | $(4,\ -2)$ |
| 加 $x-y\le 6$，第二项乘 $1/100$ | $(503/101,\ -103/101) \approx (4.98,\ -1.02)$ |
| 加 $x-y\le 6$，去掉第二项 | $x=5$，$y\ge -1$ 任取；Clarabel 给 $y\approx 0$ |

以上数值本机用 `MathematicalProgram` 解过，和手算一致。

零空间目标和末端目标的关系就是这个结构：无约束时正交，约束一紧就耦合。所以主任务权重要大得多，取 $\varepsilon \ll 1$。教材把 $\varepsilon \approx 0.01$ 当作可用的数量级。再小，Hessian $J_G^\top J_G + \varepsilon P^\top P$ 在零空间方向上的特征值只有 $\varepsilon$ 量级，条件数大约随 $1/\varepsilon$ 变差，求解器的数值会变差。

要在约束下做严格的优先级，可以用零空间饱和（Flacco, De Luca, Khatib, *IEEE TRO* 31(3), 2015）或分层 QP（Escande, Mansard, Wieber, *IJRR* 33(7), 2014）。上面这个罚函数只做软优先级。

## 用期望位姿代替期望空间速度

微分逆运动学的目标也可以是一个位姿 ${}^A X^{G_d}$，而不必直接给空间速度 ${}^A V^{G_d}$。用同一个步长 $h$，把还没走完的位姿差换成这一拍该有的空间速度。

$A$ 不是夹爪，也不是某一个关节。它是写目标位姿时选用的参考坐标系：位置从 $A$ 的原点量起，向量的分量按 $A$ 的轴来写。常见的选择是世界系，或者机器人基座。本仓库的 `AddIiwaDifferentialIK` 没有另给参考系，Drake 就用世界系当 $A$，末端系默认是 `iiwa_link_7`。输入口 `X_AE_desired` 里的 $A$ 就是这个参考系，$E$ 是末端。

### 平移

${}^A p^G_A$ 是夹爪原点现在在 $A$ 里的位置，${}^A p^{G_d}_A$ 是希望它去的位置。两个都写在 $A$ 里，才能相减。期望位置写成当前位置再走一步：

$$
{}^A p^{G_d}_A = {}^A p^{G}_A + h\,{}^A \mathrm{v}^{G}_A
\quad\Longrightarrow\quad
{}^A \mathrm{v}^{G}_A
= \frac{1}{h}\bigl({}^A p^{G_d}_A - {}^A p^{G}_A\bigr)
= \frac{1}{h}\,{}^G p^{G_d}_A .
$$

相减得到的 ${}^G p^{G_d}_A$ 是从现在指向目标的位移：$G_d$ 相对 $G$、分量仍在 $A$ 里。除以 $h$，就是这一小步用匀速走完这段位移所需要的速度。

### 转动

$R$ 是刚体此刻的朝向，一个随时间变的 $3\times 3$ 旋转矩阵。它的三列是刚体自己的 $x$、$y$、$z$ 轴，用参考系的坐标写出来。夹爪相对 $A$ 的朝向就是 ${}^A R^G$。$R$ 只管朝向，不管夹爪原点移到哪。

刚体上一个点在自己的坐标系里坐标 $p$ 不变。忽略原点的平移，它在参考系里的位置是 $Rp$。对时间求导，速度是 $\dot R\, p$。因为 $p = R^{\mathsf T}(Rp)$，改写成

$$
v = \dot R\, R^{\mathsf T} p.
$$

$RR^{\mathsf T}=I$ 对时间求导，得到 $\dot R\, R^{\mathsf T}$ 是反对称矩阵。每个 $3\times 3$ 反对称矩阵都能写成某一个向量 $\omega$ 的叉乘，所以 $v = \omega \times p$。

落在 $\omega$ 那条直线上的点满足 $\omega \times p = 0$，转动不带动它们，所以 $\omega$ 的方向就是这一瞬间的转轴。右手拇指沿 $\omega$，四指弯曲的方向是周围的点被带着走的方向。点到转轴的垂直距离为 $r$ 时，$|\omega \times p| = |\omega|\,r$，弧长速度除以半径就是角速度，所以 $|\omega|$ 的单位是 rad/s。没有在转时 $\omega = 0$。

轴角说的是从姿态 A 到姿态 B 一共绕某轴转了多少，长度是 rad。$\omega$ 说的是此刻每秒绕某轴转多少。只有这一小步里轴和转速都不变，才有 $\omega \approx$（轴角向量）$/ h$。

用相对旋转 ${}^G R^{G_d}$ 的轴角。轴角向量的方向是转轴，长度是转角。除以 $h$ 得到这一步要用的角速度。教材写成

$$
{}^A \omega^{G}_A = \frac{1}{h}\,{}^G R^{G_d} \qquad \bigl({}^G R^{G_d}\ \text{取轴角形式}\bigr).
$$

这里有一个坐标系要补上。${}^G R^{G_d}$ 的转轴是在 $G$ 里表达的，左边的角速度却表达在 $A$ 里。要先把轴转到 $A$：

$$
{}^A \omega^{G}_A
= \frac{1}{h}\,{}^A R^{G}\,\operatorname{axisangle}\bigl({}^G R^{G_d}\bigr)
= \frac{1}{h}\,\operatorname{axisangle}\bigl({}^A R^{G_d}\,({}^A R^{G})^\top\bigr).
$$

两式相等，因为

$$
{}^A R^{G_d}\,({}^A R^{G})^\top = {}^A R^{G}\;{}^G R^{G_d}\;({}^A R^{G})^\top,
$$

是同一个转动在 $A$ 里的写法。本机拿 ${}^A R^G$ 为绕 $z$ 转 90°、${}^G R^{G_d}$ 为绕 $x$ 转 0.3 rad 试过：后一式给出的轴是 $A$ 的 $y$ 轴，等于 ${}^A R^G$ 乘 $G$ 的 $x$ 轴，不是 $A$ 的 $x$ 轴。只有 ${}^A R^G = I$ 时，两种写法才没有区别。

轴角不唯一：$(a,\theta)$ 和 $(-a,-\theta)$、以及转角加 $2\pi$ 是同一旋转。实现里要取转角不超过 $\pi$ 的那一支，否则同样的位姿差会算出很大的角速度。转角正好是 $\pi$ 时两个方向一样短，轴的符号会随噪声翻转。

这一步是「用一步匀速拧到位姿差」。角速度恒定时，$h$ 秒后的相对旋转正好是 $\exp(h\,\hat\omega)$，所以取对数再除以 $h$ 是精确的；它不是轴角坐标对时间的导数。平移部分让 $G$ 原点沿直线走，转动另算，两者合起来不是一条螺旋运动。

Drake 的位姿接口在 C++ 里用 `ComputePoseDiffInCommonFrame(X_now, X_desired) / dt` 做这件事，再交给下面的速度规划。`dt` 来自参数里的 `time_step`，也就是这里的 $h$。这个函数本机的 pydrake 没有导出，Python 里只能通过位姿重载间接用到它。

## 式 (24)：方向保持，只允许减速

前面的最小二乘是让 $J_G v_n$ 在距离上靠近指令 $V^{G_d}$。碰到限位时，这个最近点可以偏到指令的侧面，夹爪立刻离开原来的方向。路径若是事先避开障碍规划好的，偏一下就会撞上。

Drake 里用了很久的一种写法把方向做成硬约束，只优化沿指令走多快：

$$
\begin{aligned}
\max_{v_n,\ \alpha}\quad & \alpha \\
\text{s.t.}\quad & J_G(q)\,v_n = \alpha\,V^{G_d}, \\
& 0 \le \alpha \le 1, \\
& \text{其余约束（位置、速度、加速度、…）}
\end{aligned}
$$

$\alpha = 1$ 是原指令。约束顶住时 $\alpha$ 下降，末端速度仍是 $V^{G_d}$ 的非负倍数，这一瞬间不偏出航向，只是变慢。播放轨迹的系统必须知道变慢了：开环按原速度时钟往前拨，机器人已经落后，下一条指令会对不上。

### 用标量缩放空间速度合理吗

几何上说得通：刚体速度 $(\omega, \mathrm{v})$ 乘 $\alpha$ 之后，刚体上每一点的速度 $\mathrm{v} + \omega\times p$ 也乘 $\alpha$，瞬时螺旋轴不变，只改快慢。

单位上，$\omega$ 是 rad/s，$\mathrm{v}$ 是 m/s。最小二乘的残差把两者平方相加，结果随单位变。式 (24) 不在这个混合范数里做投影，它要求 $J_G v_n$ 正好落在 $V^{G_d}$ 张成的射线上。是否在射线上，和旋转、平移怎么加权无关，换单位不改变解。

教材练习 [Scaling spatial velocity](https://manipulation.csail.mit.edu/pick.html#scaling_spatial_velocity) 的正文还是 TODO，只附了一段代码 `book/figures/scaling_spatial_velocity.py`。代码取两个随机四元数，建两条 slerp：一条在 $[0,1]$ 上走完，一条在 $[0,1/\alpha]$ 上走完。在对应时刻，第二条的角速度除以 $\alpha$ 等于第一条。也就是说，角速度乘 $\alpha$，等于以 $\alpha$ 倍的速率走同一条姿态路径。

### 掉秩时会怎样

$J_G$ 掉了行秩、指令又带有丢失的那个方向时，没有任何 $v_n$ 能给出 $\alpha > 0$。教材说 $v_n = 0,\ \alpha = 0$ 永远可行，机器人停下，而不是滑进别的方向。

这句话有前提：$q$ 在位置限位内，「其余约束」都允许零速度。式 (22) 的加速度限位按当前速度 $v$ 写。限位对称、为 $\pm a$ 时，要求每个关节 $\lvert v_i\rvert \le h\,a_i$ 才能一步停下；当前速度更大时，$v_n=0$ 不满足加速度约束。

## 式 (25)：遥操作时按分量饱和

式 (24) 只许整体减速。人在遥操作时，一碰约束就整机停下，会觉得臂卡住了。夹爪贴着桌面、人想沿桌面滑动时，指令里常常还有一个很小的、朝向桌面的分量。式 (24) 要求所有分量共用一个 $\alpha$，这个分量消不掉，沿桌面的分量也得一起停。

放松成每个分量各有一个 $\alpha_i$：

$$
\begin{aligned}
\max_{v_n,\ \alpha}\quad & \sum_i \alpha_i \\
\text{s.t.}\quad & J_G(q)\,v_n = E(q)\,\operatorname{diag}(\alpha)\,E^{-1}(q)\,V^{G_d}, \\
& 0 \le \alpha_i \le 1, \\
& \text{其余约束}
\end{aligned}
$$

$E(q)$ 是一个 $6\times 6$ 的矩阵，不是速度。它把六个坐标的变化率换成刚体的空间速度 $(\omega, \mathrm{v})$。这六个坐标是滚转、俯仰、偏航和 $x,y,z$，变化率写成一列 $u$：

$$
\begin{bmatrix}\omega\\ \mathrm{v}\end{bmatrix}
= E(q)\, u,
\qquad
u =
\begin{bmatrix}
\dot r\\ \dot p\\ \dot y\\ \dot x\\ \dot y\\ \dot z
\end{bmatrix}.
$$

下面三行很简单：在这个约定里 $\dot x,\dot y,\dot z$ 就是线速度 $\mathrm{v}$，所以 $E(q)$ 的平移块是单位阵，转动和平移互不掺进对方。上面三行不是。$\dot r,\dot p,\dot y$ 是欧拉角转多快，$\omega$ 是刚体绕瞬时轴转多快。同样的 $\omega$，当前姿态不同，三个欧拉角速率就不同。当前姿态由关节角 $q$ 决定，所以这张换算矩阵写成 $E(q)$。式 (25) 先在 $u$ 的六个分量上分别乘 $\alpha_i$，再用 $E(q)$ 变回 $(\omega, \mathrm{v})$，交给雅可比。Drake 里的一个实现在 [`rpy_ball_mobilizer.cc`](https://github.com/RobotLocomotion/drake/blob/d1a1d14b323c8a4a481a8d11fc8e9c527d63bf20/multibody/tree/rpy_ball_mobilizer.cc#L223)。

$E^{-1}$ 在万向节锁附近会炸，俯仰接近 $\pm 90^\circ$ 时就是这样。指令若直接用这六个导数 $u = (\dot r, \dot p, \dot y, \dot x, \dot y, \dot z)$ 给出，约束写成

$$
J_G(q)\,v_n = E(q)\,\operatorname{diag}(\alpha)\,u,
$$

不必再求 $E^{-1}$。

$\operatorname{diag}(\alpha)$ 让每个坐标各乘一个 $0$ 到 $1$ 的数。换一组坐标轴，同一个运动拆出来的六个数不一样，所以这是跟坐标绑在一起的缩放，不是刚体意义下的同一条螺旋轴。遥操作要的就是这个：人是在基座系里想 $x, y, z$ 和滚转、俯仰、偏航。沿桌面滑时，朝向桌面的分量 $\alpha_i$ 收到 $0$，沿桌面的分量可以仍是 $1$。

纯平移时三个转动导数本来是 $0$，乘上各自的 $\alpha_i$ 之后还是 $0$，末端不会凭空转起来。纯转动时三个平移导数是 $0$，也不会凭空平移。最小二乘没有这道保证：限位一紧，它可以为了减小总误差，在只命令平移时带出一点转动。

| | 式 (24) | 式 (25) |
| --- | --- | --- |
| 缩放 | 一个 $\alpha$ | 每个坐标分量一个 $\alpha_i$ |
| 保住什么 | 空间速度的射线（方向） | 每个分量不反号，原来为 0 的分量不会冒出来 |
| 方向会不会变 | 不会 | 会 |
| 碰到约束时 | 整体减速，可能停住 | 只有顶住的分量减速 |

所有 $\alpha_i$ 相等时，式 (25) 退回式 (24)。

## 本仓库实际调用的 Drake 接口

教材这一节末尾的例子标题是 Drake's DifferentialInverseKinematics，例子正文是空的，只说后面几章命令末端都用这套实现。本机 `.venv` 装的是 drake 1.60.0、manipulation 2026.10.17，里面有新旧两套，本仓库的 `AddIiwaDifferentialIK` 走的是旧的那套。下文引的接口说明来自这个版本的 docstring；标了「本机实测」的，是在 iiwa14 模型上跑出来的。

### `DoDifferentialInverseKinematics`

旧接口每次求一个 $v_{\mathrm{next}}$。文档里的规划是式 (24) 加上零空间二次项，主任务用线性代价而不是 $\varepsilon$ 加权的最小二乘。主、次两项的相对权重是 100 比 1，和教材 $\varepsilon = 0.01$ 的比例相同；但一项是线性、一项是二次，不能直接换算成同一个 $\varepsilon$。

$$
\begin{aligned}
\min_{v_{\mathrm{next}},\ \alpha}\quad & -100\,\alpha
+ \bigl\| P\bigl(v_{\mathrm{next}} - N^{+}(q)\,K\,(q_{\mathrm{nominal}} - q_{\mathrm{current}})\bigr) \bigr\|^2 \\
\text{s.t.}\quad & J\,v_{\mathrm{next}} = \alpha\,V, \\
& 0 \le \alpha \le 1, \\
& q_{\min} \le q_{\mathrm{current}} + N\,v_{\mathrm{next}}\,dt \le q_{\max}, \\
& v_{\min} \le v_{\mathrm{next}} \le v_{\max}, \\
& \dot v_{\min} \le \frac{v_{\mathrm{next}} - v_{\mathrm{current}}}{dt} \le \dot v_{\max}, \\
& \text{以及 } \texttt{AddLinearVelocityConstraint} \text{ 加进去的线性速度约束}
\end{aligned}
$$

和教材的对应关系：

| 规划里的量 | 含义 |
| --- | --- |
| $-100\alpha$ | 在方向约束下尽量把 $\alpha$ 推到 1。权重 100 是主任务；次任务是零空间上的二次项 |
| $P$ | $\ker J$ 的标准正交行基，不是 $I-J^+J$ |
| $K$ | `joint_centering_gain`。默认是 0，不回中 |
| $q_{\mathrm{nominal}}$ | 回中的目标姿势 |
| $N(q)$ | $\dot q = N(q)\,v$。$q$ 和 $v$ 维数相同时默认单位阵；有位置限位且 $\dim q\neq\dim v$ 时必须传入 `MakeVelocityToQDotMap()` |
| $N^+$ | $v = N^+ \dot q$。雅可比列不满秩且 $\dim q\neq\dim v$ 时必须传入 |
| `dt` | 参数 `time_step`，默认 1 s。直接调用函数时要改成控制周期；经过积分器时由构造参数覆盖 |

#### 返回状态

| 状态 | 什么时候出现 |
| --- | --- |
| `kSolutionFound` | 正常求解 |
| `kNoSolutionFound` | $q$ 已经不可行、一步速度又拉不回来；`joint_velocities` 为空（Python 里是 `None`） |
| `kStuck` | 求解成功，但 $\alpha$ 低于 `get_maximum_scaling_to_report_stuck()`（默认 0.01），几乎没动 |

文档说 $q$ 可行时 $v=0,\ \alpha=0$ 应当总是可行解。按上面的公式，这还要求 $v_{\mathrm{current}}$ 每个分量都满足 $-dt\,\dot v_{\max} \le v_{\mathrm{current}} \le -dt\,\dot v_{\min}$；设了加速度限位、又直接传入较大的当前速度时，零速度不一定可行。

#### 速度重载

`V_WE_desired` 或 `V_AE_desired` 是 6 维空间速度。函数内部把 $V$ 和 $J$ 转到末端系 $E$ 里表达，再按 `end_effector_velocity_flag`（顺序 $\omega_x,\omega_y,\omega_z,\mathrm{v}_x,\mathrm{v}_y,\mathrm{v}_z$）去掉为假的那些行。所以这组掩码选的是末端体坐标系的轴，不是世界系的轴。默认六行全跟踪。

#### 位姿重载

位姿重载不接收现成的空间速度。它先用 `ComputePoseDiffInCommonFrame / time_step` 得到 $V$，再解上面的规划。末端速度限位只在这个重载里生效（setter 的文档写的是 "When calling DoDifferentialInverseKinematics with a desired end-effector pose"）。它们不是规划里的约束，而是求解前先对 $V$ 做的截断。

**本机实测**：在 iiwa14 上把 `time_step` 设为 0.01 s，给一个使 $V=(0,0,10,\ 10,0,3)$ 的位姿差，限位设成角速度 2 rad/s、平移每轴 $\pm 2$ m/s。

| | 角速度 $\omega$ (rad/s) | 平移 $\mathrm{v}$ (m/s) |
| --- | --- | --- |
| 位姿差除以 `time_step` | $(0,\ 0,\ 10)$ | $(10,\ 0,\ 3)$ |
| 求解后 $J v$（$\alpha = 1$） | $(0,\ 0,\ 2)$ | $(2,\ 0,\ 2)$ |
| 截断方式 | 按范数缩放，方向不变 | 逐分量截断，方向改变 |

这意味着在这一步，式 (24) 保持的是截断后的方向。位姿差大、`time_step` 又小时，末端平移不会沿直线走向目标。想保方向，可以先把位姿目标插值成足够密的轨迹，让每一步的位姿差本来就在限位以内。

这套接口没有实现式 (25) 的逐分量 $\alpha_i$。`book/intro/intro.ipynb` 的手柄遥操作直接把摇杆填进一个 6 维 `V_WE_desired`，再调用这个函数，走的仍是单个 $\alpha$。

### `AddIiwaDifferentialIK` 填进去的数

`manipulation/systems.py` 把 `DifferentialInverseKinematicsIntegrator` 加进图。积分器每拍调用上面的函数，把速度积分成关节位置指令。

| 端口 | 作用 |
| --- | --- |
| `X_AE_desired` | 期望位姿 |
| `robot_state`（可选） | 测量状态，只用其中的位置 |
| `use_robot_state`（可选） | 为真时用测量关节角线性化，否则用积分器自己的位置状态 |
| `joint_positions` | 输出的关节位置指令 |

默认用内部状态，等于把速度指令开环积下去。文档写明：把测量关节角接回这个反馈，冗余关节可能出现没有阻尼的振荡（Drake issue 9773）。内部状态的初值要么来自已连接的 `robot_state`，要么要调用 `SetPositions`，否则第一拍的 $q$ 不是臂的当前姿势。

#### 积分器里的加速度限位

积分器只往自己的植物上下文里写关节位置，不写速度，所以每一拍传给规划的 `v_current` 都是 0。加速度限位因此变成

$$
\Delta t\,\dot v_{\min} \le v_{\mathrm{next}} \le \Delta t\,\dot v_{\max},
$$

是一个很紧的速度上限，而不是限制相邻两拍速度之差。

**本机实测**：`time_step` 设为 0.01 s，关节速度限位 2 rad/s，加速度限位 10 rad/s²，给一个 0.3 m 外的位姿目标。连续 8 拍，每拍的最大关节速度都是 0.1 rad/s，即 $0.01 \times 10$，没有逐拍增加，状态是 `kStuck`。反过来，这也保证 $v_{\mathrm{next}}=0$ 在积分器里总满足加速度约束。

#### 帮助函数设置的参数

7 关节 iiwa：

| 参数 | 值 |
| --- | --- |
| `time_step` | `plant.time_step()`，传给积分器后会覆盖参数里的 `time_step` |
| 名义关节角 | 植物默认上下文里的 $q$ |
| 末端角速度上限 | 2 rad/s |
| 末端平移速度 | 每个方向 $[-2, 2]$ m/s |
| 关节速度限位 | $\pm[1.4,\ 1.4,\ 1.7,\ 1.3,\ 2.2,\ 2.3,\ 2.3]$ rad/s |
| 回中增益 $K$ | $10 I_7$ |
| 末端坐标系 | 默认 `iiwa_link_7` |

3 关节平面 iiwa 用另一组速度限位 $[1.4,\ 1.3,\ 2.3]$，并且 `end_effector_velocity_flag = [True, False, False, True, False, True]`，只把三行放进规划。代码注释写这组掩码是在末端体坐标系里取的。平面模型没有设置 $10 I$ 的回中增益。

使用前提：

- 参数的维数取自 `plant.num_positions()`，7 关节分支的回中增益却写死成 $10 I_7$。所以传进来的必须是只含 iiwa 的控制用植物；植物里还有夹爪或物体时，维数对不上。
- `time_step` 取自植物。连续时间植物的 `time_step()` 是 0，而 `set_time_step` 要求 $dt > 0$，所以这个植物也必须是离散的。
- 关节位置限位、关节加速度限位这个帮助函数都没设，默认构造出来的参数里这两项是空的。需要时用返回系统的 `get_mutable_parameters()` 改，例如 `set_joint_position_limits(...)`。

### 新接口长什么样

`DifferentialInverseKinematicsSystem` 是 Drake 较新的框架。旧接口的文档说，这套实现在真机上效果更好，而且代价和约束更容易定制。它无状态，按固定 $\Delta t$ 读当前 $q$，输出广义速度。主目标是最小二乘

$$
G\,\bigl\| S\,\bigl(V_d - J\,v_{\mathrm{next}}\bigr) \bigr\|^2 .
$$

$S$ 按目标坐标系屏蔽 $\omega, \mathrm{v}$ 的某些轴，$G$ 是 `cartesian_qp_weight`。次目标是零空间回中

$$
\bigl\| P\,\bigl(v_{\mathrm{next}} - K\,(q_{\mathrm{nominal}} - q)\bigr) \bigr\|^2 .
$$

文档建议主目标比次目标大约重 100 倍，并且两边必须用同一组轴掩码和同一张雅可比，否则回中项会改到主任务还在跟踪的方向。

可选约束包括末端位置限位、末端速度限位、碰撞、关节速度、静力稳定。其中关节速度限位在靠近位置限位时会再缩一层：离限位近到 `min_margin` 时，朝限位方向的允许速度降到 0；远到 `influence_margin` 时恢复到配置的速度上限。这是式 (22) 那种一步欧拉之外的另一种「用速度限位守住位置」的写法。

新接口的主目标是式 (20) 那种最小二乘，不是式 (24) 的射线约束。碰到约束时，末端速度可以偏离指令方向。本仓库的 iiwa 帮助函数还没有换成它。
