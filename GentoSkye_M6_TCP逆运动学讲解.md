# GentoSkye M6：从夹爪 TCP 求七个关节角

输入是单臂基座系下的夹爪抓取中心（TCP）位姿，加一组参考关节角。输出是这一条臂的 J1～J7。`inverse_kinematics()` 只计算，不驱动机械臂。

M6 用的是几何闭式解，函数是 `FX_InvKine_Pilot`，位于 [FXKinematics.cpp](SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp) 第 1338 行。肩用 ZYZ 拆开，腕用 ZYX 拆开。

下面的图用天机 CCS 图的同一套颜色：**红是 +X，绿是 +Y，蓝是 +Z**。长度来自 [GentoSkye V3.0 M6SC-696 默认配置](控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini)。100 mm 是示例工具，不是夹爪标定值。侧视图都是从基座 `+Y` 朝原点看，所以 `+X` 向右、`+Z` 向上、`+Y` 朝向读者。

## 先看这五步

![五步：读 TCP、退到腕心、求 J4、解肩和腕、留下靠近参考角的一组](figures/gento-m6-ik-framework.svg)

| 步 | 这一步决定什么 | 本例得到 |
|---|---|---|
| 1. 读 TCP | 抓取中心在哪，夹爪朝哪 | 位置 `(595, 0, 174.5)` mm，工具 `+Z` 指向基座 `+X` |
| 2. 退到腕心 | 肩肘三角形要用的点 | 腕心 `(400, 0, 174.5)` mm |
| 3. 求 J4 | 肘弯多少 | `−103.73°` |
| 4. 解肩和腕 | 肘在哪个平面，腕再补多少朝向 | 肩 `[0, −35.09, 0]`，腕 `[0, 48.82, 0]` |
| 5. 留下一组 | 同一 TCP 有多组角时留哪组 | `[0, −35.09, 0, −103.73, 0, 48.82, 0]°` |

参考关节是 `[0, −30, 0, −100, 0, 45, 0]°`。前三个角用来放肘平面；最后选解时会比较全部七个角。

## 零位时手臂和坐标系

天机图里的手臂是竖直的，法兰 `Z` 朝上，肘部标着 `a4, a5 = 18`。GentoSkye M6 零位是同一种 CCS 排布。下图按 SDK 在关节角全为 0 时的正运动学画出。

![零位侧视：基座、肩、肘、腕、法兰、TCP，以及 174.5、287、314、95、100 mm](figures/gento-m6-zero-frames.svg)

| 图上的点 | 零位位置 (mm) | 这一步逆解用它做什么 |
|---|---|---|
| 基座 B | `(0, 0, 0)` | TCP 矩阵就写在这个系里 |
| 肩 J1 | `(0, 0, 174.5)` | J2、J3 的原点也在这里，轴向不同 |
| 肘 J4 | `(18, 0, 461.5)` | 18 mm 是肘偏置，对应天机图的 `a4、a5` |
| 腕 J5 | `(0, 0, 775.5)` | J6、J7 的原点也在这里 |
| 法兰 | `(0, 0, 870.5)` | 夹爪的安装面 |
| TCP | `(0, 0, 970.5)` | 示例工具沿法兰 `+Z` 再伸出 100 mm |

零位时，基座、肩 J1、腕 J5、法兰和 TCP 的三轴相同：`+X` 向右，`+Y` 朝向读者，`+Z` 朝上。工具 `+Z` 就是这条朝上的轴。肘 J4 不同，它的 `+Y` 沿手臂向上，`+Z` 背离读者。

肩到腕的几何上限是 `L1 + L2 ≈ 602.08 mm`。容易看成整臂长度的 696 mm，是零位肩到法兰的 `287 + 314 + 95`。

## 第 1 步：读目标矩阵

本例把同一把工具从朝上转到水平。TCP 仍在肩的高度，工具 `+Z` 改成指向基座 `+X`。

![示例姿态：肘在上，工具 +Z 水平向右，工具 +X 向下](figures/gento-m6-example-pose.svg)

矩阵按列读。第三列就是工具 `+Z`。

![目标矩阵：第三列 (1, 0, 0) 表示工具 +Z 指向基座 +X](figures/gento-m6-matrix.svg)

Python 里按行展开，位置落在下标 `3、7、11`：

```python
target = np.array([
    [ 0, 0, 1, 595.0],
    [ 0, 1, 0,   0.0],
    [-1, 0, 0, 174.5],
    [ 0, 0, 0,   1.0],
])
params = FX_InvKineSolverParams()
params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
params.m_Input_IK_RefJoint[:] = [0, -30, 0, -100, 0, 45, 0]
params.m_Input_IK_ZSPType = 0
result = robot.inverse_kinematics(0, params)
```

`arm_idx` 为 `0` 是左臂，`1` 是右臂。入口是 `GentoRobot.inverse_kinematics`，位于 [GentoRobot.py](SDK/00040701/PYTHON_SDK/GentoRobot.py) 第 3264 行。

目标如果写在躯干系，先换到这条臂自己的基座，再送进求解器：

```text
T_arm_tcp = inverse(T_body_arm) @ T_body_tcp
```

这里的 `arm` 是单臂基座，不是肩点。换完以后不要再手减 174.5 mm。左臂和右臂各用自己的基座矩阵，厂家示例见 [example_kine_BasicKinematics_withGentoSkyeBody.py](SDK/00040701/PYTHON_EXAMPLE/example_kine_BasicKinematics_withGentoSkyeBody.py) 第 159 行。

## 第 2 步：从 TCP 退到腕心

肘角要用腕心，朝向要用法兰。求解器连做两次矩阵乘法：

```cpp
FX_MMM44(solve_para->m_Input_IK_TargetTCP, pRobot->m_KineBase.m_InvTool, m_flan);
FX_MMM44(m_flan, pRobot->m_KineBase.m_InvFlange, m_wrist);
```

`FX_MMM44(A, B, C)` 是 `C = A @ B`。本例工具沿法兰 `+Z` 伸出 100 mm，法兰离腕心 95 mm，两段同向，所以可以按 `腕心 = TCP − 195 × 工具 +Z` 验算。工具有侧向偏移时仍要用上面的矩阵。

![同一 TCP 位置：工具 +Z 向右时肩腕距 400 mm；改成向下后腕心抬高，肩腕距 626 mm](figures/gento-m6-reach.svg)

| 工具 +Z | 腕心 (mm) | 肩腕距 | SDK 结果 |
|---|---|---:|---|
| `(1, 0, 0)` 向右 | `(400, 0, 174.5)` | 400 | 成功，`J4 ≈ −103.73°` |
| `(0, 0, −1)` 向下 | `(595, 0, 369.5)` | 626.14 | `−1010`，`m_Output_IsOutRange = 1` |

第二种姿态在算 J4 之前就返回。抓取点没动，腕心已经超出肩到腕的外边界。

## 第 3 步：用肩腕距求 J4

肩点取第 2 个关节原点，零位是 `(0, 0, 174.5)`。肩腕距记作 `ablen`。`ablen + 0.001 >= 602.08` 时直接失败，输出里回填的是参考角，不是新解。

通过之后，余弦定理给出肘部夹角，再配上零位基准角 `Angt ≈ 173.13°`，得到两个 J4：

![肩、肘、腕三角形：底边 400 mm，两腰是含 18 mm 偏置的有效臂长](figures/gento-m6-j4.svg)

```text
L1 = sqrt(287² + 18²) ≈ 287.56
L2 = sqrt(314² + 18²) ≈ 314.52
θ = acos((L1² + L2² − 400²) / (2·L1·L2)) ≈ 83.138°  # 肘三角形的内角
Angt = 180° − atan2(18, 287) − atan2(18, 314) ≈ 173.130°
两个 J4：Angt − θ ≈ 89.993°；Angt + θ − 360° ≈ −103.732°
```

M6 的 J4 限位是 `[-145°, 60°]`，所以 `89.99°` 超上限。但几何求解这一步还不按限位筛选：本例把 `−103.73°` 放入 A 分支、`89.99°` 放入 B 分支，分别计算肩和腕。第 5 步才比较两组与参考角的距离，选定后由 CCS 层检查限位。

## 第 4 步：放好肘平面，再拆肩和腕

TCP 的位置和朝向是 6 个数，手臂有 7 个关节。剩下的一个自由度是肘绕肩腕连线转动。TCP 可以不动，J1～J3 和 J5～J7 一起变，J4 的弯曲程度不变。

![固定 TCP：侧视里肘的高度改变；沿肩腕轴看，肘点在圆上](figures/gento-m6-elbow.svg)

下面按源码算本例实际选中的 **A 分支**（`J4 = −103.732°`）。先想清楚各部分在解什么：**J4 决定弯多少；J1～J3 决定这条弯好的臂往哪边摆，让腕心到达 `W`；J5～J7 再把法兰转到目标朝向。** 在本例的侧视图里，肩让上臂从竖直向右转 `35.091°`，肘再让前臂向右转 `103.732°`，腕把多出来的 `48.823°` 转回来。下面就算这几个数字从哪来，以及不是纯侧视时怎么取出全部六个角。

![肩部按 Z、Y、Z 拆成 J1～J3；腕部按 Z、Y、X 拆成 J5～J7](figures/gento-m6-decoder.svg)

### 4.1 用参考角定肘平面

肩和腕是两个固定点，但过这条连线可以摆出很多个平面。参考角的用途是选其中一个平面，**不是**把参考 J1～J3 直接当答案。SDK 在 `ZSPType = 0` 时，用参考 J1～J3 做正运动学，取第 3 关节坐标系的 X 轴作为初始参考方向 `r`。`ZSPType = 1` 则使用 `m_Input_IK_ZSPPara` 的前三项作为 `r`；传的是方向，不是肘点坐标。

本例肩点 `S = (0, 0, 174.5)`、腕心 `W = (400, 0, 174.5)`，肩腕连线沿基座 `+X`。我们要的是 `r` 中**垂直于这条线**的那一部分：沿连线的分量只指向肩或腕，不会告诉我们肘往哪边抬。SDK 用两次叉乘取出这个方向。`unit` 表示除以向量长度，只保留方向：

```text
u = unit(W − S)                      # SDK 的 va2b_norm，肩指向腕
n = unit(u × r)                      # 肘平面的法向
v = unit(n × u)                      # 肘平面内的横向，SDK 更新后的 ref_vx
```

本例参考肩角 `[0, −30, 0]°` 等效于 `Ry(+30°)`，所以参考 X 轴是 `r = (cos 30°, 0, −sin 30°) = (0.8660, 0, −0.5)`。去掉沿肩腕线的 X 分量，就只剩 `(0, 0, −0.5)`，归一化得到 `v = (0, 0, −1)`。因此 `u` 和 `v` 张成基座的 XZ 平面；A 分支把肘放在 `−v` 一侧，也就是肩腕连线上方。如果 `r` 与 `u` 近似平行，剩下的分量太小，就无法稳定确定这个平面。

### 4.2 在肘平面里找上臂和前臂的轴线交点

有了平面，接下来只需在里面算一个二维三角形。已知 `d = |W − S| = 400 mm`。第 3 步的三角形以**实际 J4 原点**为顶点，它的两条斜边 `L1、L2` 含有 18 mm 偏置，所以斜边方向还不是连杆轴线方向。先求肩端底角 `a0`、腕端底角 `b0`，然后用 `atan2(横向偏置, 轴向长度)` 算出各差多少度。在 A 分支，这两个偏置角都加上去：

```text
a0 = acos((d² + L1² − L2²) / (2·d·L1)) ≈ 51.321°
b0 = 180° − a0 − θ                     ≈ 45.542°

Ang1 = atan2(18, 287)                   ≈ 3.589°
Ang2 = atan2(18, 314)                   ≈ 3.281°
a = a0 + Ang1                          ≈ 54.909°
b = b0 + Ang2                          ≈ 48.823°
```

把肩腕轴画成二维横轴，肩在 `(0, 0)`、腕在 `(400, 0)`，二维纵轴朝 `−v`，也就是图上的上方。上臂轴线从肩向右上方走，与横轴夹角 `a = 54.909°`；从腕沿前臂轴线往回走是左上方，相对于横轴正方向的角度是 `180° − b = 131.177°`。所以第一条线的斜率为正，第二条为负。SDK 的 `FX_SolveTrange2D` 就是在找同时落在这两条线上的 `(x, h)`：

![从肩 S 向右走 x、再往上走 h 到达连杆轴线交点 Q；Q 不等于实际 J4 原点 E](figures/gento-m6-step4-axis-intersection.svg)

```text
k1 = tan(a)        ≈  1.423354
k2 = tan(180° − b) ≈ −1.143197
h = k1·x = k2·(x − 400)

x = −400·k2 / (k1 − k2) ≈ 178.169 mm    # pt[0]，从肩向右走
h = k1·x                ≈ 253.597 mm    # pt[1]，再向上走
Q = S + x·u − h·v ≈ (178.169, 0, 174.5 + 253.597) mm
```

`Q` 是上臂和前臂两条轴线的交点，**不是**图上带 18 mm 偏置的 J4 关节原点。第 3 步用物理肘点和有效臂长求弯曲量；这里用修正后的轴线方向来求旋转矩阵。

普通 B 分支则先减去 `Ang1、Ang2`，取底角修正后的绝对值求交；若取绝对值前两个角都小于 `0.001°`，就把 `h` 反号。B 用 `Q = S + x·u + h·v`，之后同样组矩阵和拆角。若 J4 候选接近 0°，SDK 另有专门分支，本例不走那里。

### 4.3 肩：从 `A_M123` 取 J1～J3

得到 `Q` 以后，`Q − S` 就告诉我们上臂的局部 `+Z` 指向哪里，`W − Q` 则给出前臂的局部 `+Z`。但只知道一根轴还不够：绕这根轴转，`+Z` 的方向还是一样。SDK 还用前面定好的肘平面来确定另外两根轴。先用 `z × v` 找垂直于肘平面的 `y`，再用 `y × z` 找和两根轴垂直的 `x`，最后把它们按 **X、Y、Z 三列**排列。把源码里逐个分量的计算写成向量式就是：

```text
z123 = unit(Q − S)         z567 = unit(W − Q)
y123 = unit(z123 × v)      y567 = unit(z567 × v)
x123 = unit(y123 × z123)   x567 = unit(y567 × z567)

M = [x123 | y123 | z123]   # A_M123，肩部需要产生的旋转
N = [x567 | y567 | z567]   # A_M567，腕关节转动之前的前臂朝向
```

例如上臂向右 `178.169 mm`、向上 `253.597 mm`，归一化就是 `z123 ≈ (0.574871, 0, 0.818244)`，也就是 `M` 的第三列。叉乘得到 `y123 = (0, 1, 0)`、`x123 ≈ (0.818244, 0, −0.574871)`。在侧视图里，`a` 是上臂和**水平线**的夹角，而上臂从零位的**竖直线**出发，所以它向右倾的是 `90° − a = 35.091°`。把三列排起来：

```text
M ≈ [ 0.818244   0   0.574871 ]
    [ 0          1   0        ]
    [−0.574871   0   0.818244 ]
```

![肩部三根局部轴按 X、Y、Z 排成 M 的三列；第三列读 α、β，第三行前两项读 γ](figures/gento-m6-step4-shoulder-columns.svg)

`FX_Matrix2ZYZ_DGR` 是 SDK 里把一个旋转矩阵拆成 Z–Y–Z 三个角的函数。它把 `M` 写成 `Rz(α) @ Ry(β) @ Rz(γ)`。可把三个角理解为：**`α` 决定上臂往哪个方位倾，`β` 是偏离竖直的角度，`γ` 把上臂绕自己的轴转到肘平面要求的方向。** 右边的 `Rz(γ)` 不会改变局部 Z 轴，所以第三列的 `(sinβ·cosα, sinβ·sinα, cosβ)` 只含 `α、β`；第三行的前两项 `(-sinβ·cosγ, sinβ·sinγ)` 则可以取出 `γ`。SDK 还用这两项的平方和开根得到 `sinβ`。

下面 `M[行,列]` 从 0 开始，`hypot(a,b) = √(a² + b²)`。`atan2(y,x)` 读出 `(x,y)` 相对于正 X 轴的角度，能区分象限，结果转成度。普通分支里 `sinβ > 0`，因此源码对 `atan2` 两个参数同除 `sinβ` 的步骤可以省略。直接代入上面的矩阵：

```text
α = atan2(M[1,2],  M[0,2])                 = atan2(0,        0.574871) ≈  0°
β = atan2(hypot(M[2,0], M[2,1]), M[2,2])   = atan2(0.574871, 0.818244) ≈ 35.091°
γ = atan2(M[2,1], −M[2,0])                 = atan2(0,        0.574871) ≈  0°

[J1, J2, J3] = [α, −β, γ] ≈ [0, −35.091, 0]°
```

`β` 是数学旋转角；M6 定义的 J2 正方向与它相反，所以 `J2 = −β`。SDK 还生成等价的 `[J1 + 180°, −J2, J3 + 180°]`，按最短圆周角差之和选更接近参考肩角的一组。`β` 接近 0° 时，前后两个 Z 转角几乎绕同一根轴，不能稳定分开。SDK 用参考 J1 固定第一个角，再从合起来的 Z 转角里扣掉 J1：`J3 = atan2(−M[0,1], M[0,0]) − J1`。

### 4.4 腕：先扣掉前段旋转，再从剩余矩阵取 J5～J7

`F` 是第 2 步留下的**目标法兰旋转**，三列是目标法兰的 X、Y、Z 轴在基座里朝哪。`N` 是前臂的朝向。腕关节要知道的不是目标相对基座怎么转，而是**站在前臂坐标系里看，法兰的三根轴应该摆到哪**。设这个相对旋转为 `R`，把它换到基座里就是 `N @ R = F`。从左边乘 `N` 的逆才能解出 `R`；旋转矩阵的逆等于转置，所以 SDK 用的是 `R = Nᵀ @ F`（源码里叫 `A_M567_tran`），不能逐项把两个矩阵相减。

本例前臂沿 `W − Q ≈ (221.831, 0, −253.597)` 指向右下方，在肩腕水平线下方 `b = 48.823°`。所以它从竖直 `+Z` 算起已经向右转了 `90° + b = 138.823°`，即 `N = Ry(138.823°)`。工具只有平移，目标法兰的 `F` 正好是 `Ry(90°)`。两者在本例恰好绕同一根 Y 轴，因此可以用角度相减来验算：`90° − 138.823° = −48.823°`。一般三维姿态仍然要做矩阵乘法。

![前臂 +Z 向右下，目标法兰 +Z 向右；腕反向补 48.823°，按关节方向写入 J6 为正](figures/gento-m6-step4-wrist-correction.svg)

```text
R = Nᵀ @ F ≈ [ 0.658394   0  −0.752674 ]     # Ry(−48.823°)
             [ 0          1   0        ]
             [ 0.752674   0   0.658394 ]
```

M6 的 CCS 分支调用 `FX_Matrix2ZYX`，即 SDK 里把旋转矩阵拆成 Z–Y–X 三个角的函数。它把 `R` 写成 `Rz(α) @ Ry(β) @ Rx(γ)`。这里最后一根转轴换成了 **X**，所以先看**第一列**：`Rx(γ)` 不会改变局部 X 轴，这一列 `(cosβ·cosα, cosβ·sinα, −sinβ)` 就能算出腕部的 `α、β`。再用第三行的后两项 `(cosβ·sinγ, cosβ·cosγ)` 算 `γ`。普通分支里 `cosβ > 0`，源码中同除以 `cosβ` 的步骤可省略：

```text
α = atan2(R[1,0], R[0,0])                   = atan2(0,         0.658394) ≈   0°
β = atan2(−R[2,0], hypot(R[0,0], R[1,0]))   = atan2(−0.752674, 0.658394) ≈ −48.823°
γ = atan2(R[2,1], R[2,2])                   = atan2(0,         0.658394) ≈   0°

[J5, J6, J7] = [α, −β, γ] ≈ [0, 48.823, 0]°
```

`J6` 同样按关节方向取反。与肩不同，CCS 在每个肘分支只采用一组腕角。`β` 非常接近 `±90°` 时，矩阵解码器把外侧两个角置零并返回 `false`；本例所走的 CCS A 分支没有检查这个布尔值，不能把这个近奇异输出当成普通的精确三角解。

### 4.5 换一个肘平面，看六个角都不为零时怎么算

保持目标 TCP 和参考关节不变，只改 `ZSPType = 1`、参考方向 `(0, sin(10°), −cos(10°))`。这个方向和肩腕轴垂直，所以就是新的 `v`。`x、h` 都不变，只是把 `h` 沿新的 `−v` 放出去，得到 `Q ≈ (178.169, −44.037, 424.244) mm`。按 4.3 节叉乘组出新的 `M、N`，再按 4.4 节算 `R = Nᵀ @ F`：

```text
M ≈ [ 0.818244   0          0.574871 ]    R ≈ [ 0.648391   0.114329  −0.752674 ]
    [ 0.099825   0.984808  −0.142087 ]        [−0.173648   0.984808   0        ]
    [−0.566137   0.173648   0.805813 ]        [ 0.741239   0.130700   0.658394 ]

J1 =  atan2(−0.142087, 0.574871) ≈ −13.883°    J5 =  atan2(−0.173648, 0.648391) ≈ −14.993°
J2 = −atan2( 0.592170, 0.805813) ≈ −36.311°    J6 = −atan2(−0.741239, 0.671241) ≈  47.837°
J3 =  atan2( 0.173648, 0.566137) ≈  17.052°    J7 =  atan2( 0.130700, 0.658394) ≈  11.228°
```

上面 `0.592170` 是 `hypot(M[2,0], M[2,1])`，`0.671241` 是 `hypot(R[0,0], R[1,0])`。六个角都与离线 SDK 一致。两个例子都选中 A 分支：改变的是肘平面，腕心和肩腕距都没变，所以 J4 仍为 `−103.732°`。

### 第 4 步对应的 SDK 源码

蓝色的文件名是本地源码链接，只用于对照实现，算例不用点开也能跟着算。链接现在只指向文件，不依赖 Markdown 预览跳到指定行。如果文件链接也打不开，在编辑器里按 `Ctrl+P`，输入下面这种 `文件名:行号` 的格式。

- [FXKinematics.cpp](SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp)：`FXKinematics.cpp:1514` 定肘平面，`:987` 是二维求交函数，`:2075` 是 A 分支计算，`:2100` 起构造肩和前臂矩阵，`:2166` 解肩及选分支，`:2233` 求腕部剩余旋转，`:2329` 是 CCS 的腕部解码调用。B 分支在 `:2357`，J4 近零分支在 `:1791`。
- [FXMatrix.cpp](SDK/00040701/C_SDK/FXUtility/FXMath/FXMatrix.cpp)：`FXMatrix.cpp:2765` 是肩用的 `FX_Matrix2ZYZ_DGR`，`FXMatrix.cpp:2559` 是腕用的 `FX_Matrix2ZYX`。

## 第 5 步：在两套肘弯里留一组

另一侧肘弯也解出来，J4 是另一个候选。两侧都写入 `m_OutPut_AllJoint`。最后把肩三项、J4、腕三项与参考角的圆周差加起来，留和小的一侧。`179°` 和 `−179°` 只差 `2°`。

![A 侧 J4 为 −103.73°，离参考 −100° 更近](figures/gento-m6-select.svg)

本例候选数是 4。候选数不是合法解数。几何解返回真之后，`FX_InvKine_Pilot_CCS` 才检查关节限位和 J6/J7 联合限制，见 [FXKinematics.cpp](SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp) 第 2774 行。

成功时 Python 返回原来的参数结构，失败时返回整数。不要写 `if result:`，负数也是真值。

```python
if not isinstance(result, FX_InvKineSolverParams):
    raise RuntimeError(f"IK 失败，错误码 {result}")
joints = result.m_Output_RetJoint[:]
```

## 照着跑一次

在本仓库根目录运行。需要 `SDK/00040701`、匹配的 `libGentoSDKPY.so` 和 NumPy。代码读默认 INI，初始化左臂，不连接控制器，也不发运动指令。

```python
import configparser
from pathlib import Path
import sys

import numpy as np

root = Path(".")
sys.path.insert(0, str((root / "SDK/00040701").resolve()))
from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

ini = root / "控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini"
cfg = configparser.ConfigParser(interpolation=None)
with ini.open(encoding="utf-8-sig") as stream:
    cfg.read_file(stream)


def row(section, keys):
    return [cfg.getfloat("R.A0." + section, key) for key in keys]


def check(code):
    if code != 0:
        raise RuntimeError(f"SDK 初始化或工具设置失败：{code}")


dh_keys = ["Alpha", "A", "D", "Theta"]
dh = [row(f"L{i}.DH", dh_keys) for i in range(7)] + [row("FLANGE", dh_keys)]
limits = ["LimitPos", "LimitNeg", "VelMax", "AccMax"]
pnva = [row(f"L{i}.BASIC", limits) for i in range(7)] + [[0] * 4]
bound = [row("CTRL", [f"BD67{q}{i}" for i in range(3)]) for q in ("PP", "NP", "NN", "PN")]

robot = GentoRobot()
try:
    check(robot.init_single_arm_manual(
        0, cfg.getint("R.A0.BASIC", "Type"), dh, pnva, bound,
        [0] * 3, [0] * 7, [[0] * 3 for _ in range(7)], [[0] * 6 for _ in range(7)],
    ))
    tool = np.eye(4)
    tool[2, 3] = 100.0
    check(robot.set_tool(0, tool.tolist()))

    rotations = {
        "水平向右": [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
        "竖直向下": [[-1, 0, 0], [0, 1, 0], [0, 0, -1]],
    }
    for name, rotation in rotations.items():
        target = np.eye(4)
        target[:3, :3] = rotation
        target[:3, 3] = [595, 0, 174.5]
        params = FX_InvKineSolverParams()
        params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
        params.m_Input_IK_RefJoint[:] = [0, -30, 0, -100, 0, 45, 0]
        params.m_Input_IK_ZSPType = 0
        result = robot.inverse_kinematics(0, params)
        if not isinstance(result, FX_InvKineSolverParams):
            print(name, "IK 失败:", result, "超范围标志:", params.m_Output_IsOutRange)
            continue
        joints = [round(q, 3) for q in result.m_Output_RetJoint[:]]
        print(name, "候选数:", result.m_OutPut_Result_Num, "关节角(°):", joints)
finally:
    robot.cleanup()
```

预期输出：

```text
水平向右 候选数: 4 关节角(°): [0.0, -35.091, 0.0, -103.732, 0.0, 48.823, 0.0]
竖直向下 IK 失败: -1010 超范围标志: 1
```

换自己的目标时，改 `target[:3, :3]`、`target[:3, 3]` 和 `m_Input_IK_RefJoint`，并让 `tool` 等于实际的法兰到抓取中心。

## 解失败时先看哪张图

| 现象 | 先看 | 再核对 |
|---|---|---|
| 位置没变，一改朝向就失败 | 腕心那张对比图 | 肩腕距是否超过 602 mm；是否把躯干系当成了单臂基座，或把米当成了毫米 |
| 连续目标之间关节跳变 | 肘绕肩腕轴那张图 | 下一帧的参考角要用上一帧成功的解 |
| 返回了角度，但臂不动或报超限 | A/B 选解那张图 | `m_Output_JntExdTags` 和 J6/J7 联合限制 |

| 错误码 | 含义 |
|---|---|
| `−2` | 控制器没连上。能 ping 通也不代表 SDK 已应答 |
| `−1010` | 目标不可达或奇异。看 `m_Output_IsOutRange`、`m_Output_IsDeg` |
| `−1011` | 选中的角超出限位 |

错误码在 [FXErrorCode.h](SDK/00040701/C_SDK/Common/FXErrorCode.h) 第 104 行。实机参数要在连接成功后，对照在线初始化读到的 DH，见 [L1Robot.cpp](SDK/00040701/C_SDK/L1Robot/L1Robot.cpp) 第 7854 行。这次离线计算没有读到 `6.6.7.100`，当时 SDK 连接返回 `−2`。
