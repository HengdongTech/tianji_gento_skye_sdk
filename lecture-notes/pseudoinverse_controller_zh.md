# 伪逆控制器的信号链路

> **笔记本**：[book/pick/pseudoinverse.ipynb](../../manipulaton-learning-notes/book/pick/pseudoinverse.ipynb) · [book/pick/jacobian.ipynb](../../manipulaton-learning-notes/book/pick/jacobian.ipynb)  
> **教材**：MIT《Robotic Manipulation》例 3.7，式 (19)；[§3.6.2](https://manipulation.csail.mit.edu/pick.html#section:jacobian_invertibility)，例 3.8  
> **关联笔记**：[analytic_vs_geometric_jacobian_zh.md](./analytic_vs_geometric_jacobian_zh.md) · [带约束的微分逆运动学](./diff_ik_constraints_zh.md)

这本笔记本让 iiwa 的夹爪在 5 秒里按一个固定的空间速度运动。链路的每一拍都是：读当前关节角，用雅可比伪逆换成关节速度，再积成关节位置，交给 iiwa 的位置接口。

## 总链路

```text
iiwa.position_measured          7 个数，当前关节角 q
        │
        ▼
PseudoInverseController         读 q，算 J_G(q)，再算 v = pinv(J_G) V_desired
        │
        ▼
Integrator(7)                   q_cmd(t) = q(0) + ∫ v dt
        │
        ▼
iiwa.position                   7 个数，期望关节位置
        │
        ▼
IiwaDriver                      位置模式跟踪 q_cmd，手臂在 Meshcat 里动
```

场景来自 `package://manipulation/iiwa_and_wsg.dmd.yaml`。iiwa 用 `IiwaDriver`，模式是 `position_and_torque`，手是 WSG。WSG 用 `SchunkWsgDriver`。`MakeHardwareStation` 把模型和驱动装进一个 `station`，里面的多体植物叫 `plant`。

三条 `Connect` 就是上图的三根线：

```python
builder.Connect(station.GetOutputPort("iiwa.position_measured"), controller.get_input_port())
builder.Connect(controller.get_output_port(), integrator.get_input_port())
builder.Connect(integrator.get_output_port(), station.GetInputPort("iiwa.position"))
```

## 1. 测到的关节角 q

端口名是 `iiwa.position_measured`，长度 7，顺序是 `iiwa_joint_1` 到 `iiwa_joint_7`。这是驱动器报上来的当前位置，不是控制器自己猜的。

控制器声明的输入口也是 7 维，名字写成 `iiwa.position`：

```python
self.DeclareVectorInputPort("iiwa.position", 7)
```

`CalcOutput` 一进来就取出这个向量：

```python
q = self.get_input_port().Eval(context)
self._plant.SetPositions(self._plant_context, self._iiwa, q)
```

这里用的 `self._plant_context` 是控制器自己留的一份植物上下文，只用来做运动学。把它设成测到的 `q` 之后，后面的雅可比才是手臂现在这个姿势的雅可比。仿真器里的那份植物上下文不被这行直接改写。

## 2. 伪逆控制器

输出端口 `iiwa.velocity` 也是 7 维，回调是 `CalcOutput`。这一步把「夹爪想要的空间速度」换成「七个关节该转多快」。

### 雅可比

```python
J_G = self._plant.CalcJacobianSpatialVelocity(
    self._plant_context,
    JacobianWrtVariable.kQDot,
    self._G,          # 夹爪刚体 body 的坐标系
    [0, 0, 0],        # 取这个坐标系的原点
    self._W,          # 在世界系里测量
    self._W,          # 在世界系里表达
)
```

`body` 是 WSG 夹爪的刚体。点 `[0, 0, 0]` 是该刚体坐标系的原点。

算出来的 `J_G` 是 6 行 × 9 列。行是空间速度，写在世界系：

| 行 | 含义 | 单位 |
| --- | --- | --- |
| 0 | 角速度 ωx | rad/s |
| 1 | 角速度 ωy | rad/s |
| 2 | 角速度 ωz | rad/s |
| 3 | 平移速度 vx | m/s |
| 4 | 平移速度 vy | m/s |
| 5 | 平移速度 vz | m/s |

列是对哪个关节速度求导：

| 列 | 关节 |
| --- | --- |
| 0 | `iiwa_joint_1` |
| 1 | `iiwa_joint_2` |
| 2 | `iiwa_joint_3` |
| 3 | `iiwa_joint_4` |
| 4 | `iiwa_joint_5` |
| 5 | `iiwa_joint_6` |
| 6 | `iiwa_joint_7` |
| 7 | 左指滑动关节 |
| 8 | 右指滑动关节 |

手指不参与这条手臂运动，所以立刻丢掉后两列：

```python
J_G = J_G[:, 0:7]   # 变成 6×7
```

丢掉手指之后，关系是：

$$
V^G = J_G(q)\,v,\qquad J_G \in \mathbb{R}^{6\times 7},\qquad v \in \mathbb{R}^{7}
$$

$v$ 是 7 个手臂关节速度。

矩阵不是方阵，不能写普通的逆。列比行多，同一个夹爪速度可以有很多组关节速度实现。

### 想要的夹爪速度

这个例子里目标不随时间变，也不从别的端口读入，写死在 `CalcOutput` 里：

| 下标 | 符号 | 数值 | 单位 | 含义 |
| --- | --- | --- | --- | --- |
| 0 | ωx | 0 | rad/s | 不绕世界 x 转 |
| 1 | ωy | -0.1 | rad/s | 绕世界 y 转 |
| 2 | ωz | 0 | rad/s | 不绕世界 z 转 |
| 3 | vx | 0 | m/s | 不沿世界 x 平移 |
| 4 | vy | -0.05 | m/s | 沿世界 -y 移动 |
| 5 | vz | -0.1 | m/s | 沿世界 -z 移动 |

夹爪一边绕世界 y 轴转，一边往 -y 和 -z 移动。5 秒内大约转 -0.5 rad，平移约 -0.25 m 和 -0.5 m。这只是指令的积分，真机跟踪和雅可比线性化都会有误差。

### 伪逆

```python
v = np.linalg.pinv(J_G).dot(V_G_desired)
output.SetFromVector(v)
```

`pinv` 是 Moore–Penrose 伪逆。对这个 6×7 的矩阵，它在所有能实现 `V_G_desired` 的关节速度里，选长度最短的那一组：

$$
v = J_G^{+}\,V^{G_d}
$$

`q` 每变一次，`J_G` 就重算一次，所以 `v` 也跟着变。目标空间速度不变，关节速度指令却不是常数。

6 行满秩时，这个 `v` 代回 `J_G v` 正好等于 `V_G_desired`。秩不足时，没有任何关节速度能精确实现目标，伪逆改成最小二乘意义下最接近的那一组。整数秩还是 6、但最小奇异值已经靠近 0 时，关节速度也会变得很大。判据在后面「雅可比的可逆性」。

## 3. 积分器

```python
integrator = builder.AddSystem(Integrator(7))
builder.Connect(controller.get_output_port(), integrator.get_input_port())
builder.Connect(integrator.get_output_port(), station.GetInputPort("iiwa.position"))
```

`Integrator(7)` 的输入、输出都是 7 维：

$$
q_{\mathrm{cmd}}(t) = q_{\mathrm{cmd}}(0) + \int_0^t v(\tau)\,d\tau
$$

iiwa 的 `IiwaDriver` 在 `position_and_torque` 模式下，位置口要的是期望关节角，不是关节速度。控制器输出速度，所以必须先积分。

初值设成仿真开始时植物里的 iiwa 关节角：

```python
integrator.set_integral_value(
    integrator.GetMyContextFromRoot(context),
    plant.GetPositions(
        plant.GetMyContextFromRoot(context),
        plant.GetModelInstanceByName("iiwa"),
    ),
)
```

因此 t = 0 时期望位置等于当前姿势，手臂不会在第一帧跳变。之后期望位置沿着伪逆给出的速度往前走。

## 4. 进入 iiwa 位置接口之后

`station` 的输入口 `iiwa.position` 接到积分器的输出。驱动器按这个期望位置做位置控制，Meshcat 里能看到手臂动。

测到的新关节角再从 `iiwa.position_measured` 回到控制器。下一拍用新的 `q` 重算 `J_G` 和 `v`。这是闭环，不是只算一次就开环播放。

仿真时长：

```python
simulator.AdvanceTo(5.0 if running_as_notebook else 0.1)
```

在编辑器或 Colab 里跑 5 秒。Meshcat 先 `StartRecording`，结束后 `PublishRecording`，所以可以回放这 5 秒，而不是只看见最后一帧。

## 不在这条链路里的两路信号

这两路被固定成常数，不经过伪逆：

| 端口 | 固定值 | 作用 |
| --- | --- | --- |
| `iiwa.torque` | 7 个 0 | 不另加关节力矩 |
| `wsg.position` | 0.1 | 夹爪开口保持 0.1 m |

手指关节因此不进 `v`。这也和丢掉 `J_G` 后两列一致。

## 雅可比的可逆性

教材 §3.6.2，例 3.8。上面的 `v = pinv(J_G) V_G_desired` 能不能精确实现任意夹爪空间速度，看 `J_G` 的行秩。

`J_G` 是 6×7。行满秩时，6 行张成全部空间速度：

$$
\operatorname{rank}(J_G) = 6
$$

这时任意 6 维 `V_G_desired` 都有精确解，伪逆挑出的是其中关节速度长度最短的一组。秩小于 6 时，至少有一个方向的夹爪速度无法由任何 `v` 产生。伪逆退回最小二乘，`J_G v` 最接近目标，丢掉的分量补不回来。

秩是整数。关节角是浮点数，还带测量噪声，矩阵很少正好掉秩，但可以靠得很近。靠近时伪逆的元素变大：很小的夹爪速度会要出很大的关节速度。书里把这个叫 blow-up。

连续指标用最小奇异值。奇异值是 `J_G` 沿各个方向的增益，最小的那个 $\sigma_{\min}$ 对应最难产生的空间速度方向。它趋于 0 时，伪逆的范数趋于无穷。`jacobian.ipynb` 里 `PrintJacobian` 打的就是这个数：

```python
np.min(np.linalg.svd(J_G, compute_uv=False))
```

那份笔记本的 `J_G` 还带着两根手指的列，控制器里把这两列丢掉了。手指列不改变夹爪刚体原点的空间速度，最小奇异值看的仍是手臂这 6 行能不能张成夹爪速度。

### 例 3.8：把最小奇异值打到接近 0

拖 `jacobian.ipynb` 的关节滑条，看打印出来的最小奇异值。提示是把胳膊拉直，关节 2 和关节 4 靠近 0。这两个是 iiwa 的肩和肘俯仰。它们接近 0 时大臂和小臂接近一条直线，末端沿“再伸远一点”几乎没有速度，该方向增益掉下去，$\sigma_{\min}$ 跟着掉。

另一条路是用本笔记本的伪逆控制器，发一个把夹爪推向工作空间边界的 `V_G_desired`。臂展用尽时同样是 $\sigma_{\min} \to 0$，关节速度指令急剧变大。末端速度控制在真机上很容易走到这里。

### 运动学奇异

对关心的坐标系（这里是夹爪系 $G$），

$$
\operatorname{rank}\bigl(J(q_{\mathrm{iiwa}})\bigr) < 6
$$

的关节角 $q$ 叫运动学奇异点。奇异点上夹爪丢掉至少一个空间速度方向。奇异点附近秩可能仍是 6，最小奇异值已经很小，末端速度控制一样会要出很大的关节速度。要躲开的是这一带姿势。

iiwa 的运动学工作空间比较窄。基座固定时，让这台大臂伸进水槽这类窄地方，很多时间花在绕开奇异。底座改成移动底盘之后，可以先把基座开近，再弯肘去够，臂不必拉直。底盘多出来的自由度、定位和整机协调是额外的复杂度。

## 和 jacobian.ipynb 的差别

[jacobian.ipynb](../../manipulaton-learning-notes/book/pick/jacobian.ipynb) 用滑条摆姿势，打印 `J_G(q)` 和它的最小奇异值。拖前 6 个关节时矩阵会变；关节 7 和两根手指不改变夹爪刚体原点的这张雅可比。最小奇异值靠近 0 的姿势，就是上一节要躲开的区域。

本笔记本把同一张雅可比用起来：每拍用新的 `q` 算 `J_G`，再解出关节速度，积分后送给机器人。改 `V_G_desired` 的 6 个数，夹爪就换成另一个空间速度。这个速度一直不变，时间再长会把夹爪推向工作空间边界，最小奇异值掉下去，所以只演示 5 秒。
