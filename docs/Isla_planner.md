# IsIa Planner —— 基于样条优化的云台轨迹规划器

![IsIa](imgs/IsIa.jpg)

## 声明

本技术文档部分内容并不眼睛，他们来自笔者查询到的一些资料、工程经验和个人理解，部分内容（特别是背景）无直接参考文献或证据。最终是否真的是这样需要根据实际情况或查找参考文献进行验证。欢迎阅读到文档的同学前来指正。

本文按照笔者编写，GPT修改，笔者审核并修改的逻辑完成。

## 一、 简介

本部分的样条参数化思想来自浙大高飞课题组《[Geometrically Constrained Trajectory Optimization for Multicopters](https://arxiv.org/abs/2103.00190)》，采用三次最小加速度样条，对应 MINCO 的二阶积分器情形（$s=2$）。通过开源库 [SplineTrajectory](https://github.com/Bziyue/SplineTrajectory) 构建样条，在固定时间网格和二次代价下，使用 QR 分解直接求解线性最小二乘问题。固定配置下可以预计算设计矩阵并缓存分解，减少每轮计算开销；与其他规划方法的速度比较仍需在统一条件下实测。

## 二、 背景

2025赛季，同济大学SuperPower首次提出了使用MPC轨迹规划方案，该方案在RM自瞄领域引起了巨大的关注。然而，由于同济方案采用模型前推后推测量构建目标轨迹，要求预测模型支持时间为负，即要求预测模型无输入，该方案将导致引入加速度先验困难。由于MPC为离散优化，依赖相对较小的时间步长，较长时间的预测将导致计算开销指数级增加，不利于实时性快速运算。考虑到规划与控制解耦、不等式约束参数整定困难、RM自瞄场景中不存在显式的不可行区域，即认为云台可以任意旋转，不存在移动障碍物（当然pitch确实有约束，但此时规划打击已意义不大，PS：都是机械问题），我们仅需要等式约束便可以满足平滑轨迹的需求（惩罚权重也比较容易调参）。鉴于样条具有连续性，在特定设计下具有C2光滑性的特点，因此可以仅优化少量控制点便可达到目的。本规划器采用浙江大学FAST LAB：MINCO样条作为目标样条，并非迭代的直接求解QR问题得到控制点参数，以最大程度降低计算量（这里并非论文中的优化思路，只是采用了同款样条）。由于笔者研究方向于此无关，这里采用SplineTrajectory库提供的快速样条构建，并未对MINCO数学细节进行深究。

## 三、 方法

### 3.1 问题描述

取得目标机器人的状态估计后，可以结合弹速、算法运算时间及其他延迟进行目标预测，并通过弹道补偿构造云台角度参考轨迹。换板可能使参考角度发生跳变，因此需要在跟踪误差与运动平滑性之间折中。

定义双轴位置为角度向量，单位为 rad：

$$
\mathbf p(\tau)=
\begin{bmatrix}
\psi(\tau)\\
\theta(\tau)
\end{bmatrix}\in\mathbb R^2,
\qquad
\mathbf v=\dot{\mathbf p},\qquad
\mathbf a=\ddot{\mathbf p}.
$$

其中 $\psi$、$\theta$ 分别为 Yaw、Pitch。云台模型采用双积分器，以角加速度为输入，暂不考虑电机力矩、惯量和摩擦；本文的优化问题也暂不施加角度或加速度不等式约束。

通过时序补偿，将本轮轨迹的绝对时间原点 $t_0$ 对齐预期执行时刻。为与控制部分解耦，规划器采用理想轨迹跟踪假设，即假设控制端可以完美跟踪输出轨迹，这并不意味真实云台能瞬间到达任意位置和速度。参考 [Trajectory Stitching](https://www.chuxin911.com/apollo_trajectory_stitcher_intro_20210926/) 的衔接思路，需要保存上一轮完整轨迹及其绝对起始时刻 $t_{\mathrm{old}}$，并在本轮执行时刻查询旧轨迹：

$$
\Delta=t_0-t_{\mathrm{old}},\qquad
\mathbf p_0=\mathbf p_{\mathrm{old}}(\Delta),\qquad
\mathbf v_0=\dot{\mathbf p}_{\mathrm{old}}(\Delta).
$$

这里旧轨迹使用相对于 $t_{\mathrm{old}}$ 的局部时间。$\mathbf p_0,\mathbf v_0$ 是旧轨迹推进到本轮起始时刻的状态，不是上一轮起始时刻的状态；上述查询要求旧轨迹覆盖该时刻（正常情况下，通过合理设置参数容易满足），其中，初始状态需要特殊指定。

每轮从 $t_0$ 重新建立固定相对时间网格：共 $N$ 段，每段时长 $h$，总预测时域 $H=Nh$。即使规划更新间隔 $\Delta$ 变化，新轨迹第一段仍为 $h$，而不是 $\Delta$。预测时域应覆盖正常更新间隔和相关延迟，并保留足够的前瞻时间；时间覆盖本身不构成跟踪效果或闭环稳定性的保证。发送给底层控制器的是相应执行时刻的角度、 角速度等参考，不应混同于规划模型中的加速度输入。

令 $\tau\in[0,H]$ 为本轮局部时间，$\mathbf p_{\mathrm{ref}}(t_0+\tau)$ 为绝对时间上的双轴参考位置，可构建如下优化问题：

$$
\begin{aligned}
\min_{\{\mathbf c_{i,k}\}}\quad &
\int_0^H
\left[
w_p\left\|\mathbf p(\tau)-\mathbf p_{\mathrm{ref}}(t_0+\tau)\right\|_2^2
+
w_a\left\|\ddot{\mathbf p}(\tau)\right\|_2^2
\right]\,d\tau
\\[2mm]
\mathrm{s.t.}\quad &
\mathbf p_1(0)=\mathbf p_0,
\\
&\dot{\mathbf p}_1(0)=\mathbf v_0,
\\
&\mathbf p_i(T_i)=\mathbf p_{i+1}(0),
\\
&\dot{\mathbf p}_i(T_i)=\dot{\mathbf p}_{i+1}(0),
\\
&\ddot{\mathbf p}_i(T_i)=\ddot{\mathbf p}_{i+1}(0),
\qquad i=1,\ldots,N-1.
\end{aligned}
$$

其中 $w_p>0$、$w_a>0$ 分别为位置误差和加速度的标量权重，范数平方包含两个轴的平方和。设每段 MINCO 样条描述如下，其中每段采用局部时间 $s$：

$$
\mathbf p_i(s)=\sum_{k=0}^{3}\mathbf c_{i,k}s^k,
\qquad s\in[0,T_i],\qquad \mathbf c_{i,k}\in\mathbb R^2.
$$

令 $\tau_i=\sum_{\ell=1}^{i}T_\ell$、$\tau_0=0$，则整条曲线在第 $i$ 段满足 $\mathbf p(\tau)=\mathbf p_i(\tau-\tau_{i-1})$。本方案中 $T_i=h$，起点状态固定，末端位置和速度自由。同优化轮次内要求加速度连续，但跨轮衔接只固定位置、速度，不保证加速度连续。

### 3.2 MINCO 样条曲线定义与操作

三次最小加速度样条可表示为：

$$
\mathbf p(\tau)=\operatorname{MINCO}
\left(\tau;\mathbf q_0,\ldots,\mathbf q_N,
\mathbf v_0,\mathbf v_N,T_1,\ldots,T_N\right).
$$

$\mathbf q_i$ 是曲线经过的插值路标节点位置；输入包括所有节点位置、两端速度和各段时长。内部节点速度、加速度以及多项式系数由样条构造确定。给定这些参数后，MINCO 生成满足边界、插值条件的最小加速度平方积分曲线；外层跟踪优化则负责选择节点位置和末端速度。

使用 SplineTrajectory 库可在同一条样条上获取位置及其解析导数。以下示例使用双轴样条，并将样条时间原点设为零：

```cpp
using Spline = SplineTrajectory::CubicSplineND<2>;

// durations：N 个段时长；points：(N+1)×2 节点位置矩阵。
// boundary：两端角速度；sample_time：本轮局部采样时间。
Spline spline(durations, points, 0.0, boundary);

// 使用前应通过 spline.isValid() 检查构造结果。
auto values = spline.polynomial().evaluateDerivatives<2>(sample_time);
// 一次计算 0、1、2 阶导数，每项均为 [Yaw, Pitch] 二维向量。
Eigen::Vector2d position     = values[0];
Eigen::Vector2d velocity     = values[1];
Eigen::Vector2d acceleration = values[2];
```

接下来定义问题涉及到的参数：

$$
\mathbf X_0=
\begin{bmatrix}
\mathbf p_0^\top\\
\mathbf v_0^\top
\end{bmatrix}\in\mathbb R^{2\times2},
\qquad
\mathbf Z=
\begin{bmatrix}
\mathbf q_1^\top\\
\vdots\\
\mathbf q_N^\top\\
\mathbf v_N^\top
\end{bmatrix}\in\mathbb R^{(N+1)\times2},
\qquad
\mathbf T=
\begin{bmatrix}
T_1\\ \vdots\\ T_N
\end{bmatrix}=h\mathbf 1.
$$

其中 $\mathbf X_0$ 为固定起点状态矩阵，$\mathbf Z$ 为待优化参数矩阵，包含未来节点位置和末端速度；$\mathbf T$ 为固定段时长向量，本规划器设计为定值。简记样条位置查询为：

$$
\mathbf p(\tau)=\mathbf S(\tau;\mathbf X_0,\mathbf Z,\mathbf T)\in\mathbb R^2.
$$

$\mathbf S$  的输出是位置；速度和加速度分别为其对局部时间 $\tau$ 的一阶、二阶导数。

### 3.3 MINCO 样条参数优化

通过上述三次样条参数化，可以自动满足本问题的起点边界和段间位置、速度、加速度连续性等式。固定 $\mathbf X_0$、$\mathbf T$ 后，只需优化 $\mathbf Z$。这不意味着任意附加等式约束都能自动消除。

#### 3.3.1 代价离散化

将每两个相邻路点之间长度为 $h$ 的时间区间内插入 $K$ 个采样点，并将全部 $N+1$ 个路点也纳入代价采样。这里 $K$ 对应配置中的 `sample_num`，仅表示每段内部的采样点数，不包括两端路点；内部公共路点只计一次。每段因此被划分为 $K+1$ 个等长子区间。总预测时长 $H$、采样间隔 $\delta$、总代价采样点数 $M$ 和局部采样时刻 $\tau_j$ 定义为：

$$
H=Nh,\qquad \delta=\frac{h}{K+1},\qquad
M=NK+(N+1)=N(K+1)+1,
$$

$$
\tau_j=j\delta,\qquad j=0,\ldots,M-1.
$$

因此 $\tau_0=0$、$\tau_{M-1}=H$，第 $i$ 个路点对应采样下标 $j=i(K+1)$。在固定 $h$ 下，增加 $K$ 会减小采样间隔、增加代价评价点数，但不会增加待优化的样条节点数。例如，5 个路点形成 4 段，每段内部插入 10 个点，则共有 $4\times10+5=45$ 个采样点。

当前采用包含全部路点和内部采样点的等权离散采样代价，各点统一乘采样间隔 $\delta$：

$$
\boxed{
\min_{\mathbf Z}
\sum_{j=0}^{M-1}\delta
\left[
w_p\left\|
\mathbf S(\tau_j;\mathbf X_0,\mathbf Z,\mathbf T)
-\mathbf p_{\mathrm{ref}}(t_0+\tau_j)
\right\|_2^2
+
w_a\left\|
\frac{\partial^2\mathbf S}{\partial\tau^2}
(\tau_j;\mathbf X_0,\mathbf Z,\mathbf T)
\right\|_2^2
\right]
}
$$

其中 $\delta$ 是相邻采样点之间的时间间隔，第一项为位置跟踪误差代价，第二项为加速度代价。所有采样点（包括首尾点）均使用相同权重，不对端点施加半权重；该定义是对连续目标的等权采样近似，不采用中点或梯形积分规则。固定配置下，统一因子 $\delta$ 只缩放总代价，不改变最优解；保留它便于表述时间尺度。

#### 3.3.2 从样条参数到采样状态的线性映射

样条对时间是分段三次多项式，但在各段时间固定后，对节点位置和两端速度是线性的。将完整输入按行排列为：

$$
\mathbf U=
\begin{bmatrix}
\mathbf X_0\\
\mathbf Z
\end{bmatrix}
=
\begin{bmatrix}
\mathbf p_0^\top\\
\mathbf v_0^\top\\
\mathbf q_1^\top\\
\vdots\\
\mathbf q_N^\top\\
\mathbf v_N^\top
\end{bmatrix}
\in\mathbb R^{(N+3)\times2}.
$$

上述参数到每段样条边界状态的线性关系，可由以下完整条件联立确定：

$$
\begin{aligned}
\mathbf q_{\mathrm{start}}^0 &= \mathbf p_0,\\
\mathbf v_{\mathrm{start}}^0 &= \mathbf v_0,\\
\mathbf q_{\mathrm{end}}^i &= \mathbf q_{i+1},
&& i=0,\ldots,N-1,\\
\mathbf q_{\mathrm{start}}^i &= \mathbf q_{\mathrm{end}}^{i-1}=\mathbf q_i,
&& i=1,\ldots,N-1,\\
\mathbf v_{\mathrm{start}}^i &= \mathbf v_{\mathrm{end}}^{i-1},
&& i=1,\ldots,N-1,\\
\mathbf a_{\mathrm{start}}^i &= \mathbf a_{\mathrm{end}}^{i-1},
&& i=1,\ldots,N-1,\\
\mathbf v_{\mathrm{end}}^{N-1} &= \mathbf v_N.
\end{aligned}
$$

这里上标 $i=0,\ldots,N-1$ 表示段编号，$\mathbf q_{\mathrm{start/end}}^i$、$\mathbf v_{\mathrm{start/end}}^i$、$\mathbf a_{\mathrm{start/end}}^i$ 分别是该段三次多项式及其一阶、二阶导数在两端的值，对应前文的 $\mathbf p_{i+1}$。各段时长固定且为正时，联立上述条件可唯一确定样条。

参考 MINCO 原论文，可以得到如下线性关系：

论文第 IV-C 节式 (53) 将所有段的多项式系数联立写为：

$$
Mc=b.
$$

第 IV-D 节式 (57) 进一步明确其参数依赖关系：

$$
M(T)c(q,T)=b(q).
$$

这里保留论文原符号：$M(T)$ 是由各段时长及插值、边界和连续性条件构造的系数矩阵，$c$ 是全部多项式系数，$q$ 是内部路点位置。论文的矩阵 $M(T)$ 与本文表示采样点数的标量 $M$ 不是同一个量。论文式 (55) 给出的右端项 $b$ 由指定的边界条件和路点条件线性排列而成；写作 $b(q)$ 时省略了固定的起终点边界参数。

论文定理 2 保证，在各段时长为正并施加相应完整条件时，系数方程具有唯一解。因此固定 $T$ 后：

$$
c(q,T)=M(T)^{-1}b(q).
$$

此时 $M(T)^{-1}$ 是固定线性算子，而 $b$ 对全部路点位置和两端边界状态线性，所以多项式系数也对这些输入线性。如果起终点边界固定、仅考察内部路点 $q$，该关系严格说是仿射的。

因此，在各段时长和采样时刻固定的情况下，全轨迹采样点输出与其完整路点参数输入呈线性关系。当前代价只使用位置和加速度，将这两类输出按采样时刻依次排列，其方程列写如下：

$$
\underbrace{
\begin{bmatrix}
\mathbf p(\tau_0)^\top\\
\mathbf a(\tau_0)^\top\\
\vdots\\
\mathbf p(\tau_{M-1})^\top\\
\mathbf a(\tau_{M-1})^\top
\end{bmatrix}
}_{Y_{\mathrm{raw}}\in\mathbb R^{2M\times2}}
=
\underbrace{
\begin{bmatrix}
f_{p,0,0}&f_{p,0,1}&\cdots&f_{p,0,N+2}\\
f_{a,0,0}&f_{a,0,1}&\cdots&f_{a,0,N+2}\\
\vdots&\vdots&\ddots&\vdots\\
f_{p,M-1,0}&f_{p,M-1,1}&\cdots&f_{p,M-1,N+2}\\
f_{a,M-1,0}&f_{a,M-1,1}&\cdots&f_{a,M-1,N+2}
\end{bmatrix}
}_{F_{\mathrm{raw}}\in\mathbb R^{2M\times(N+3)}}
\underbrace{
\begin{bmatrix}
\mathbf p_0^\top\\
\mathbf v_0^\top\\
\mathbf q_1^\top\\
\vdots\\
\mathbf q_N^\top\\
\mathbf v_N^\top
\end{bmatrix}
}_{\mathbf U\in\mathbb R^{(N+3)\times2}}.
$$

其中关系矩阵 $F_{\mathrm{raw}}$ 由固定的段时长、样条边界与连续性条件以及采样时刻共同确定，不依赖本轮具体的节点角度、边界速度或目标参考。$f_{p,j,\ell}$、$f_{a,j,\ell}$ 分别表示第 $\ell$ 个输入参数对第 $j$ 个采样时刻位置、加速度的线性影响系数。矩阵的前两列对应起点位置和速度，之后 $N$ 列对应未来节点位置，最后一列对应末端速度。下标 $\mathrm{raw}$ 表示尚未乘代价权重；两个输出列分别对应 Yaw 和 Pitch。

该关系矩阵可以通过样条库的单位输入构造：对于单轴完整参数向量，依次将第 $\ell$ 个参数设为 1、其余参数设为 0，在相同段时长下生成样条，并查询全部采样时刻的位置和加速度。所得向量就是 $F_{\mathrm{raw}}$ 的第 $\ell$ 列，即：

$$
F_{\mathrm{raw}}e_\ell=
\begin{bmatrix}
p^{[\ell]}(\tau_0)\\
a^{[\ell]}(\tau_0)\\
\vdots\\
p^{[\ell]}(\tau_{M-1})\\
a^{[\ell]}(\tau_{M-1})
\end{bmatrix},
\qquad \ell=0,\ldots,N+2.
$$

$e_\ell$ 是第 $\ell$ 个分量为 1 的标准基向量，上标 $[\ell]$ 表示该单位输入对应的样条响应。依次计算 $N+3$ 次便得到全部列。

也可以将参数 $Z$ 与初始条件 $X_0$ 分开，上述方程可等价列写为：

$$
F_{\mathrm{raw}}=
\begin{bmatrix}B_{\mathrm{raw}}&A_{\mathrm{raw}}\end{bmatrix},
\qquad
Y_{\mathrm{raw}}=B_{\mathrm{raw}}\mathbf X_0+A_{\mathrm{raw}}\mathbf Z.
$$

其中 $B_{\mathrm{raw}}\in\mathbb R^{2M\times2}$，$A_{\mathrm{raw}}\in\mathbb R^{2M\times(N+1)}$。这说明固定 $\mathbf X_0$ 后，采样输出对 $\mathbf Z$ 为仿射关系。下一节在这些行上加入代价权重，构造最小二乘问题。

#### 3.3.3 构造加权设计矩阵与参考矩阵

上述我们只能得到参数与采样输出之间的线性映射关系，为解最小二乘问题，我们需要得到参数与代价之间的映射关系。

最小二乘的代价是残差的平方和，因此首先对采样输出与参考求差，再对残差加权。定义尚未加权的参考矩阵：

$$
Y_{\mathrm{ref,raw}}=
\begin{bmatrix}
\mathbf p_{\mathrm{ref}}(t_0+\tau_0)^\top\\
0_{1\times2}\\
\vdots\\
\mathbf p_{\mathrm{ref}}(t_0+\tau_{M-1})^\top\\
0_{1\times2}
\end{bmatrix}\in\mathbb R^{2M\times2}.
$$

位置行的参考为目标角度，加速度行的参考为零。因此原始残差为：

$$
\begin{aligned}
E_{\mathrm{raw}}
&=Y_{\mathrm{raw}}-Y_{\mathrm{ref,raw}}\\
&=A_{\mathrm{raw}}\mathbf Z+B_{\mathrm{raw}}\mathbf X_0-Y_{\mathrm{ref,raw}}.
\end{aligned}
$$

为使残差平方和等于前面的离散代价，定义平方根权重矩阵：

$$
\Lambda=
\operatorname{diag}\left(
\sqrt{w_p\delta},\sqrt{w_a\delta},\ldots,
\sqrt{w_p\delta},\sqrt{w_a\delta}
\right)\in\mathbb R^{2M\times2M}.
$$

加权残差及最小二乘代价分别为：

$$
E_w=\Lambda E_{\mathrm{raw}},\qquad
J_h(\mathbf Z)=\|E_w\|_F^2
=\left\|\Lambda\left(
A_{\mathrm{raw}}\mathbf Z+B_{\mathrm{raw}}\mathbf X_0-Y_{\mathrm{ref,raw}}
\right)\right\|_F^2.
$$

其中 Frobenius 范数平方是矩阵所有元素的平方和，同时包含两轴、全部采样点的位置误差和加速度代价。权重取平方根，是因为残差平方后应得到 $w_p\delta$、$w_a\delta$，而不是它们的平方。

利用矩阵乘法的分配律，将加权残差展开：

$$
\begin{aligned}
E_w
&=\Lambda A_{\mathrm{raw}}\mathbf Z
+\Lambda B_{\mathrm{raw}}\mathbf X_0
-\Lambda Y_{\mathrm{ref,raw}}\\
&=A\mathbf Z+B\mathbf X_0-Y_{\mathrm{ref}}.
\end{aligned}
$$

其中 $A=\Lambda A_{\mathrm{raw}}$、$B=\Lambda B_{\mathrm{raw}}$ 为加权后的参数映射矩阵和固定边界映射矩阵，$Y_{\mathrm{ref}}=\Lambda Y_{\mathrm{ref,raw}}$ 为加权参考矩阵。

因此，先求残差再加权，等价于对采样映射和参考同时加权后再求差。沿用上一节的系数，两个矩阵直接展开为：

$$
A=
\begin{bmatrix}
\sqrt{w_p\delta}\,f_{p,0,2}&\cdots&\sqrt{w_p\delta}\,f_{p,0,N+1}&\sqrt{w_p\delta}\,f_{p,0,N+2}\\
\sqrt{w_a\delta}\,f_{a,0,2}&\cdots&\sqrt{w_a\delta}\,f_{a,0,N+1}&\sqrt{w_a\delta}\,f_{a,0,N+2}\\
\vdots&\ddots&\vdots&\vdots\\
\sqrt{w_p\delta}\,f_{p,M-1,2}&\cdots&\sqrt{w_p\delta}\,f_{p,M-1,N+1}&\sqrt{w_p\delta}\,f_{p,M-1,N+2}\\
\sqrt{w_a\delta}\,f_{a,M-1,2}&\cdots&\sqrt{w_a\delta}\,f_{a,M-1,N+1}&\sqrt{w_a\delta}\,f_{a,M-1,N+2}
\end{bmatrix}
\in\mathbb R^{2M\times(N+1)}.
$$

$$
B=
\begin{bmatrix}
\sqrt{w_p\delta}\,f_{p,0,0}&\sqrt{w_p\delta}\,f_{p,0,1}\\
\sqrt{w_a\delta}\,f_{a,0,0}&\sqrt{w_a\delta}\,f_{a,0,1}\\
\vdots&\vdots\\
\sqrt{w_p\delta}\,f_{p,M-1,0}&\sqrt{w_p\delta}\,f_{p,M-1,1}\\
\sqrt{w_a\delta}\,f_{a,M-1,0}&\sqrt{w_a\delta}\,f_{a,M-1,1}
\end{bmatrix}
\in\mathbb R^{2M\times2}.
$$

相应的参考也必须乘相同的平方根权重，得到：

$$
Y_{\mathrm{ref}}=
\begin{bmatrix}
\sqrt{w_p\delta}\,\mathbf p_{\mathrm{ref}}(t_0+\tau_0)^\top\\
0_{1\times2}\\
\vdots\\
\sqrt{w_p\delta}\,\mathbf p_{\mathrm{ref}}(t_0+\tau_{M-1})^\top\\
0_{1\times2}
\end{bmatrix}\in\mathbb R^{2M\times2}.
$$

由此加权残差为 $E_w=A\mathbf Z+B\mathbf X_0-Y_{\mathrm{ref}}$。固定起点后，将已知项合并为 $D=Y_{\mathrm{ref}}-B\mathbf X_0$，原来的离散代价严格等于：

$$
J_h(\mathbf Z)=\|A\mathbf Z+B\mathbf X_0-Y_{\mathrm{ref}}\|_F^2
=\|A\mathbf Z-D\|_F^2.
$$

因此得到无剩余显式约束的线性最小二乘问题：

$$
\min_{\mathbf Z\in\mathbb R^{(N+1)\times2}}\|A\mathbf Z-D\|_F^2.
$$

当前情况下，$A$、$B$ 可预先计算，每轮只更新起点状态和参考。

#### 3.3.4 QR 分解与最优解

当 $A$ 满列秩时，采用薄 QR 分解：

$$
A=QR,\qquad Q^\top Q=I,
\qquad Q\in\mathbb R^{2M\times(N+1)},
\quad R\in\mathbb R^{(N+1)\times(N+1)}.
$$

由正交分解可得：

$$
\|A\mathbf Z-D\|_F^2
=
\|R\mathbf Z-Q^\top D\|_F^2
+
\|(I-QQ^\top)D\|_F^2.
$$

第二项与 $\mathbf Z$ 无关，所以最优解通过上三角方程得到：

$$
\boxed{R\mathbf Z^*=Q^\top D.}
$$

实际使用带列主元的 QR 分解提高数值稳健性。此时 $AP=QR$，先求 $RW=Q^\top D$，再恢复 $\mathbf Z^*=PW$；Eigen 会在 `solve()` 中自动处理置换，不需自行求逆。应在初始化时检查矩阵秩；若采样不足或配置退化导致不满列秩，不能声称存在唯一解。

```cpp
// 初始化：A、B 由固定段时间、采样规则和权重构造。
Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr;
qr.compute(A);
if (qr.rank() != A.cols()) {
    throw std::runtime_error("Rank-deficient spline design matrix");
}

// 每轮：X0 为旧规划在新起始时刻的状态，Y_ref 为本轮参考。
Eigen::MatrixXd D = Y_ref - B * X0;
Eigen::MatrixXd Z = qr.solve(D);

// 代价无需单独回调，它已经编码在加权残差中。
Eigen::MatrixXd residual = A * Z - D;
double cost = residual.squaredNorm();
double optimality_residual = (A.transpose() * residual).norm();
```

`cost` 是采样目标值；最优性残差反映 $A^\top(A\mathbf Z-D)=0$ 的满足程度，不表示跟踪误差为零。此求解是直接最小二乘，不需要初始猜测或 L-BFGS 迭代。

#### 3.3.5 每轮更新与缓存

初始化时确定段数 $N$、段时长 $h$、采样步长 $\delta$ 和权重 $w_p,w_a$，构造 $A,B$ 并缓存 QR 分解。每轮执行：

1. 确定本轮执行起始时刻 $t_0$，从上一轮规划轨迹查询该时刻的位置和速度，组成固定边界 $\mathbf X_0$。首次使用预设起点状态，不引入云台测量反馈。
2. 在绝对时刻 $t_0+\tau_j$ 查询目标角度参考，构造 $Y_{\mathrm{ref}}$。
3. 更新 $D=Y_{\mathrm{ref}}-B\mathbf X_0$，通过已缓存的 QR 分解求出 $\mathbf Z^*$。
4. 将 $\mathbf Z^*$ 的前 $N$ 行作为未来节点位置，最后一行作为末端速度，结合固定起点与段时长调用样条库，生成本轮轨迹供后续执行和衔接。

例如 $N=12$、$h=0.04\,\mathrm{s}$、每段内部采样数 $K=3$ 时，$\delta=h/(K+1)=0.01\,\mathrm{s}$、$H=0.48\,\mathrm{s}$、$M=N(K+1)+1=49$，矩阵尺寸为：

$$
A\in\mathbb R^{98\times13},\qquad
B\in\mathbb R^{98\times2},\qquad
D\in\mathbb R^{98\times2},\qquad
\mathbf Z^*\in\mathbb R^{13\times2}.
$$

固定配置下，更新间隔变化只影响旧轨迹查询、起点状态及目标参考，不改变新轨迹的相对时间网格，因此不必重新分解。如果修改段时长、采样时刻、权重或自由变量布局，则需重新构造相应矩阵并分解。

所得结果是当前样条空间与离散代价下的最小二乘最优解，不等于任意连续轨迹空间内的最优解。可通过减小 $\delta$ 检查离散采样近似是否充分，尤其关注参考换板跳变附近；若自适应改变采样网格，原有矩阵缓存也需相应更新。

## 四、实验

目前还没有
