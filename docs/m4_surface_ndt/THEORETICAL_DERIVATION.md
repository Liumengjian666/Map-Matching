# 固定关联模型和导数

令扫描点变换为 (x=Rp+t)，粗叶 (e=x-\mu)。对正则后协方差进行特征分解 (\Sigma=\sum_{j=0}^2\lambda_j n_jn_j^T)。取 (n=n_0,\lambda=\lambda_0)。计算 (Q_t=\sum_{j=1}^2 n_jn_j^T/\lambda_j)，在数值上避免两个接近矩阵相减。由于 (Q=Q_t+nn^T/\lambda)，若 (r_f=n^Te)，则 (d_f=d_c)。(Q_t\succeq0) 且 (d_f=e^TQ_te+r_f^2/\lambda\ge0)。

细体素坐标 (y=Cx+c)，像素 (u=y_0/a,v=y_1/a)，(a=0.05\,\rm m)。四角有效的双线性单元内，(r_f=y_2-h(u,v))，(b=\nabla_xr_f=C^T[-h_u/a,-h_v/a,1]^T)。实际库提供 1 像素中央差分，该式取相同高度值的同单元精确导数。在理想平面和线性像素图两者相符。仿射合成栅格的 float 实现误差约 5.98×10⁻⁸，原先 10⁻¹¹ 的绝对测试不含像素量化。重验用两种差分模板的浮点误差传播上界，保留实际误差且未改定位准入门槛。曲面像素图和跨像素边界时两者不保证相符。固定单元内双线性项可有混合二阶导数。

[
a_x=Q_te+(r_f/\lambda)b,\quad \nabla_xd_f=2a_x.
]

用右局部扰动 (t'=t+R\delta t, R'=R\exp([\delta\theta/5]_\times))，参数为平移与 5 m/rad 归一的转动。同一点的 (J=[R,-R[p]_\times/5])，因此 (\nabla_\xi d_f=2J^Ta_x)。Native 的 Euler 角实现与此局部计量不同，比较分数时无需比较 Euler 与右扰动的分量。

原生累加每个合法叶奖励 (S=A\exp(-kd/2),\ A=-d_1>0,k=d_2>0)，并要求 (0\le k\exp(-kd/2)\le1)。代码路径的最小化目标 (-\sum S) 的梯度为 (\sum kS J^Ta_x)。其 Gauss–Newton 型 PSD 代理

[
H_{\mathrm{PSD}}=\sum kS J^T(Q_t+bb^T/\lambda)J .
]

精确负奖励 Hessian 还含 (kSJ^T(r_f\nabla^2r_f/\lambda)J)、位姿二阶点运动及 (-k^2 S(J^Ta_x)(J^Ta_x)^T)。因此 PSD 只用于局部步长。(U_w^TH_{\rm PSD}U_w) 表示同一尺度下的弱子空间代理信息。原生叶的 (Q) 法向只被替换，整个扫描只提交一次位姿，不能把 DIRECT7 中同一点的多个叶或两个地图当独立观测。目标是条件化伪马氏距离，未履行全局归一化概率密度的条件。

每次评分访问 (O(Nk)) 个叶，(k\le7)，每点至多一次作者图查询及一个替换。每轮 6×6 求解 (O(6^3))，实际常数由试探步和细图查询控制。体素、粗叶、像素掩码和选叶切换是离散的。试探计算真实重关联奖励及共同支撑差额。固定关联求导不推出跨边界连续性或全局极值保证。
