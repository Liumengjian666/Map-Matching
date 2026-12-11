# 高度图配准信息接口

`instrument.py` 从固定作者 Git 对象生成独立的 `ObservedRegistration`。OFF 进入冻结作者 `LsqRegistration` 动态库。ON 在同一公式和原有 TBB 归约中使用作者 `Accumulator::add/merge`，并在含 Jacobian 的分支增加一组固定 6×6 累积和分支计数。A 组为实际输入顺序的偶数源点，B 组为总 H 减 A。已冻结 F 的安全零初始化在两条路径一致。LM 代价试探仍调用原代价分支。

每个有效对应使用残差 `p_C.z - h`，按实际 0.05 m 像素尺度计算高度导数。右扰动顺序为旋转三维在前、平移三维在后，空间 Jacobian 含 `[-R_C_L skew(p_L), R_C_L]`，前乘局部 `[-h_u,-h_v,1]`。真实 Huber 权重为 `min(1, 0.1/abs(r))`，H、b 从作者累积复制。二次阻尼只进入求解线性系统。

`adapt.py` 对继承回放生成如下调用顺序。

1. 冻结地图、原始 IMU 及因果完整状态产生本帧种子。在 ID 首次匹配查询前，`Session::begin` 根据上一帧的状态检查提议资格。
2. 始终调用冻结 BIEVR ID 点数规则，保持 fine/coarse 有序点池。ON 的 `ObservedRegistration::linearize` 记录真实姿态、H、b、扫描尾时标、支撑和外迭代编号。代价试探只记录作者分支结果。
3. 继承匹配终检和一次观测门控，`tracker.correct` 完成后调用 `Session::finish`。以当前首个 H 离线评分，以末次合格 H 提供下一帧提议。开始处理下一帧前，该提议已固定。无参考轨迹输入。
4. `Session::write` 导出 `MATCHER_LINEARIZATIONS.csv.gz` 的原始列。每行保存姿态齐次矩阵、H 及 A 上三角、六维 b、尝试序列和最终提交标记。试探 R 表示 `rho<0`，A 表示有限的接受分支，N 表示作者未显式拒收且 `rho` 非有限。最后的 `pose_is_final` 以实际双精度齐次矩阵相等判定。日志序列化独立计时。

右乘增量 `T' = T (exp(δω_L), δt_L)` 对应同一源原点的世界轴表达。以 5 m/rad 缩放后 `D = diag(R_WLᵀ/5, R_WLᵀ)`，故 `H_W = Dᵀ H D`，`b_W = Dᵀ b`，没有位移×转角的原点平移项。Schur 补处理旋转可辨空间，六维联合谱和三维条件平移谱分别报告。单轴符号任意，角度以绝对内积计算。多维弱空间输出投影，低支撑或不稳方向输出 UNKNOWN。具体资格见 [冻结规则](DIRECTION_ESTIMATION_DEFINITION.md)。

`support_probe.hpp` 仅在单独 audit 回放的六帧运行。用原作者像素函数和独立串行 H、b 累积核对原始日志，再记录 HR、终点及少量扰动支撑。只有这个离线入口可读取严格配对的条件参考位置。

用于核查 ID 和 UKF 等价性的 64 位有序坐标指纹记录实际送入匹配器的点。原作者接口输入预处理后的坐标序列，缺少持久原始包级点 ID。相同点数与有序坐标指纹为实验等价依据，重复坐标的独立原始回波 ID 未验证。
