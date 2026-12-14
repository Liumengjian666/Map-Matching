# 分组等价的范围

生成顺序由 build.sh 固定。复用 ../m4_split/dense.py、attach.py，随后 adapt.py 从 ../m4_split/joint.hpp 生成 run/joint.hpp。evaluate 中所有真实点都走原密集点的图表关联，中心及相邻像素遵循 observedSample，局部高度残差 r=z−h，世界梯度 n=R_CWᵀ(−hu/s,−hv/s,1)。右扰动雅可比为 [(p×Rᵀn)ᵀ,nᵀR]。像素梯度是成熟中心差分近似。仍按原cut分组，只有密集点参与方向统计。无投影，不改 guard 和 solve。保留B的启动索引，T优化期间不用高斯平面查询。

有效源点不重叠，Huber阈值0.1米，w=min(1,0.1/|r|)，零残差取1。H=ΣwJᵀJ、b=ΣwJᵀr、L=ΣHuber(r)。同一预测下逐组相加与全体求和应一致。adapt.py 在全F第一次实际线性化留存完整累积，与独立分组归并及求解器实际整批求和分别比较。verify.py 对两路逐量检验 |Δ|/max(1,基准范数)≤1e−8，矩阵取Frobenius范数，向量取欧氏范数。计数严格相同。该性质不保证非线性试探接受顺序相同。T的joint.csv以普通组解释原coarse列，历史A的有效点是最后线性化支撑，T联合记录为终点重查。二者不能直接当同态对应质量比较。
