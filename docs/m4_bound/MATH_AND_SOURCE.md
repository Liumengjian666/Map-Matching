# 核对位置
继承[原方向、分工及导数](../m4_keep/MATH_AND_SOURCE.md)。adapt.py 生成 run/observed_optimizer.cpp。79、201行附近分别处理线性化和试探；有效粗点用同叶法向残差、右扰动导数及作者Huber。无支撑时直接向误差和加0.005平方米，不调用 add，不增加有效数和导数。每个点独占 current 与 trial 两个槽，负数标失效。细层动态查询照旧。

bound.hpp Trial::add 累计共同点下降、失效损失增量及恢复收益，分母按初始集合固定。decision 与 keep.hpp allow 在 stepLm 第335行附近检查，下降比较仅在本次同组内进行。拒绝不改位姿；沿用原小步停止，停止不保证接受。第46行额外按实际终点重评，finish 检查支撑、有限性及净下降。旧 effective 沿用末次线性化数，end.csv 单列粗点终点支撑。TRIALS.csv 中 fine 是总下降扣除粗层变化的余量，含动态细对应变化，不是独立测量。正负号及归因见理论备忘。全程不将参考反馈给前端。
