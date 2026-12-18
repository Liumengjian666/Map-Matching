# 复现与源码映射
分支 research/m4-cross-shield，独立工作树 /home/jian/m4_cross_ws。规划940d6de84，起点86591265f。预注册、桥接、检查本机7ea6f904e、caf54b521、310d3c323，远端d3863e12c、7164c022b、eb5cef081。真实运行使用桥接版本，验证脚本在完整实验前冻结。数据与报告按Git树校验。

依据 [R9理论和实现](../m4_r9/COVARIANCE_SOURCE_AND_MATH.md)、[R8高斯混合目标](../m4_r8/OBJECTIVE_AND_ASSOCIATION_CONTRACT.md)、[完整因果交接与评价](https://github.com/Liumengjian666/Map-Matching/tree/c803e640e1cdcf454513e8ffb4ef50bff501b19b/docs/m4_state_handoff)。未新增作者复现。查重未发现同交接及同图的两臂完整轨迹。原始输入仍在原研究工作区，需按上述归档恢复，保留原依赖路径与二进制。BUILD.sha256含本机运行收据。

adapt.py从原localizer.cpp生成副本。Engine以原601555点构建build8，地图9534个合法父格，H1c替代2145个，7389父与8940子互斥。总体协方差、0.01谱地板及原细分不变。双臂共享597961个合法图点。更新时先由map_from_filter左乘预测到地图轴，Matcher将全源PointXYZI按结构步幅与列主序位姿传入mix9.cpp的align8，点代价−log(0.55+Σα exp(−eᵀQe/2))，父格七邻域，最多35次试探。终点有限、旋转行列式偏差<0.001、支持≥250才可提交。变回滤波坐标后原UKF至多更新一次。禁用额外NDT探针。X为H0c，Y为H1c。selected_fine是旧预采样字段，终点细叶见fine。收据含每臂日志、初态、资源及地图分布。score.py调用历史评价脚本，仅扩展臂名和有效点统计，另按F、H0c执行验收。

在具备原依赖的新空副本 docs/m4_cross 下逐行运行，原有归档不得覆盖。已完成实验只需读取archive。

    mkdir -p ../../run
    sha256sum -c /home/jian/m4_handoff_ws/docs/m4_state_handoff/FROZEN_INPUT_SHA256.txt
    python3 adapt.py
    bash ../../run/compile.sh ukf
    bash run.sh 20
    python3 verify.py 20
    bash run.sh 0
    python3 verify.py 0
    python3 -B score.py
