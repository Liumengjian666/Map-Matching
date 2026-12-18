# 复现与源码对应

独立工作树 /home/jian/m4_tangent_ws，分支 research/m4-tangent-shield。规划b8f404202，起点0dc99afe1。预注册、实现、核验、数据本机ddef7a09d、58d79585d、b5e06c2ab、f9f34d7c2，远端64e61915a、65f674c37、2740790be、28a36e61b。以远端文件树为准。复用[完整交接与评价](https://github.com/Liumengjian666/Map-Matching/tree/c803e640e1cdcf454513e8ffb4ef50bff501b19b/docs/m4_state_handoff)及[已核查的BIEVR-LIO原文附录](https://arxiv.org/html/2604.14421v2)。[作者冻结源码](https://github.com/ethz-asl/BIEVR-LIO/blob/ccb78282786c3e191e7bb8a8069f751b42ef759e/BIEVR/src/ls_optimizer.cpp#L54-L132)，BSD-3-Clause。沿用历史作者机制适配。原文与实现对照未重新复现作者里程计。

原localizer.cpp第316–341行按实际预测经sampleInformed选择粗细点，再给LsqRegistration。adapt.py仅在副本传入RegistrationConfig，将img_jacobian按环境开关设置。原上游105行I_Jac在关闭时缺少显式初始化；实际F历史安装库对应本地已修正源码，在分支前清零。两臂使用同一历史库，见BUILD.sha256。作者头文件ls_optimizer.h第64行起按有效像素掩码归一插值，邻域中心差分，缺少梯度邻域的分量为零。ls_optimizer.cpp第54–132行计算变换后局部图表点(x,y,z)，像素尺寸s，残差 r=z−h(x/s,y/s)。右扰动位置导数为 P=R_CL[−[p]×,I]，开启 J=P第三行−(D_u h,D_v h)P前两行/s，关闭只保留P第三行。Huber核、重关联与LM试探代价不变。有效数指最后一次雅可比线性化，不能当最终接受位姿重查数。首帧只读复核按相同最近体素回退及掩码重算。delta_norm只检验非零，混合单位范数不用作信息评分。

在具备历史依赖的新空副本 docs/m4_tangent 下逐行执行。只读已完成成果直接使用archive。勿覆盖原目录。verify要求相同历史构建环境。

    mkdir -p ../../run
    sha256sum -c /home/jian/m4_handoff_ws/docs/m4_state_handoff/FROZEN_INPUT_SHA256.txt
    python3 adapt.py
    bash ../../run/compile.sh ukf
    bash run.sh on
    bash run.sh off
    python3 verify.py
    bash run.sh full
    python3 -B score.py

full目录中的F.csv使用原F接口名称，实际关闭，归档明确命名Off.csv.gz。score.py仅在离线评估时引入参考，保留原表和三组历史回算检查。receipts.tar.gz含两次20帧检查、初始点编号与残差、共同状态、完整运行资源和收据。完整轨迹与反馈均有纳秒时标。
