# 只改变一个残差值
局部点 a=T_CW T_WL p，像素索引 u=a_x/0.05，v=a_y/0.05。Off的标量残差 a_z−h(u,v)，Plane为 a_z，两者均用 J0=e₃ᵀ R_CW R_WL[−[p]×,I]。右旋转先于局部平移。J0是固定图表内平面导数，也是把当前高度视为常数的近似导数，不是完整高度函数的精确导数。试探时两臂各自重查合法掩码。Huber尺度0.1米不变，权重随残差而变，未冻结每点数值权重。没有限定两条轨迹采用完全相同的后续关联。

运行链为第64节driver.o中点运动补偿 → 第77节adapter.cpp的align8与sampleInformed → LsqRegistration::computeTransformation → stepLm → linearize → inspect重查单精度终点 → 250点守卫 → 原滤波器至多一次校正。generate.py 生成ls.cpp，第64–67行检查开关，第100行试探、第124行线性化均在合法采样后才选择高度。ID选点仍使用原地图信息，故仅隔离高度在残差内的贡献，不能称为完全移除高度图。

固定调用第一轮按源序保存有效状态、键、连续像素坐标、高度和残差。比较Off与Plane同初值对应身份，核对采样函数一致、r_plane−r_off=h、六维中心差分。GEN脚本的audit块仅用于固定重放。*_audit.csv 中rms_height单位米。固定帧误差来自独立影子终点，不进入递推。正式走航分别从原合法状态开始，不读历史后验或测试参考。评价复用原 measure 的固定参考、IMU间断标记和事件处理，不后验对齐。
