# 实际调用路径

原版：官方 process_bag.cpp 路由 PointCloud2 / IMU，经 Synchronizer 推进 Pipeline。管线按作者配置进行 IMU 去畸变、体素更新、sampleInformed、图像残差 LM 与原版里程计发布。record_clouds.py 仅订阅公开输出。

固定先验：prepare_inputs.py 对独立 TunnelS 原始量程和冻结地图回波建立批次。FrozenMap 构建作者地图后只读。候选固定诊断使用同一批源点与 M3-R1 姿态库。在线由独立生成的研究 C++ 钩子读取 M2 PRE 和原始扫描。冻结的 actual_scan 在钩子之前确定，调用 tracker.correct(stamp, actual_scan) 时照常使用全点。

```text
26:class FrozenMap {
58:  Sample at(const Eigen::Vector3d& p) const {
84:  std::vector<bool> informed(const Cloud& cloud,const Pose& p) const {
128:  void before(int frame,unsigned long long stamp,const Pose& pose,const Cloud& source,const Cloud& raw,
131:    const auto chosen=map.informed(source,pose);
152:inline int fixed(const fs::path& fixture,const fs::path& assets,const fs::path& out,double pixel){
236:    const auto informed=texture->informed(*source,bank.front());
928:        const auto actual_scan=m1_method=="OFF"?scan:chosen.selected;
948:        if(m3_observation) m3_observation->before(frame,ns,pred,*scan,*raw,
951:        tracker.correct(stamp,actual_scan);
```
