# 输入到诊断与定位输出

```mermaid
flowchart LR
  A[真实 LiDAR 和 IMU] --> B[原始输入及冻结预处理]
  B --> C[因果 IMU 预测与完整预处理云]
  C --> D[M2 PRE 读取 DIRECT7 单点矩]
  D --> E[M3 结构查询和固定候选响应]
  E --> F[分类与价值发布]
  C --> G[冻结原生 NDT]
  G --> H[UKF 更新及定位输出]
```

生成代码复用冻结 M2 的 causal.cpp、M1 单点矩、r2::Matcher 和 Tracker 对象。build.py 只在独立构建目录增加钩子。源云先由 downsample 计算实际 10 cm 输入。M2::Observation::before 产生单点矩和 PRE 结果，写出时传给 M3。不执行第二次源点信息矩阵查询。C++ 结构函数与最完整的线程声称以实际调用位置为准。

数据依赖由本模块的函数及生成文件行号给出。compare 中 `actual_scan` 在 M3 前确定。M3 无此变量的引用，不能原位修改传给 Tracker 的输入。日志与图形分支完成后继续调用继承 UKF 更新，冻结迭代和 map update 路径。ROS 发布时以当前估计位姿把传感器空间结构点显示于 map 坐标。分类本身以预测锚点计算。

```text
346:      const auto raw=load(dir/scan_file);
348:      const auto scan=downsample(raw);
926:        const auto actual_scan=m1_method=="OFF"?scan:chosen.selected;
929:          m2_observation->before(frame,ns,pred,*ndt,scan,chosen.retained,actual_scan->size()!=scan->size());
946:        if(m3_observation) m3_observation->before(frame,ns,pred,*scan,*raw,
949:        tracker.correct(stamp,actual_scan);
21:  Result latest_pre;
61:    if(std::string_view(stage)=="PRE") latest_pre=result;
102:      donated=map.moments(*cloud,prediction);
11:  std::vector<Response> response(const Cloud& source,const Pose& pose) const {
45:  std::vector<Patch> query(const Cloud& source,const Pose& pose) const {
102:inline Evaluation evaluate(const Cloud& source,const Pose& seed,const std::vector<Pose>& bank,
186:  void before(int frame,unsigned long long ns,const Pose& pose,const Cloud& cloud,const Cloud& raw,
201:inline int fixed(const fs::path& fixture,const fs::path& out) {
36:    def published(self):
95:                    publisher.publish(point_cloud2.create_cloud_xyz32(entry.header,predicted))
```
