# tcp_wrench_estimator

独立 ROS 2 观测节点。按需运行，不写控制指令。

```bash
colcon build --packages-select tcp_wrench_estimator
source install/local_setup.bash
ros2 run tcp_wrench_estimator tcp_wrench_estimator
```

- 输出 `/zephyr_arm/tcp_wrench`，类型 `geometry_msgs/msg/WrenchStamped`，沿用 `/joint_states` 采样时间。参考点和坐标轴均为 `omni_picker_tcp`，表示工具对外界施加的等效力（N）与力矩（N·m）。200 Hz 关节反馈下约 50 Hz 发布。
- 启动时读取 `/robot_description` 与 `/zephyr_arm_position_adapter` 的关节顺序和重力标定，配置变化后需重启本节点。非臂关节取模型中性位置。
- 从实测关节力矩扣除适配器 `mit_state` 中全重力补偿时的前馈，最多匹配 38 ms 以内的历史帧。前馈短时缺失时跳过样本，距上次输出达到 100 ms 后允许退回标定重力模型。基线切换会记录日志并重置滤波。过期或无效的关节反馈不发布。
- 关节残差经 50 ms 一阶低通后，用 TCP 雅可比对 Jᵀw ≈ τ 作阻尼最小二乘求解。特征长度为 0.15 m，阻尼随最小奇异值在 0.01–0.03 m 间调节。

仅供准静态观测。运动惯性、摩擦、支撑、其他连杆受力和奇异姿态会影响读数。消息不包含可信度或基线来源，不能作为接触判据、力控或碰撞保护信号。
