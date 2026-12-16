# policy_controller

Z2 的 ROS 2 Jazzy 策略执行插件。整机启动默认使用
[config/policy_controller.yaml](config/policy_controller.yaml) 将 `policy_controller/PolicyController`
加载为 `inactive`，不启动推理也不接管控制。可用 `load_policy_controller:=false` 跳过预加载。
推理、图像同步、反归一化、场景检查和任务收尾由上层负责。

## 接口与时钟

| 相对接口 | 类型 | 用途 |
| --- | --- | --- |
| `~/action_chunk` | `trajectory_msgs/msg/JointTrajectory` | 订阅最新动作窗口，best effort、volatile、depth 1 |
| `~/controller_state` | `control_msgs/msg/JointTrajectoryControllerState` | 发布采样目标 reference、限幅后输出 output、实测 feedback、目标减实测 error |
| `~/status` | `diagnostic_msgs/msg/DiagnosticArray` | 活跃期约 20 Hz，含 state、reason、session、observation_ns、observation_age_ns |
| `~/stop` | `std_srvs/srv/Trigger` | 请求本轮停止消费动作，服务响应表示收到请求，下一控制周期处理，等新鲜 STOPPED 或 FAULT 状态确认 |

控制周期由 controller_manager 决定。Z2 使用 200 Hz，控制更新中不运行 Python、模型或 ROS 服务调用。
控制器状态的 output.velocities 前六项为 rad/s，末项为夹爪速度设置，取值在 0 到 1 之间。
夹爪动作是位置命令，实际运动有延迟。观察实测 `/joint_states` 与控制器实际输出可区分模型偏差和跟踪偏差。

### 动作窗口

每次推理发一个窗口。下面的构造函数只生成消息，假设模型输出已经按训练统计量反归一化，第一帧为观测时刻目标。
若数据转换使用不同的标签时间偏移或关节定义，先统一动作语义。

```python
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

def make_chunk(observation_stamp, actions, fps=30):
    msg = JointTrajectory()
    msg.header.stamp = observation_stamp
    msg.joint_names = [f"joint{i}" for i in range(1, 7)] + ["omni_picker_finger_joint"]
    for k, positions in enumerate(actions):
        msg.points.append(JointTrajectoryPoint(
            positions=[float(x) for x in positions],
            time_from_start=Duration(nanoseconds=round(k * 1e9 / fps)).to_msg()))
    return msg
```

- 时间基准为原始观测的 ROS 时间。腕图取曝光时间，关节反馈按同一时刻配对。控制器和观测源共用时钟。
  禁止将过期预测重新打上发送时间。每轮激活后需要新的观测，旧时间戳、乱序和重复窗口不会续期。
- 位置顺序必须精确匹配配置。前六项为绝对关节角 rad，末项为归一化夹爪目标，0 开、1 闭。
  速度、加速度、力矩数组均留空。夹爪速度和力度沿用遥操设置 0.5 和 1.0。
- 2 至 256 个点，起点时间为 0，后续时间严格递增，最长 5 s。整包检查维数、数值、关节限位及相邻点跳变。
  采用当前时间减观测时间直接采样。关节位置在相邻点间线性插值，夹爪采用最新已到时的目标，避免提前闭合。
- 共享的 `joint_reference_limiter` 按实际周期限制关节速度、加速度和跟踪误差，从限幅后的位置变化生成速度。
  采样目标与上次目标、上次输出的单轴偏差均不超过 0.12 rad，允许的臂跟踪误差为 0.15 rad。
  本插件严格检查臂关节限位。初始关节反馈超界时拒绝接管。
- 独立检查首次输入等待时间（2 s）、两次有效窗口之间的稳态时钟间隔（150 ms）、观测年龄（250 ms）、
  窗口末端和控制周期（最大 50 ms）。更新先检查前一窗口的期限。新包必须在前一窗口过期前完成交接。
  例如 30 Hz 的 16 点窗口覆盖 500 ms，模拟观测延迟 80 ms，按 10 Hz 更新时上一观测年龄通常约 180 ms。
  实机部署前需要实测端到端延迟与抖动。整块远期预测不会延长看门狗期限。

### 控制权和停止语义

1. 单一策略发布者应先完成预热，进入任务前由上层确认姿态、空爪和停止状态。加载为 inactive。
   保持 MIT、Position Adapter、Normalized Gripper 三个下游控制器 active。
2. 用一次 STRICT 切换交还 JTC 或 MPC 的臂参考，同时激活 policy_controller。
   该插件独占 Position Adapter 的 12 个位置/速度参考和夹爪的 3 个位置/速度/力度参考。
   夹爪在链式模式下忽略直接 Topic 指令。不要并发运行遥操或上层抓取任务。
3. 激活以实测位置和零臂速进入 WAITING，首个有效窗口后进入 RUNNING。
   出现过期、非法窗口、无效反馈或运动越界时进入 FAULT。显式停止进入 STOPPED。
   两者都需要停用再重新激活才能接收下一轮目标。正常收尾应在窗口耗尽前请求停止。
4. 停止或故障会保持最后下发的臂位置并将臂速度参考清零，这一步优先于正常加速度限制。
   夹爪保留最后目标、速度和力度，正在执行的夹爪运动可能继续。切出时夹爪控制器保留最后目标，等待新命令。
   STOPPED 仅表示停止更新策略目标。控制器不能证明实物已停、袋子已抓稳或已释放，也不处理急停。
5. 任务层需监控状态新鲜度、硬件健康、跟踪、温度、完整工具和环境碰撞，并按载荷与现场反馈选择已验证的退出路径。
   禁止在高负载姿态长时间保持，或故障后盲目清错、松爪、回 Sleep。v1 未接入自动收尾和真实抓放流程。

## 本机验证

在已安装依赖的 Zephyr 开发容器内以 admin 执行。插件不依赖 OCS2。共享限幅器首次引入后，
重新编译 MPC 时需先安装 `joint_reference_limiter`，或用 `--packages-up-to` 构建依赖。

```bash
cd /workspaces/zephyr-dev/zephyr_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-up-to policy_controller --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ROS_DOMAIN_ID=174 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test --packages-select policy_controller --return-code-on-test-failure
python3 src/zephyr_common/zephyr_controllers/policy_controller/test/mock/test_handoff.py
```

最后一条脚本需要完整的 Zephyr arm 描述、控制器、bringup 和 CycloneDDS。
它在随机域、独立 discovery tag 和回环网络中运行，启动前与切换前均核实 GenericSystem。
检查正常停止、超时锁存、迟到包、链式夹爪互斥和控制权交回。

### LeRobot 文件回放

在主机工作区根目录执行，先激活装有 `pyarrow` 的 Python 环境。若开发容器名称不同，设置 `ZEPHYR_CONTAINER`。
标准输入只传数值，C++ 回放程序不创建 ROS 节点。

```bash
set -o pipefail
container="${ZEPHYR_CONTAINER:-zephyr_dev_24.04-aarch64-dev-container}"
python3 -B src/zephyr_common/zephyr_controllers/policy_controller/test/replay/read_lerobot.py datasets/zephyr_lerobot |
  docker exec -i -u admin -w /workspaces/zephyr-dev/zephyr_ws "$container" bash -lc 'source install/setup.bash && build/policy_controller/policy_replay'
```

工具校验 30 Hz、关节名、帧号和时间戳，使用记录的 action 构造重叠窗口，两端以边界值补齐。
模拟每 100 ms 收到一包，观测年龄 80 ms，控制周期 5 ms。反馈来自录制的关节位置，独立于当前计算的输出。
误差对比原始位置与速度参考的线性插值。夹爪每拍核对零阶保持后的指令。结果只验证控制器时序和参考重建，
不衡量模型精度、真实跟踪或抓取成功率。
