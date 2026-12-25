# patrol_bt — ROS 2 行为树巡航作业

> **作业：巡航** — 用行为树 + 黑板实现机器人反复巡逻、模拟电量、低电量途中打断、去充电点充回 100% 后继续巡逻。
>
> 环境：Ubuntu 22.04 · ROS 2 Humble · Navigation2 1.1.20 · BehaviorTree.CPP 3.8.7 · Groot2 · Gazebo Classic 11

## 一、完成情况

| 作业要求 | 本仓库的实现 |
| --- | --- |
| 机器人在场地里反复巡逻，按顺序走过 3 个巡逻点 | P1 `(8, 5)` → P2 `(18, 2.5)` → P3 `(8, 12)` → P1 → …，由 `RotatePatrolWindow` + `NavigateThroughPoses` 持续轮换（见下方“巡逻窗口”说明） |
| 一边走电量一边掉 | `SimulateBattery` 订阅 `/odom`，只有线速度/角速度超过阈值时才扣电；`battery` 放在黑板上 |
| 掉到 30% 以下，立刻停下开去充电点 | `LowBattery` 条件 + `WhileDoElse` 反应式状态机；条件翻转时 halt 正在运行的巡逻分支，取消在途的 `navigate_through_poses`，立刻发 `navigate_to_pose` 去充电点 |
| 低电量必须在巡逻途中生效 | 条件由 `WhileDoElse` **每个 tick** 重新判断；不是等 `NavigateThroughPoses` 到达终点后才检查（证据见 `docs/verification_log.txt`） |
| 在充电点把电充回 100%（自己模拟） | `ChargeWait` 在充电点按 `charge_per_second` 把黑板电池充到 1.0，期间机器人停下，`SimulateBattery` 不扣电 |
| 充满后回来继续巡逻 | 充电子树完成后写回 `PATROL`，巡逻分支从当前窗口继续 |
| 巡逻点、充电点自己在地图上选 | 在 `maps/my_map.yaml`（20 m × 14 m 教学场地）上选取：P1/P2/P3、充电点 C `(7, 2)`；见 `docs/patrol_map.png` |
| 用行为树 + 黑板实现状态机（不用全局变量） | 所有状态在 `BT::Blackboard`：`battery`、`patrol_state`、`drain_per_second`、`charge_per_second`、`patrol_cycle`、`patrol_poses`、`charge_pose` 等 |
| 自己写节点：电量模拟、低电量判断、状态写入、充电等待 | `SimulateBattery`、`LowBattery`、`WriteState`、`ChargeWait`；另加辅助节点 `IsState`、`RotatePatrolWindow` |
| 用 Groot2 搭树（V3 模式） | `BTCPP_format="3"`；Groot2 标题栏显示 **Groot 2 (V3 Compatibility)**；见 `docs/groot2_tree.png` |
| 调用 Nav2 官方导航节点 | 从 `/opt/ros/humble/lib/libnav2_navigate_to_pose_action_bt_node.so`、`libnav2_navigate_through_poses_action_bt_node.so` 用 `factory.registerFromPlugin(...)` 加载；根黑板设置 `node` |
| ROS 2 包源码 + README 编译启动说明 | 本仓库；编译与启动见下 |

## 二、演示

**Groot2 中打开的行为树（V3 兼容模式）**

![Groot2 V3 behavior tree](docs/groot2_tree.png)

**地图与点位（`maps/my_map.yaml`，demo_arena 20 m × 14 m）**

![Patrol map](docs/patrol_map.png)

实测记录（状态、动作、位姿）见 [docs/verification_log.txt](docs/verification_log.txt)、[docs/run_monitor.log](docs/run_monitor.log)、[docs/run_patrol_bt.log](docs/run_patrol_bt.log)。

## 三、目录结构

```text
patrol_bt/
├── CMakeLists.txt
├── package.xml
├── include/patrol_bt/bt_nodes.hpp      # 自定义 BT 节点声明
├── src/
│   ├── bt_nodes.cpp                    # 自定义 BT 节点实现
│   └── patrol_bt_node.cpp              # 行为树执行器（加载树、黑板上传、定时 tick、遥测）
├── behavior_trees/
│   ├── patrol_tree.xml                 # 主任务树（V3，内嵌 Groot2 节点模型）
│   ├── patrol_tree_nodes.xml           # 合并后的 Groot2 palette（Nav2 官方 + 自定义节点）
│   └── navigate_through_poses_plan_first.xml  # 给 Nav2 内部使用的 plan-first 树
├── config/patrol_params.yaml           # 点位、电量、充电、话题等参数
├── launch/
│   ├── patrol.launch.py                # 只启动 patrol_bt 节点
│   └── patrol_sim.launch.py            # 一键：仿真 + Nav2 + patrol_bt
├── maps/my_map.{yaml,pgm}              # 本作业使用的场地地图
├── docs/                               # 截图与实测日志
└── README.md
```

## 四、依赖与编译

### 依赖

- ROS 2 Humble 桌面版
- `ros-humble-navigation2`（含 `nav2_bt_navigator`、`nav2_behavior_tree`、`behaviortree_cpp_v3`）
- `ros-humble-gazebo-ros-pkgs`（仅仿真需要）
- 一键仿真 launch 额外依赖课程仿真包 `my_robot_description`（提供 `sim.launch.py` 与 `nav2.launch.py`，位于 `ifr_sim_ws/2025RMU_IFR_SIMULATION`）；如果只用自己的仿真 + Nav2，可跳过它，只用 `patrol.launch.py`

### 编译

```bash
mkdir -p ~/patrol_ws/src
cd ~/patrol_ws/src
git clone https://github.com/zhuhz95/behavior_tree.git patrol_bt
cd ~/patrol_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

如果使用课程仿真工作空间，请先编译并 source 它：

```bash
cd ~/ifr_sim_ws/2025RMU_IFR_SIMULATION
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select my_robot_description
source install/setup.bash
source ~/patrol_ws/install/setup.bash
```

> 仿真包需要包含 `world/demo_arena.world` 以及 `launch/sim.launch.py`、`launch/nav2.launch.py`，并且重新执行过 `colcon build`（`--symlink-install` 后新增文件才会出现在 install）。

## 五、启动

### 方式 A：一键启动（仿真 + Nav2 + 巡航）

```bash
source /opt/ros/humble/setup.bash
source ~/ifr_sim_ws/2025RMU_IFR_SIMULATION/install/setup.bash
source ~/patrol_ws/install/setup.bash

ros2 launch patrol_bt patrol_sim.launch.py
# 想看 Gazebo / RViz:
ros2 launch patrol_bt patrol_sim.launch.py gui:=true rviz:=true
```

`patrol_sim.launch.py` 的时间线：

- 0 s：启动 Gazebo 与机器人（出生点 `(7, 4)`）、启动 Nav2
- Nav2 内部约 8 s 起定位层、约 16 s 起导航层
- 30 s：启动 `patrol_bt` 节点；节点会等待 `navigate_to_pose` / `navigate_through_poses` 两个 action server 就绪后才开始

默认地图是 `share/patrol_bt/maps/my_map.yaml`，也可以覆盖：

```bash
ros2 launch patrol_bt patrol_sim.launch.py map:=/path/to/your_map.yaml
```

> `patrol_sim.launch.py` 依赖 `my_robot_description` 的 `sim.launch.py` / `nav2.launch.py`。如果仿真包的目录名不同，请改用下面的手动方式，或修改本 launch 里的 include 路径。

### 方式 B：手动三终端

```bash
# 终端 1：只起仿真
ros2 launch my_robot_description sim.launch.py
# (无显示器可加 gui:=false)

# 终端 2：只起 Nav2（用 patrol_bt 自带的地图）
ros2 launch my_robot_description nav2.launch.py \
  map:=$(ros2 pkg prefix patrol_bt)/share/patrol_bt/maps/my_map.yaml
# (可加 rviz:=false)

# 等 Nav2 打印 "Managed nodes are active" 后，终端 3：
ros2 launch patrol_bt patrol.launch.py
```

### 方式 C：已有自己的仿真 + Nav2

只要 Nav2 的 `navigate_to_pose` 和 `navigate_through_poses` action server 可用，并且地图/坐标系与 `config/patrol_params.yaml` 匹配：

```bash
ros2 launch patrol_bt patrol.launch.py
```

### 观察

```bash
ros2 topic echo /patrol/battery   # std_msgs/Float32, 0.0 ~ 1.0
ros2 topic echo /patrol/state     # std_msgs/String: PATROL / GO_CHARGE / CHARGING
```

节点终端还会打印 `[低电量判断]`、`[状态写入]`、`[充电等待]`、`[巡逻窗口]` 日志；每 5 秒打印当前状态和电量。

## 六、行为树与黑板

```text
Repeat(num_cycles=-1)                     无限循环
└─ ReactiveSequence
   ├─ SimulateBattery                     每 tick 都执行：按 /odom 扣电并写 battery
   └─ WhileDoElse                        反应式状态机，每 tick 重判条件
      ├─ 条件 Fallback
      │  ├─ LowBattery                    battery < threshold ?
      │  └─ Inverter(IsState PATROL)      状态不是 PATROL ?（保证充电中不被打断）
      ├─ ChargeBranch
      │  ├─ WriteState GO_CHARGE
      │  ├─ NavigateToPose(charge_pose)   Nav2 官方 BT 节点
      │  ├─ WriteState CHARGING
      │  ├─ ChargeWait                    模拟充电到 100%
      │  └─ WriteState PATROL
      └─ PatrolBranch
         ├─ NavigateThroughPoses(window)  Nav2 官方 BT 节点
         └─ RotatePatrolWindow            本轮完成后把巡逻窗口前移
```

### 为什么低电量能“巡逻途中立刻生效”

- 外层 `ReactiveSequence` 在子节点仍在 RUNNING 时也会重新 tick 第一个孩子，因此 `SimulateBattery` 在导航过程中持续扣电。
- `WhileDoElse` 是反应式控制节点：每个 tick 都重新计算条件。机器人正在巡逻、`battery < 0.30` 时，条件从 FAILURE 变成 SUCCESS，`WhileDoElse` 会 **halt 正在运行的 `PatrolBranch`**。
- Nav2 的 `NavigateThroughPoses` BT 节点在 halt 时会向 `navigate_through_poses` action server 发送取消请求，所以已经发出的巡逻目标被 CANCELED；随后 `ChargeBranch` 才发 `navigate_to_pose` 去充电点。
- 如果写成普通 `<Sequence><NavigateThroughPoses/><LowBattery/></Sequence>`，电池检查就只会在导航到达/失败之后才执行，这正是作业要求避免的写法。

### 状态机

| 当前状态 (`patrol_state`) | 触发 | 动作 | 下一状态 |
| --- | --- | --- | --- |
| `PATROL` | `battery < low_battery_threshold` | 取消 `navigate_through_poses`，`NavigateToPose(charge_pose)` | `GO_CHARGE` |
| `GO_CHARGE` | 到达充电点（`NavigateToPose` SUCCESS） | 进入 `ChargeWait` | `CHARGING` |
| `CHARGING` | 电量充到 100%（`ChargeWait` SUCCESS） | 写回 `PATROL`，从当前窗口继续巡逻 | `PATROL` |

充电过程中电量会高于 30%，但条件里的 `state != PATROL` 仍然为真，因此不会在充到 31% 时被切回巡逻；必须等 `ChargeWait` 到 100% 并把状态写回 `PATROL` 后才会恢复巡逻。

### 黑板变量

| Key | 类型 | 含义 |
| --- | --- | --- |
| `battery` | `double` | 当前电量，0.0 ~ 1.0 |
| `patrol_state` | `std::string` | `PATROL` / `GO_CHARGE` / `CHARGING` |
| `low_battery_threshold` | `double` | 低电量阈值，默认 `0.3` |
| `drain_per_second` | `double` | 移动时每秒耗电比例，默认 `0.005`（即 0.5%/s） |
| `charge_per_second` | `double` | 充电时每秒充电比例，默认 `0.2`（即 20%/s） |
| `odom_topic` | `std::string` | 里程计话题，默认 `odom` |
| `patrol_cycle` | `vector<PoseStamped>` | 3 个巡逻点的完整循环顺序 |
| `patrol_poses` | `vector<PoseStamped>` | 当前 `NavigateThroughPoses` 窗口（3 个点中的相邻 2 个） |
| `charge_pose` | `PoseStamped` | 充电点 |
| `through_bt_xml` | `std::string` | `navigate_through_poses_plan_first.xml` 的绝对路径 |
| `node` | `rclcpp::Node::SharedPtr` | Nav2 BT 插件必需的 ROS 节点 |
| `bt_loop_duration` / `server_timeout` / `wait_for_service_timeout` | `std::chrono::milliseconds` | Nav2 BT action 节点的时间参数 |

### 自定义节点

| 节点 | 类型 | 端口 | 说明 |
| --- | --- | --- | --- |
| `SimulateBattery` | Action (`SyncActionNode`) | `battery` (inout), `drain_per_second`, `odom_topic` | 订阅 `/odom`；只有线速度 > 0.02 m/s 或角速度 > 0.05 rad/s 才扣电；`CHARGING` 状态不扣电；用节点时钟算 dt 并截断到 0.5 s，防止时间跳变 |
| `LowBattery` | Condition | `battery`, `low_battery_threshold` | `battery < threshold` 返回 SUCCESS，否则 FAILURE；在状态翻转时打日志 |
| `IsState` | Condition | `state`, `expected` | 从黑板读 `patrol_state` 与期望值比较 |
| `WriteState` | Action (`SyncActionNode`) | `state` | 把新状态写到 `patrol_state`；打印 `A -> B` 状态迁移 |
| `ChargeWait` | Action (`StatefulActionNode`) | `battery` (inout), `charge_per_second` | `onStart`/`onRunning` 按节点时钟充电，直到 100% 返回 SUCCESS；`onHalted` 记录中止 |
| `RotatePatrolWindow` | Action (`SyncActionNode`) | `cycle` (inout), `window` (inout) | 本轮巡逻窗口成功后，把 `cycle` 前移 N-1 个位置并重建 `window` |

### 官方 Nav2 节点

`patrol_bt_node.cpp` 里：

```cpp
factory_.registerFromPlugin(nav2_prefix + "/lib/libnav2_navigate_to_pose_action_bt_node.so");
factory_.registerFromPlugin(nav2_prefix + "/lib/libnav2_navigate_through_poses_action_bt_node.so");
```

树的根黑板里设置：

```cpp
blackboard->set("node", node_);
blackboard->set("bt_loop_duration", std::chrono::milliseconds(10));
blackboard->set("server_timeout", std::chrono::milliseconds(5000));
blackboard->set("wait_for_service_timeout", std::chrono::milliseconds(3000));
```

`NavigateToPose` 和 `NavigateThroughPoses` 都是从 `/opt/ros/humble/lib/` 动态加载的 Nav2 官方插件，本包没有重新实现它们。

## 七、关于 `NavigateThroughPoses` 的实现细节（重要）

这一节解释为什么代码里有一个“巡逻窗口”和 `navigate_through_poses_plan_first.xml`。它们是为了让 Nav2 Humble 的 `NavigateThroughPoses` 在**反复巡逻**时行为正确，而不是绕开作业要求。

### 1. 巡逻窗口：每次传相邻 2 个点，轮换后仍是 P1 → P2 → P3

Nav2 的 controller goal checker 只检查路径的**最后一个位姿**：

- 如果下一次 `NavigateThroughPoses` 的终点正好是机器人当前的位置，新 action 会立刻“到达目标”，不会移动；
- 如果一次 action 的 goals 是 `[P1, P2, P3, P1]`（闭环），机器人开始时就在 P1，goal checker 会在开头就认为终点 P1 已到达，从而跳过 P2、P3。

因此本包对于 3 个巡逻点，每次 `NavigateThroughPoses` 只发送**相邻的 2 个点**，并用 `RotatePatrolWindow` 在完成后轮换：

```text
[P1, P2] → [P3, P1] → [P2, P3] → [P1, P2] → ...
```

把连续窗口拼起来，机器人的实际访问顺序是：

```text
P1 → P2 → P3 → P1 → P2 → P3 → P1 → ...
```

即仍然是按顺序反复巡逻 3 个点；只是每个 Nav2 action 覆盖其中两个相邻点，保证 action 的终点与起点不同、且终点没有在本次 action 的前面出现过。`config/patrol_params.yaml` 中的 `patrol_poses` 仍只填 3 个巡逻点，窗口由节点自动生成。

### 2. plan-first 内部树：避免复用上一条已经“到达”的路径

`NavigateThroughPoses` action server 内部会复用同一棵 Nav2 默认树和黑板。上一轮巡逻结束后，黑板里的 `path` 终点就是机器人当前所在的点；紧接着发下一个 action 时，内部的 `RateController` 可能还没算出新路径，`FollowPath` 拿到旧路径就会立刻报告到达。

本包通过官方 BT 节点的 `behavior_tree` 可选端口传入
`behavior_trees/navigate_through_poses_plan_first.xml`（由 Nav2 Humble 默认的
`navigate_through_poses_w_replanning_and_recovery.xml` 复制而来）。区别是：**先同步规划一次，再进入周期重规划 + FollowPath**：

```text
Sequence
├─ RemovePassedGoals
├─ ComputePathThroughPoses
└─ PipelineSequence                 # 原有默认逻辑
   ├─ RateController(0.333 Hz) → RemovePassedGoals + ComputePathThroughPoses
   └─ FollowPath
```

这样每个新 action 都会先得到新路径，再开始跟随；不会被旧路径误导。`RemovePassedGoals` 的 `radius` 从 Nav2 默认 0.7 m 调整为 1.2 m：0.7 m 在实测中偶尔会被机器人以约 1 m 的偏差绕过，规划器会反复发夹弯回头追这个 viapoint；1.2 m 内即视为已经经过，避免进入死循环。巡逻点间至少相距 7 m，调整这个半径不会误删相邻点。

## 八、参数（`config/patrol_params.yaml`）

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `initial_battery` | `1.0` | 初始电量（0 ~ 1） |
| `low_battery_threshold` | `0.3` | 低于该值去充电，要求 0 < 阈值 < 1 |
| `drain_per_second` | `0.005` | 移动时每秒掉电比例；仅在 `/odom` 显示机器人移动时扣电 |
| `charge_per_second` | `0.2` | 充电速度（按节点时钟） |
| `patrol_poses` | `[8.0, 5.0, -0.3029, 18.0, 2.5, 2.38, 8.0, 12.0, -1.5708]` | 3 个巡逻点，扁平 `[x, y, yaw, ...]`；单位 m / rad，`frame_id = map` |
| `charge_pose` | `[7.0, 2.0, 0.0]` | 充电点 `[x, y, yaw]` |
| `frame_id` | `map` | 位姿坐标系 |
| `odom_topic` | `odom` | 里程计话题 |
| `tick_period_ms` | `50` | 行为树 tick 周期（20 Hz） |
| `bt_xml` | `""` | 留空使用 `share/patrol_bt/behavior_trees/patrol_tree.xml`；也可给绝对路径 |
| `use_sim_time` | `true` | 由 launch / YAML 传入 |

默认参数下的时间关系：初始 100%，移动耗电 0.5%/s，约 **140 s 移动时间**后到 30%；实测完整一圈约 90~100 s，所以会先跑完一圈多，再在去下一个点的途中触发充电。充满后恢复当前窗口，继续 P1 → P2 → P3 → …。想让低电量更快出现，可降低 `initial_battery` 或增大 `drain_per_second`；想演示更长的连续巡逻，可降低 `drain_per_second`。

## 九、Groot2（V3 模式）

1. 打开 `behavior_trees/patrol_tree.xml`（根节点带 `BTCPP_format="3"`，Groot2 会进入 **V3 Compatibility**，见截图标题栏）。如果 Groot2 默认在 V4 模式，请切到 V3 / 3.x 兼容模式（课程 PPT 里的“Groot2 切到 V3 模式”）。
2. 本包的 `patrol_tree.xml` 内已经包含一份 `<TreeNodesModel>`（Nav2 官方节点 + 本包自定义节点），因此直接打开不会弹出 “Model Importer”。
3. 如果要按课程 PPT 的流程手动加载 palette：
   - Groot2 → **Palette → Load palette** → 选择 `behavior_trees/patrol_tree_nodes.xml`；
   - 这个文件 = 官方 `/opt/ros/humble/share/nav2_behavior_tree/nav2_tree_nodes.xml` + 本包自定义节点，是合并版，所以不需要再单独加载 Nav2 palette。
4. `navigate_through_poses_plan_first.xml` 是给 Nav2 内部 action server 用的树，也可以在 Groot2 里单独打开查看。

## 十、端到端实测

- 命令：`ros2 launch patrol_bt patrol_sim.launch.py gui:=false rviz:=false`
- 地图：`maps/my_map.yaml`；机器人出生点 `(7, 4)`；AMCL 初始位姿 `(7, 4, 0)` 与出生点一致
- 结果：
  - 巡逻窗口依次完成并轮换：`[P1,P2] → [P3,P1] → [P2,P3] → [P1,P2] → …`
  - **第二次低电量触发**（约第 354.7 s，正在从 P2 开往 P3 途中）：
    - `navigate_through_poses` 状态 `EXECUTING → CANCELING → CANCELED`
    - 同一时刻 `navigate_to_pose` 新目标 `EXECUTING`，`patrol_state` `PATROL → GO_CHARGE`，AMCL 位姿 `(13.03, 10.41)`（在 P2 与 P3 之间）
    - 到达充电点后 `GO_CHARGE → CHARGING`，从 11.6% 充到 100%，再 `CHARGING → PATROL`，新的 `navigate_through_poses` 立即开始
  - 第一次触发（约 176.4 s）发生在到达 P3 附近、尚在对齐目标朝向时，同样取消并去充电
- 详细摘录：[docs/verification_log.txt](docs/verification_log.txt)；节点日志：[docs/run_patrol_bt.log](docs/run_patrol_bt.log)；状态/动作/位姿监测：[docs/run_monitor.log](docs/run_monitor.log)

> 取消 `navigate_through_poses` 时，Nav2 内部有时会打印
> `Failed to get result for follow_path in node halt!` 或 `Failed to make progress`。
> 前者是嵌套 action 在 halt 时等待结果超时，后者是控制器短暂的重试；实测取消、充电、恢复巡逻均正常。

## 十一、注意事项

- 点位和地图绑定：`patrol_poses`、`charge_pose` 是按 `maps/my_map.yaml`（`demo_arena.world`，20 m × 14 m）选的。换地图/换仿真世界后需要重新选点，并保证 Nav2 的 AMCL 初始位姿与机器人出生点一致。
- `patrol_sim.launch.py` 需要仿真包 `my_robot_description` 的 `sim.launch.py` 和 `nav2.launch.py`；没有这个包时请用 `patrol.launch.py` 配合自己的仿真与 Nav2。
- 电量仿真只在机器人移动时扣电；电量在 0 处截断。作业只要求 30% 触发充电，没有额外实现“0% 停机”逻辑；使用默认参数时，从巡逻触发到充电点约还剩 11%~15%。
- 本包在 ROS 2 Humble 上编译/运行验证；BehaviorTree.CPP v4 的 Groot2 树格式与 v3 不兼容，请保持 `BTCPP_format="3"`。
- 每次调整 `patrol_tree.xml` 后，`patrol_bt_node` 需要重启才会重新加载树。

## 十二、GitHub 仓库

仓库地址：<https://github.com/zhuhz95/behavior_tree>

源码目录：`~/patrol_ws/src/patrol_bt`（本机已配置好 `origin` 和 SSH 推送）。

后续修改后直接：

```bash
cd ~/patrol_ws/src/patrol_bt
git add -A
git commit -m "说明本次修改"
git push
```

换到其他机器时，使用你自己的 GitHub 认证方式配置 `origin` 即可。

## License

MIT
