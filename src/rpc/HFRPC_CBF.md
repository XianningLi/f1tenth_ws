# HFRPC-CBF：F1TENTH 虚拟换道场景

节点 `hfrpc_cbf_node.py` 继承现有 RPC 的网络加载、预热、RB/LB 启停、
里程计超时保护、参考轨迹和 CSV 记录，在网络输出之后、控制发布之前增加 CBF。
原 `rpc_launch.py` 继续运行原名义控制器。

## 一键虚拟演示

在已安装 ROS 2、NumPy、PyTorch 的 Linux/ROS 环境中，从工作空间根目录运行：

```bash
colcon build --packages-select rpc
source install/setup.bash
ros2 launch rpc hfrpc_cbf_demo_launch.py
```

启动简化自行车仿真、HFRPC-CBF 和 RViz2，不需要外部地图或手柄。
仿真只使用 `/hfrpc_cbf_demo/odom`、`/hfrpc_cbf_demo/drive` 和
`/hfrpc_cbf_demo/joy`，自动向这个独立 Joy 话题发送 RB。
主车从静止加速，满足原节点启动条件后才创建道路及 LC/LT，实验时钟从
第一次控制发布开始；2 秒后参考切换至左侧车道。
仿真是有加速度限幅的理想速度伺服，不是 CarSim 或动力学高保真验证。
默认仿真参数对应仓库 checkpoint 的 0.33 m 轴距等参数；更换模型时须同步仿真参数。

```bash
ros2 launch rpc hfrpc_cbf_demo_launch.py cbf_mode:=E
ros2 launch rpc hfrpc_cbf_demo_launch.py cbf_mode:=R rviz:=false
ros2 launch rpc hfrpc_cbf_demo_launch.py cbf_mode:=None
```

一次运行一个控制器。结束时 Ctrl+C；重新启动演示可从原点开始。
默认场景不会自动停止，RViz 初始俯视跟随主车平移，保持地图方向。

## 接现有车辆里程计

```bash
ros2 launch rpc hfrpc_cbf_launch.py
# 自定义参数文件、输入和输出：
ros2 launch rpc hfrpc_cbf_launch.py config:=/absolute/path/custom.yaml \
  cbf_mode:=M odom_topic:=/pf/pose/odom drive_topic:=/drive joy_topic:=/joy
```

这里保留真实手柄 RB/LB 门控，不启动自动手柄发布器。
需要位置和姿态在 `map` 中、速度为车体纵向速度的里程计；位姿参考点应对应
后轴中心。道路方向按每次实验初始航向建立，所有屏障在道路局部坐标计算，
显示再旋转和平移到 `map`。LC/LT 是虚拟交通，未接入真实障碍物检测或追踪。

配置见 `config/hfrpc_cbf.yaml`。默认车道宽 0.6 m、参考速度 2 m/s，
LC/LT 初始间距 3.0/3.6 m、恒速 1.6/1.8 m/s。
这些是小车演示参数，不是文档的高速公路数值等比例认证。
车身相对后轴包络默认 x=[-0.12,0.39] m、y=±0.15 m，需按实际车辆校准。

## 与所给常规车辆设计的对应关系

沿用 R/E/M/None 及 h≥0 安全侧定义：

- R：LC、LT 都使用 `h = Xj-X-tau*v-buffer`，与横向位置无关。
- E：两车都使用 `h = (Xj-X)^2/D^2+(Yj-Y)^2/b_y^2-1`。
- M：LC 使用 E，LT 使用 R，默认模式。
- None：名义控制直接通过，不执行 QP，不显示启用的不安全区域。

其中 `D=tau*v*cos(psi)+buffer`。默认 tau=1 s、buffer=0.5 m、b_y=0.45 m，
gamma=0.5、rho=0。仅在 `D>1e-6` 且 v≥0 的计算域内工作。

现有 HFRPC 是后轴运动学自行车，状态 `[X,Y,v,psi]`，因此没有直接使用
常规车辆的 Cf/Cr/m/v_y/r 侧向动力学。模型为：

```text
X_dot = v cos(psi), Y_dot = v sin(psi)
v_dot = a, psi_dot = v/L tan(delta)
V_X_dot = cos(psi) a - v²/L sin(psi) tan(delta)
```

优化变量采用 `w=[a,q]`，`q=tan(delta)`，让上述导数保持严格仿射：

```text
R: A = [tau, 0]
   b = Vj - V_X + gamma*h - rho
E: k = 2*tau*(Xj-X)^2/D^3
   A = k*[cos(psi), -v²/L*sin(psi)]
   b = 2*(Xj-X)/D²*(Vj-V_X) - 2*(Yj-Y)/b_y²*V_Y + gamma*h - rho
```

求解 `min 0.5*(w-w_nom)' diag(1,100)*(w-w_nom)`，满足 `Aw≤b` 和模型
输入界，输出 `[a,atan(q)]`。这是对 tan(delta) 偏差的加权 QP，
不等同于文档对 delta 本身的二次目标；避免把 tan(delta) 小角度近似误作精确模型。
在 psi=0 时，一阶椭圆约束的转向系数同样为零。
二维求解器枚举名义点、单边投影及双边交点，无额外求解器依赖，无松弛变量。

速度界同时转为加速度约束，发布的速度为 `v+a*control_period`，
转角为滤波后的 delta。默认控制周期 0.05 s；网络预测模型步长仍读取
checkpoint（目前 0.2 s），不将二者混用。Ackermann 接口发布速度和转角，
执行器实际加速度并不因此等于 QP 的 a。

当四个车身角点全部越过 `Y=lane_width/2+0.001` 后锁存 LC 释放；
回摆也不恢复 LC。LC 实体继续显示，LC 安全约束和不安全区域同时删除。
下一次 RB 实验重新建立场景并清空锁存。

QP 不可行、输入无效或控制计算失败时，终止当前实验并由已有实验状态机
发零速命令；不回退到未过滤名义控制。零速命令是停止请求，不是不可行状态下的
安全保证。rho=0 的连续模型条件不构成采样控制、模型误差或实际执行器的安全认证。

## RViz2 与日志

`rviz/hfrpc_cbf.rviz` 已配置以下显示，Fixed Frame 为 `map`：

节点根据同一地图坐标系中的里程计发布 `map → hfrpc_cbf_follow` 动态 TF，
仅跟随位置、不跟随车头旋转，启动加速和手动驾驶期间也更新。
使用已有 RViz 窗口时：打开 `Panels → Views`，Type 选择 `TopDownOrtho`，
Target Frame 填 `hfrpc_cbf_follow`，X/Y 设为 0，Scale 可从 60 开始调整。
Global Options 的 Fixed Frame 保持 `map`。没有该坐标系时检查新节点是否已
重新构建运行，以及 odometry 的 header.frame_id 是否与 visualization_frame 一致。

| 话题 | 内容 |
| --- | --- |
| `/virtual_road` | 道路边界、两条车道中心线 |
| `/cbf/vehicles` | 绿色主车、红色 LC/LT、屏障值及启用状态 |
| `/cbf/unsafe_regions` | 半透明 h<0 填充及轮廓：R 橙、E 蓝、M 绿 |
| `/ref_trajectory` | 参考轨迹 |
| `/opt_trajectory` | 首步已滤波、后续仍为名义网络的预测轨迹 |

椭圆边界与约束使用相同 D 和 b_y。R 真正的不安全侧是纵向半空间；
显示以 `unsafe_display_extent` 裁剪成矩形，其横向边及远端边不代表额外约束。
区域表示主车参考点在当前速度下的不安全位置，不是周车实体外形。
`opt_trajectory` 不保证整个预测时域安全，CBF 只在每个实际控制采样过滤当前输入。

`/cbf/diagnostics` (`std_msgs/String`, JSON) 和默认日志目录
`~/.ros/f1tenth_controller_logs/HFRPC_CBF_*.jsonl` 保存每次滤波评估的状态、
周车位置、h/A/b、启用标志、越线余量、名义与滤波控制、最大约束残差和计算时间。
失败评估也记录；这些记录不等于控制发布成功，实际发布和生命周期以原 CSV 为准。
参数 `save_run_data:=false`（通过参数文件或 ros2 run 参数设置）可关闭两类文件记录。

## 已做验证与待联调项

纯 Python 测试覆盖 R/E 导数的有限差分核验、二维投影、无解处理、速度界、
车身越线锁存、可视化边界与屏障一致性、旋转道路中的 marker 及 LC 删除，
以及 R/E/M 各 15 秒简化名义策略闭环。已有 RPC 启停/日志测试继续运行。
测试中的简化策略不代替真实 checkpoint 推理验证。

```bash
PYTHONPATH=src/rpc:src/mpc:src/dpc python3 -m pytest src/rpc/test -q
```

当前编辑环境未安装 ROS 2/PyTorch，尚未完成 colcon 构建、实际 checkpoint
闭环及 RViz2 画面联调。应先运行上述独立演示，观察诊断无不可行、实际区域显示和
速度响应，再按车辆参数和里程计参考点校准配置。
