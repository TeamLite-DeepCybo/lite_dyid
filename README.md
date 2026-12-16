# lite_dyid

Lite 双臂动力学辨识包。它通过 CSP 位置模式执行可复现的傅里叶激励，记录关节
位置、速度和力矩，再估计质量、质心、惯量与黏滞系数，输出供 `Lite_move_controller`
直接读取的 `params.json`。

## 原理

辨识流程分为四步：

```text
状态与模型检查
   ▼
逐关节小幅通路检查
   ▼
双臂及单臂傅里叶轨迹 + 30 个静态点
   ▼
重力回归 → 固定质量/质心 → 对角惯量与黏滞阻尼回归 → params.json
```

默认采集包括 0.011 Hz 双臂段 300 s 和 0.035 Hz 左右单臂段各 200 s。保留双臂段
每 20 s 一个静态点，从两段单臂轨迹的 40 个候选中补选 15 个，逐步最小化训练轨迹
上的平均重力预测方差。每个点停 6 s，取最后 3 s 平均。运动和静止合计 880 s，
另计预检和回位时间。

静态阶段按 URDF 零位局部坐标约束两臂质量、质心对称。动态阶段对实测位置做
带进入段的傅里叶稳健拟合，解析求速度和加速度。用 Pinocchio 回归对称的质心处
对角惯量及 14 个独立非负黏滞系数。两臂均使用各自的原始观测。预测力矩为
`RNEA(q, v, a) + B·v`，schema 2 的 `c1_pos`、`c1_neg` 兼容字段均为零。

## 依赖

- ROS 2 Jazzy 与 Python 3.12
- `numpy`、`scipy`、`matplotlib`、`PyYAML`
- Pinocchio 与 hpp-fcl
- Lite 底层运行包：`lite_bringup`、`lite_bridge`、`lite_controller`、
  `lite_driver`、`lite_description`、`robstride_msgs`

本包作为辨识数据源，通过桥的 CSP 通路运动机械臂。它不依赖
`Lite_move_controller` 或 `Lite_IK_node` 才能完成辨识。

## 构建

把三个仓库并列放在工作空间 `src` 下，然后构建：

```bash
cd <workspace>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select lite_dyid
source install/setup.bash
```

Pinocchio 若未由系统包提供，可按部署环境安装后验证：

```bash
/usr/bin/python3 -c "import pinocchio, hppfcl; print('ok')"
```

## 运行

先启动 CSP 控制链，并把 `dyid` 加入桥的数据源：

```bash
ros2 launch lite_bringup lite_bringup.launch.py \
  mode:=arms controller:=csp control_mode:=csp source_names:=dyid
```

主流程：

```bash
ros2 run lite_dyid dyid_collect
```

也可通过 launch 启动：

```bash
ros2 launch lite_dyid dyid.launch.py
```

常用入口：

| 命令 | 用途 |
|---|---|
| `dyid_collect` | 通路检查、采集和自动解算 |
| `dyid_design --check` | 离线检查轨迹、限位、速度和碰撞 |
| `dyid_identify --run-dir <dir>` | 对已有数据重新解算 |
| `dyid_validate --run-dir <dir>` | 生成残差统计和图表 |
| `dyid_tracking_validate --run-dir <dir>` | 对比无前馈与辨识前馈的 MIT 跟踪误差 |

主要参数：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `--output-dir` | `~/.ros/lite_dyid/runs` | 辨识运行目录根路径 |
| `--rate-hz` | `200` | 采集与命令频率 |
| `--speed-cap` | `0.15` | 轨迹速度上限，rad/s |
| `--lpf` | `0.2` | 求解前零相位低通截止频率，Hz |
| `--accel` | `fourier` | 用实测位置拟合已知基频和进入段。`ref`、`meas` 走历史求解器 |
| `--with-inertia` | 开启 | `--without-inertia` 可复算历史静态摩擦模型 |
| `--small-check-only` | 关闭 | 只执行小幅通路检查 |

完整现场步骤见 [docs/RUNBOOK.md](docs/RUNBOOK.md)。

## 输出

每次运行创建 `run_<时间戳>` 目录，主要文件包括：

```text
run_<时间戳>/
├── robot.urdf
├── run_meta.json
├── dynamics.csv
├── statics.csv
├── params.json
├── train_gravity_fit.png
└── train_friction.png
```

`params.json` 使用 schema 2，包含关节顺序、URDF 标识、连杆动力学参数、摩擦参数、
模型类型与拟合指标。`Lite_move_controller` 在加载时按关节名和顺序映射参数。

## 交付给 Lite_move_controller

当本次辨识通过残差和跟踪验证后，将结果复制到控制器规定位置：

```bash
cp ~/.ros/lite_dyid/runs/run_<时间戳>/params.json \
  <workspace>/src/Lite_move_controller/lite_move_controller/config/dynamics/identified_params.json

cd <workspace>
colcon build --packages-select lite_move_controller
```

`Lite_move_controller` 仓库随版本带有一份当前 Lite 构型的默认结果。机械结构、负载、
执行器、减速器或关节零位发生变化时，应重新采集并替换该文件，使控制器、IK 模型
和辨识参数对应同一构型。

## 验证建议

历史数据可用双臂训练目录作主目录，重复指定 `--mix-run` 合并同构型单臂记录。
静态点不足 30 个时使用全部实测点。选点索引按目录顺序拼接，从 0 开始，写入
`meta.static_indices`。验证 CSV 单独提供，使用对应记录的 `run_meta.json`。

```bash
ros2 run lite_dyid dyid_identify --run-dir <双臂> --mix-run <单臂A> --mix-run <单臂B>
ros2 run lite_dyid dyid_validate --run-dir <验证目录> --params <双臂>/params.json
```

同一采集目录含独立验证运动时，可执行以下命令。

```bash
ros2 run lite_dyid dyid_identify --run-dir <run>
ros2 run lite_dyid dyid_validate --run-dir <run>
ros2 run lite_dyid dyid_tracking_validate --run-dir <run>
```

## 注意事项

- 正式采集前确认工作区无人员和障碍物，并完成小幅通路检查。
- 辨识与验证应使用同一 URDF、关节顺序和低通设置。
- 原始运行目录应保留，便于复算和审计参数来源。
