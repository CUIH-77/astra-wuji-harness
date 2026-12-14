# DexJoCo 任务如何迁入双 YAM 工作站

2026-12-14。目标是把任务物理、目标和评测迁到本项目，保留自己的双臂、手、相机和控制器。每个新摆位均重新提供 RGB，由模型生成整段动作。

## 两套上游配置

[DexJoCo 原版项目页](https://dexjoco.github.io/)和[论文](https://arxiv.org/abs/2605.16257)采用 Franka Panda 与 Allegro。11 个任务中，单臂包括浇花、敲钉、移动并点击鼠标、装盒提桶、开合夹钳、折叠眼镜入盒。双臂包括微波炉、平板解锁、汉诺塔、插销装配和拍照。原版汉诺塔允许双臂，要求完成最后两次移动。

[DexJoCo-X 仓库](https://github.com/dexjoco-x/DexJoCo-X-public)和[论文](https://arxiv.org/abs/2610.03278)扩展到七种手型，其中包含 Wuji。项目里已有这六个 Wuji 场景。以下配置按[固定版本](https://github.com/dexjoco-x/DexJoCo-X-public/tree/f3107c92a4897bd35247c59ad7fab9acc5568a83)检查。通过 Git blob ID 核对本机的环境注册、单手汉诺塔、原生塔评测、终止策略和 Wuji 汉诺塔 XML 与该版本一致。没有导入示范或策略。

|DexJoCo-X 配置|控制步上限|需要保留的任务语义|本机迁移重点|
|---|---:|---|---|
|single_hand_hanoi|2000|右手完成两次套盘，释放稳定|本次已接入。注意高柱、指间自碰和右臂跨区可达性|
|pick_bucket|1200|食物盒入桶，桶底各参考点抬高至少 150 mm|需同时导入盒子、桶、提手和碰撞，先确认两段操作都可达|
|hammer_nail|1000|使用工具达到规定钉入深度|钉子带环境状态更新，仅复制网格无法实现任务|
|bimanual_photograph|1000|相机位置、朝向与快门同时满足|任务相机作为被操作道具，需与工作站三路观察分开|
|bimanual_unlock_ipad|1200|抬起、稳定持住并按序解锁|需保留双手接触与按键状态机|
|bimanual_microwave_cook|1100|食物在炉内、门关好、启动键接触|先核对门的扫掠空间和双臂工作区|

配置依据来自[任务注册和时限](https://github.com/dexjoco-x/DexJoCo-X-public/blob/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco/benchmark6/environments.py)、[终止策略](https://github.com/dexjoco-x/DexJoCo-X-public/blob/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco/benchmark6/success_policy.py)、[平板状态机](https://github.com/dexjoco-x/DexJoCo-X-public/blob/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco/benchmark6/ipad_task.py)及[原生环境](https://github.com/dexjoco-x/DexJoCo-X-public/tree/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco/sim/envs)。其余五项仅完成配置调研。

## 本次移植的边界

- 从本地 Wuji XML（原始工作区）读取底座、柱、盘、材质和纹理，保留自由关节、几何、摩擦与接触设置。三盘边长 50、66、100 mm，均高 49.5 mm，质量 12、19.2、25 g。柱距 208 mm，柱径 16 mm，顶高 216 mm。资产留在原路径，见许可范围（原始工作区）。
- [原版单手配置](https://github.com/dexjoco-x/DexJoCo-X-public/blob/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco/benchmark6/single_hand_hanoi.py)采用单台 Panda、四路相机和世界系 TCP 增量。工作站使用两台 6 轴 YAM、两只 20 轴 Wuji 2.2 Cover、世界固定主相机和两个固连腕相机。主视角从工作站原始 home 标定。左手仅在本任务保持初始姿态，右手执行，保留左臂实体及碰撞。双侧第二关节起始角比工作站默认值低 24°，避免初始指柱穿透。未修改机械安装、伺服增益或力限。
- 原版桌高和底座位置随场景变化。这里沿用项目桌面 z=0，底座中心 x 在 305–355 mm 均匀采样，y=0。黄色小盘、红色中盘、蓝色大盘初始依次位于 A、B、C。模型给出绝对 mount 位置、旋转向量和 20 轴手指命令序列，底层仅求解机械臂 IK。按 2 ms 进行物理积分，10 ms 采样空载预检，50 ms 记录评测。任务实体排除于预检，在实际仿真中参与碰撞。不使用吸附、目标跟踪或手势库。一次提交通常含多个动作，执行中不再提供视觉反馈。
- 参照[原生塔评测](https://github.com/dexjoco-x/DexJoCo-X-public/blob/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco/sim/envs/panda_bimanual_hanoi_env.py)，C 柱须从下到上为大中小，盘中心距柱轴不超过 40 mm、高度误差不超过 12 mm、各盘六维速度范数不超过 0.35。连续 20 个控制采样达到几何静稳后，原生成功且右手没有接触盘的计数须达 20，首个合格样本可重叠。非法叠序或落桌连续 10 次判失败，左臂接触任务物也失败。评测只在动作提交后离线读取轨迹，报告首个终止事件。顶层时间预算 96 秒动作加 2.5 秒静持。
- 改动了机器人、观测、控制、初始分布与求解器配置，任务目标保持。不得与原论文成功率直接比较。上游原版双臂汉诺塔可以另立双臂协议，不能将单手分数归给它。
