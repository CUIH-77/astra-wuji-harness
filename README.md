# Astra × Wuji Hand 2.2

**当一次动作被拒绝，或者手中的物体掉落，模型能否根据下一帧观察继续完成任务？**

[打开三视角回放](https://cuih-77.github.io/astra-wuji-harness/) · [实验报告](experiment/exp004_recovery/report.md) · [逐场数据](docs/data/episodes.csv) · [代码](code/exp004_recovery/)

两台 YAM 机械臂各装一只 Wuji Hand 2.2。固定主相机与两侧腕相机同步提供 RGB。模型读取图像、机器人本体、指尖力和动作回执，直接提交腕部位姿与手指关节目标。每场使用独立上下文，不给物体真值、经验卡或演示。以下结果来自 MuJoCo 仿真。

## EXP004 · 双手协作与失败恢复

每项任务 3 个新摆位，逐一配对。P1 固定左臂，P2 双手自由协作，P3 增加双腕互补观察与自由调度的提示。每场上限 120 步，拒绝也计一步。模型记录为 `gpt-6.3-astra`，medium。

|任务|P1 仅右手|P2 双手|P3 双手＋视角提示|
|---|---|---|---|
|汉诺塔|0/3|0/3|0/3|
|提桶|0/3|3/3 · 32.7 步 · 195 秒|3/3 · 33.3 步 · 192 秒|
|敲钉子|2/3 · 56.5 步 · 452 秒|3/3 · 52.7 步 · 306 秒|3/3 · 49.7 步 · 353 秒|
|合计|2/9|6/9|6/9|

步数和秒数仅对成功场次取均值。总时间包含模型思考、通信、仿真执行和重连间隔。P1 的三次提桶都在装盒后因桶身接触固定左拇指而终止。每格仅 3 场，双手组之间尚无稳定的效率差异。

### 推荐回放

- [敲钉子第 38 步](https://cuih-77.github.io/astra-wuji-harness/#hammer_1_P1:38) · 第 51 步恢复抬升，第 58 步完成。
- [汉诺塔第 27 步](https://cuih-77.github.io/astra-wuji-harness/#hanoi_3_P3:27) · 黄盘七次重获抬升，整塔仍未完成。
- [提桶第 26 步](https://cuih-77.github.io/astra-wuji-harness/#bucket_1_P1:26) · 查看固定左手对单手测试的影响。

## 实验索引

|阶段|问题|材料|
|---|---|---|
|EXP002|新物体和摆位上的首次抓取|[盲测报告](experiment/exp002_blind/report.md) · [评分](docs/data/exp002.csv)|
|EXP003|如何将 DexJoCo-X 任务迁移到双 YAM|[配置调研](experiment/exp003_dexjoco/research.md) · [试跑报告](experiment/exp003_dexjoco/report.md)|
|EXP004|模型能否在同一回合里从失败中恢复|[方案](experiment/exp004_recovery/plan.md) · [执行决定](experiment/exp004_recovery/decisions.md) · [统计表](docs/data/summary.csv) · [逐步耗时](docs/data/steps.csv)|

EXP002 后端版本未独立核实。三个阶段的条件不同，统计分开。任务依据 [DexJoCo-X](https://github.com/dexjoco-x/DexJoCo-X-public/tree/f3107c92a4897bd35247c59ad7fab9acc5568a83/simulator/dexjoco)，[上游文件摘要](experiment/exp004_recovery/upstream.json)记录核对版本。本地工作区、机器人、步数和部分终止条件经过适配。

## 离线查看与复核

下载完整仓库后直接打开 [docs/index.html](docs/index.html)。网页只读取仓库内的索引与 MP4。使用 Python 3.10 或更新版本即可复核公开数据并重新生成索引。

```sh
python3 verify.py
```

脚本检查 27 个视频的 SHA-256、1,704 步的帧序与控制步数，以及九组成功数和均值。[时间轴](docs/data/timeline.csv)帧号从 0 开始，结束帧不含在区间内。视频为 5 fps 预览，拒绝保留一帧。精确物理重放已在原工作区完成，[复核记录](docs/data/audit.csv)列出每场结果。

## 仿真代码边界

公开代码用于审阅实验实现。[模型协议](code/exp004_recovery/protocol.py)定义输入与权限，[仿真接口](code/exp004_recovery/sim.py)负责运动预检与执行，[任务判定](code/exp004_recovery/tasks.py)维护终止条件，[回放器](code/exp004_recovery/replay.py)逐步核对状态。

重新运行仿真还依赖原项目同级的 dex_agenticvision 工作台、agentic_active_vision 中的机器人和 DexJoCo-X 场景资产、MuJoCo、NumPy、SciPy、Pillow、imageio 与 FFmpeg。模型调用需要已授权的 Codex app-server 和对应模型。仓库不分发这些外部资产、原始会话、私有积分状态和 500 Hz 控制档案。公开版可以独立查看视频和复核统计，无法单独重跑物理实验。
