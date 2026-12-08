# Roadrunner Motion Studio

[新版场景与自由动作控制 · v0.5](https://wangyueban1503-art.github.io/roadrunner-motion-demo/interactive.html?v=0.5.0)：接入组员的五个场景，新增三阶小台阶上 / 下楼、森林坡面、人行道缓坡四条经过检查的路线；自由移动独立采样两轮接触面并调整机身。R 改为大步幅连续左右交替，T 折腿单轮，Y 换支撑，G 收腿触地 / 起身；WASD、点击移动、F 朝向锁定、空格跳跃保留。真实楼梯任务来自 Darmstadt CC BY 4.0，普通轮滑继续从 HDM05 适配。人体任务先归一，再按机器人轴系与限位求解，不直接复制骨骼角度。[方法与复现](toolkit/15-Terrain-Adaptation/README.md) · [下载独立库](releases/roadrunner-interactive-library-v0.5.0.zip) · [Unity 工程](releases/roadrunner-unity-terrain-v0.5.0.zip) · [检查报告](controller/validation.json)。当前为运动学预览与限定路线检查，尚未验证力矩平衡、任意楼梯自动规划或松沙动力学。

新增 [A/B 复杂动作对照](https://wangyueban1503-art.github.io/roadrunner-motion-demo/?v=20261207-compare4&motion=complex-jump&engine=kinematic)：A 为本次独立的无物理执行拟合，B 保留原物理回放，上轮拟合目标也可选择。切换保留视角；旧版动作数据未覆盖。[增量方法与源文件](toolkit/11-Kinematic-Compare/README.md)。v0.2 ZIP 保留原样。

[在线演示](https://wangyueban1503-art.github.io/roadrunner-motion-demo/?v=20261207-physics3) · [可复用工具包与方法](toolkit/README.md) · [下载 ZIP](releases/roadrunner-motion-toolkit-v0.2.zip) · [Codex skill](toolkit/skill/wheeled-motion-retarget/SKILL.md)

已接入 HDM05 原始单排轮滑数据。直滑、倒滑、转向、转圈采用机器人机构任务、整段连续曲线拟合、轮地与碰撞约束；新增蹲起、单腿支撑和跳跃实验，分别保留拟合目标与 MuJoCo 实际执行状态。支持 BVH / ASF+AMC 导入及结构化 GLB 模型预览。

原四段通过当前包络范围内的接地与碰撞筛查。复杂动作沿用“源数据任务分解 → 机器人 IK 种子 → 整段 C2 拟合 → 几何复查”，再由独立反馈控制器执行。网站可以切换“拟合目标 / 物理测试回放”；失败记录不会标为平衡成功。

MuJoCo 物理模型使用重力、摩擦和限力矩关节驱动，没有机身锁、机身驱动器或逐帧搬动机身。蹲起已完成短时跟踪测试；单腿与跳跃的验证状态以网页及 `physicsReport` 为准。网站是记录状态的回放，不是浏览器内实时物理。

这是外观重建模型。髋转向、限位、质量、惯量和电机能力均未得到厂商参数验证，不能视作实机控制策略。Unity 场景按当前任务暂缓。

[本轮来源、方法、使用与检查边界](SKATING-TRIALS.md)

[HDM05数据许可与归属](assets/motions/hdm05/LICENSE-AND-ATTRIBUTION.txt) · [来源清单](assets/motions/hdm05/source-manifest.json) · [独立转换核查](assets/motions/hdm05/asfamc-independent-audit.json)

HDM05原始数据及改编动作遵循CC BY-SA 3.0。此前CMU滑板/舞蹈数据已从有效目录撤下，保留历史文件仅用于追溯。

本地用静态HTTP服务打开本目录即可运行；模型和Three.js均为本地资源。原有地面目标移动保留在“地面移动”标签。
