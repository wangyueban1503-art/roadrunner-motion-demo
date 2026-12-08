# Roadrunner Motion Studio

[自由操控与自动地形动作 · v0.6](https://wangyueban1503-art.github.io/roadrunner-motion-demo/interactive.html?v=0.6.0)：WASD / 点击导航遇到小台阶时，从当前位置生成交替跨阶；接近橙色短障碍自动跳越，移动中空格保留空中位移。窄平台反向先退下台阶，再在平地转向。保留五个组员场景、R/T/Y/G 动作和旧路线演示。[方法、测试与复现](toolkit/16-Terrain-Traversal/README.md) · [下载可复用库](releases/roadrunner-interactive-library-v0.6.0.zip) · [上轮 Unity 参考工程](releases/roadrunner-unity-terrain-v0.5.0.zip)。当前通过 12 组控制器行为与原生几何检查，包括往返上下楼、不同台阶、移动 / 斜向跳、自动跳越和超限停止；仍为运动学适配，不是已验证的力矩平衡控制。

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
