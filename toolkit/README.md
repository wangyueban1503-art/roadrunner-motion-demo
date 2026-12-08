# 轮腿机器人动作适配工具包 · v0.2

新增 v0.3：见 [可组合动作库与自由操控](13-Interactive-Controller/README.md)、[在线交互](../interactive.html) 和 [独立 ZIP](../releases/roadrunner-interactive-library-v0.6.0.zip)。原 v0.2 ZIP 与 A/B 实验继续保留。

这套方法从有来源的轮滑动捕提取任务，按具体机器人的轴系、连杆和限位重新拟合；动画与物理执行分别保存。基准模型是 Roadrunner 外观重建，不是厂商 CAD 或控制策略。

## 文件结构与复用

- `skill/wheeled-motion-retarget/`：已验证格式的 Codex skill。可复制此文件夹到个人 `.codex/skills/` 后使用 `$wheeled-motion-retarget`。
- `02-Blender/`：原始可编辑模型；原四段动画另在网站下载目录保留。
- `03-MuJoCo/`：CAD 网格与原模型。XML 中的网格路径已相对化。
- `04-Web-Demo/dist/`：可独立启动的静态网站，包含 Three.js 与已许可的动捕数据。
- `07-Retarget-Pipeline/`：原四段轮滑的提取、整段 C2 曲线拟合、碰撞审查、Blender 更新和跨工具一致性检查脚本。
- `08-Physics-Motions/`：复杂动作的原始数据、任务分解、机构 IK 种子、整段拟合、物理模型、反馈控制器及实际状态记录。
- `manifest.json`：文件尺寸、SHA-256 和版本。

脚本按自身位置寻找文件，不依赖 D 盘固定路径。当前求解器针对这一重建模型的 16 个坐标，不是任意机器人自动导入器；更换机器人要重新提供关节、惯量、碰撞与任务映射。

## 启动

需要 Python 3.12、Node.js 20+；Blender 只在更新 .blend 时需要。

```sh
python -m venv .venv
# 在当前系统激活虚拟环境后：
python -m pip install -r requirements.txt
python run.py serve
```

浏览器访问 http://localhost:8765 。关闭一个重型工具后再开下一个。

```sh
python run.py view crouch
python run.py view jump --reference
python run.py simulate crouch --controller lqr
python run.py simulate single --controller lqr
python run.py simulate jump --controller lqr --push-acceleration 50
```

`view` 是已记录状态的回放；`simulate` 才会重新执行物理引擎与反馈控制。网站播放离线生成的真实状态，不在浏览器里运行 MuJoCo。

## 从动作库到机器人

原件为 HDM05 ASF 骨架＋120 Hz AMC 通道，转换为米制 BVH 后解码；当前任务特征采样为 30 Hz，机器人参考为 60 Hz 连续曲线，几何复查为 120 Hz。源时刻、根位姿、髋膝踝位置、膝屈伸、踝部速度、滑行方向和支撑意图均保留；接触意图由高度推断，不是测力台实测。高速动作后续宜提高特征解码采样率，不能把 120 Hz 几何复查等同于 120 Hz 动捕特征采样。

原四段：运行 `07-Retarget-Pipeline/scripts/extract-motion.mjs`，再 `python run.py fit`、`python run.py validate`，最后运行 `verify_web.mjs`。在 Blender 内或其后台执行 `update_blender.py -- hdm05-02` 更新动画。

复杂动作：

```sh
node 08-Physics-Motions/extract-complex.mjs
python 08-Physics-Motions/build_references.py
python run.py fit-complex
python run.py simulate crouch --controller lqr
python run.py simulate single --controller lqr
python run.py simulate jump --controller lqr --push-acceleration 50
python run.py export-web
```

处理顺序是 **原始动作任务 → 机器人机构 IK 种子 → 整段 C2 曲线拟合 → 120 Hz 几何复查 → 独立力矩控制与物理测试**。不是直接复制人体骨骼角度。`*-source-task-seed.json` 保留拟合前的机构参考；`*-reference.json` 保留任务分解、来源时刻、连续曲线和拟合报告；NPZ 存储时间、q/qdot/qddot 和支撑状态。

蹲起取轮滑跳跃的蓄力屈伸阶段并回到初始姿态，不冒充独立的深蹲动捕；单腿取真实轮滑单支撑片段并放慢；跳跃取官方标注的 `HDM_dg_07-01_06_120`。对称原地跳是将该片段的双腿特征按本机器人适配的实验变体，时间和幅度有调整。

## 物理测试的边界

浮动机身没有驱动器、角度锁或外部支撑力；只初始化一次状态，此后由引擎积分。控制层包含本地线性化 LQR、接触/摩擦 QP 实验和相位驱动力控制。它们不是原厂策略，也没有训练强化学习。

质量、惯量、摩擦与电机力矩是重建假设。保留髋转向 ±120°、侧摆 ±12°、髋屈伸 ±48°、膝 ±52° 的演示机械限位；浮动机身角度不当成机械限位。小范围关节屈伸意味着可用蹬伸行程有限。不能为了让跳跃成功，暗中放宽限位或直接抬升机身。

网站分别显示拟合目标和实际执行。某次短时跟踪通过，不代表完整平衡能力、抗扰性或实机可执行性。单腿、跳跃的失败记录也保留；以各次 `physicsReport` 为准。连续离地要求同时有轮地间隙与无轮地支撑力，不能把接触力抖动当成跳跃。

原几何检查采用 9 个 CAD 凸包包络、24 组非相邻部件；排除相邻装配和髋部近端 35 mm 轴承区域。采样没有穿透不等于连续时间完整网格无碰撞。

Unity 场景按当前任务暂缓。MuJoCo 独立完成本包的物理部分，不需要 Unity 许可证。

## 来源与许可

- [HDM05 官方动作列表](https://resources.mpi-inf.mpg.de/HDM05/others/index.html)，Müller et al. (2007)。ASF/AMC 经确切官方 URL 的 Internet Archive 快照取得，原始 URL、下载地址与校验值见来源清单。
- HDM05 原件与派生动作遵循 **CC BY-SA 3.0**。派生修改为机器人任务适配、平滑、重定时和约束拟合。保留各数据目录的署名与许可。
- Three.js 依其上游 MIT 许可使用；MuJoCo、SciPy、NumPy、OSQP 通过各自发行渠道安装并遵循原许可。本包不重新许可第三方数据和库。
- [Roadrunner 官方说明](https://rai-inst.com/resources/videos/meet-roadrunner-a-bipedal-wheeled-robot-for-multi-modal-locomotion/)与 [MuJoCo 文档](https://mujoco.readthedocs.io/en/stable/overview.html)。

不要把本包的假设参数写成厂商规格，也不要把物理回放标为浏览器实时物理。

新增 v0.4：见 [连续轮滑、折腿单轮与触地起身](14-Skating-Actions/README.md)。R 连续交替、T 折腿保持、Y 换支撑脚、G 触地/起身。


Terrain v0.5: [Sourced terrain adaptation and Unity](15-Terrain-Adaptation/README.md).


Reactive terrain v0.6: [Free control, local stepping and moving jumps](16-Terrain-Traversal/README.md).
