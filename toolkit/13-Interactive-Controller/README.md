# 可组合轮腿机器人动作库 · v0.3

本轮按顺序完成：扩充源动作与机器人阶段图；建立接触约束衔接与检查；接入统一自由操控。旧版 A/B 物理回放保留。主入口是网站根目录的 `interactive.html`。

## 1. 源动作、任务与阶段

原 7 段 HDM05 机器人拟合继续使用，新增从 Quaternius Universal Animation Library 的 GLB 节点动画以 120 Hz 提取 7 段人体任务，拟合成 8 段机器人动作：

| 源动画 | 机器人适配 |
|---|---|
| Idle_Loop | 待机微调参考 |
| Crouch_Fwd_Loop | 双轮滚动的低姿态移动 |
| Crouch_Idle_Loop | 双轮低姿态保持 |
| Jump_Start 的 0–0.1833 秒 | 接地的起跳准备，未将整段腾空当作准备 |
| Jump_Land | 落地缓冲姿态 |
| Jog_Fwd_Loop | 启动重心转移与速度任务，不冒充机器人跑步 |
| Walk_Loop | 减速恢复、缓速重心转移两种任务变体，不冒充人形走路 |

源数据保留髋膝踝世界位置、膝屈伸、足部速度、支撑假设、源时间及 SHA-256。人体步态改成滚动支撑任务，较大膝角重新映射到机器人允许范围。源腿角没有直接复制到机器人骨骼。新的整段有界三次 B 样条拟合联合考虑姿态偏好、轮地间隙、轮轴侧向速度、加速度与 CAD 非相邻部件碰撞；原生几何复查 120 Hz。

`controller/action-graph.json` 的跳跃为准备→起跳→空中→落地缓冲→恢复；单腿为进入→滑行→恢复；蹲起为进入→保持→恢复。不同源片段可以组合；连续的同一源时间区间保留连续推进。新全身动作进入最多 4 项队列，不能直接替换腾空片段。启动、停止使用新增适配动作，常规/倒滑/转向/转圈沿用轮滑来源。

## 2. 衔接与机器人约束

`controller/` 是可直接导入的 ESM 库，核心不依赖 Three.js；视觉适配器使用现有 Three.js r179。

- `scheduler.mjs`：数据驱动阶段与队列。
- `controller.mjs`：单一世界根节点、动作调度、Motion Matching、C2 惯性修正、三阶限加加速度跟踪。
- `geometry.mjs`：从 MuJoCo 编译模型导出的实际关节变换、轮胎几何、9 个 CAD 凸包的 GJK 距离与 24 组非相邻部件检查。
- `quintic.mjs`：同时匹配位置、速度、加速度的五次曲线。
- `pose-adapter.mjs`：同一关节值写入 GLB；机身位置由控制器唯一管理。
- `library.json`：15 段机器人姿态及 q/qdot/qddot、轮地任务、源时间、支撑阶段。

Motion Matching 在有足够剩余时间的双支撑窗口中查询，代价包含机器人姿态、速度、未来 0.2/0.4/0.7 秒运动任务和继续播放偏好；低姿态有单独候选过滤。它是小型特征检索器，不是训练得到的策略，也不是完整移植 Unreal 系统。搜索不能生成数据库不存在的动作。

运行时重新求解轮地高度任务，保留非支撑轮与腾空间隙；按轮轴限制侧向位移，允许沿滚动切线前进，轮角按实际行程累计。近似平行的轮轴约束使用带正则的软投影，避免病态方程制造巨大根位移；每步仍检查侧滑阈值。不把轮子锁成世界固定足点。最终还检查限位、地面和 CAD 自碰撞；必要时缩小步长或保持最近有效姿态。

C2 保证针对参考过渡曲线。连续跟踪限制加速度和加加速度；接触投影、边界限制或失败保护可能改变最终导数，因此实际输出也记录 q/v/a，并独立复查，不能仅凭曲线公式宣称所有输入都无限光滑。

## 3. 网页交互

- 点击场景后，WASD 相对镜头移动，Q/E 改身体朝向，空格请求跳跃，R 请求单腿滑，按住 C 蹲低。
- 蹲低滑条连续调整姿态；点击地面导航，手动移动覆盖导航。
- 单段下拉可查看全部 15 段；组合演示把移动、蹲低、跳跃、单腿滑放入同一控制流程。
- 窗口失焦会清键并暂停；镜头可跟随；可导出最后 100 秒左右的实际控制轨迹及 q/v/a。
- 浏览器以固定 120 Hz 子步检查，单帧最多推进 6 步；慢电脑降低模拟推进速度，不无限补算。

## 复现

项目目录与旧工具包共用模型、网格、依赖，不再次复制整个网站。独立 ZIP 带有可运行网页、编译模型、所需网格、新源任务与源 GLB。需要 Python（NumPy、SciPy、MuJoCo）与 Node.js；重建动作不用运行 Unity 或 Blender。

```sh
node toolkit/13-Interactive-Controller/extract-quaternius.mjs path/to/Quaternius-AnimationLibrary.glb
python toolkit/13-Interactive-Controller/fit_extra_actions.py
python toolkit/13-Interactive-Controller/build_library.py
node toolkit/13-Interactive-Controller/check_actions.mjs
node toolkit/13-Interactive-Controller/check_geometry.mjs
node toolkit/13-Interactive-Controller/check_runtime.mjs
python toolkit/13-Interactive-Controller/audit_runtime.py
node toolkit/13-Interactive-Controller/check_visual.mjs
python serve.py
```

在独立 ZIP 根目录运行。`serve.py` 输出本机访问地址，加 `--open` 自动打开浏览器。源码有 D 盘实验室布局与工具包布局两种定位方式。可选浏览器检查脚本当前针对 Windows Edge；服务显式提供 `.mjs` 的 JavaScript MIME。历史压缩轨迹可直接由审查脚本读取。

## 检查范围与许可

本次 7 组组合轨迹共 7,680 帧，含启动/转向/停止、横移、低姿态、跳跃排队、单腿和多目标导航。原生几何复查及浏览器操控结果见 `controller/validation.json`；97 组原生几何对照含 5 组碰撞，视觉轮心与原生模型差异约 5 nm（浮点一致性，不代表建模精度）。这些是有限测试，不能外推到任意输入组合。

当前仅平地运动学预览；没有运行重力、力矩或平衡控制。碰撞范围为 9 个凸包、24 对非相邻部件，沿用相邻装配和髋部近端 35 mm 排除。轴系、质量与电机参数仍是重建假设。

HDM05 及其派生动作遵循 CC BY-SA 3.0；Quaternius 源动画为 CC0。`inputs/sources.json` 保存原始下载地址、提交号、校验值及许可证据。源程序与混合数据分别许可，不能把整个库称为 CC0。未使用或发布 LAFAN1 的受限数据、模型权重。

更换机器人需要重新提供轴系、关节层级、限位、轮半径和碰撞模型，并重新拟合与检查。通用 FK/调度模块可以复用；当前离线拟合器针对这台 16 坐标重建机器人，不是任意 GLB/URDF 的自动适配器。
