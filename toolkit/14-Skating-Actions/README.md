# 连续轮滑、折腿单轮与触地起身 · v0.4

新增五条拟合曲线，分别组成三种交互模式。继续使用“动作库任务提取 → 机器人任务 → 整段 C2 约束拟合 → 实际运行复查”的方法；没有放宽八个腿部驱动关节的机械限位。

| 按键 | 动作 | 再按 / 切换 |
|---|---|---|
| R | 连续左右交替滑行 | 在双轮换重心窗口平稳退出 |
| T | 一条腿折起，另一轮持续支撑滑行 | 放下悬空腿后退出 |
| Y | 选择另一条支撑腿 | 先回到双轮支撑，再折起另一腿 |
| G | 收腿、降低机身至触地保持 | 再按起身 |
| Esc / 停止 | 停止并退出当前模式 | 先完成安全恢复 |

R/T 默认缓慢前行，WASD 或点击目标可控制移动；原 F 朝向锁定、Q/E 转身和快速跳跃保留。跪坐期间停止平移与转身，其他全身动作排队到起身后执行。单轮是运动学支撑姿态，没有验证真实平衡控制。

## 数据与适配

**交替轮滑**：HDM05 `HDM_dg_07-01_01_120` 的 0–1.9 秒含真实的左右支撑转换。保留原 120 Hz 提取任务的归一坐标与源时间，不把一个单腿片段反复播放。左右足部抬升任务映射为机器人约 32 mm 的悬空轮间隙，再拟合周期三次 B 样条，边界 q/qdot/qddot 闭合。轮角和世界位置由控制器累计，循环不会把模型送回起点。

**折腿单轮**：分别取同一轮滑源中的右腿、左腿抬升段，以实际足部抬升曲线驱动进入姿态的任务时钟；用有界二次优化重新定时，使进度、速度、加速度连续，避免源数据变化过快导致运行时停顿。机器人目标为约 100 mm 的悬空轮间隙和更明显的折腿，按现有限位与 CAD 间隙求解，两侧独立拟合。保持阶段由交互控制时长，不重复伸回腿。静态重心任务基于重建惯量假设，不构成真实平衡证明。

**触地与起身**：从 Quaternius `Fixing_Kneeling` 提取髋下降节奏及支撑任务：0–0.70 秒下降、0.70–4.25 秒保持、4.25–5.20 秒起身。人体最大膝屈曲超过本模型限位，所以适配成“机身前倾收腿、机壳和双轮接地”的机器人姿态，未复制人体膝角、未把轮子穿进地面。机身俯仰是浮动机身姿态，不是新增驱动关节。另提取的 Sitting 动画作为座椅姿态对照，未冒充地面跪坐。

源码、原始任务、目标间隙、关节偏好、源时间、拟合曲线及报告都保留。`controller/skills.json` 为网页使用的数据；`outputs/*-tasks.json` 保留求解前的任务，`outputs/*.json` 保留拟合结果。

## 复现

从独立包根目录执行：

```sh
node toolkit/14-Skating-Actions/extract-ground.mjs sources/Quaternius-AnimationLibrary.glb
python toolkit/14-Skating-Actions/pose_feasibility.py single ground
python toolkit/14-Skating-Actions/fit_skills.py
node toolkit/14-Skating-Actions/check_skills.mjs
python toolkit/13-Interactive-Controller/audit_runtime.py --records-dir toolkit/14-Skating-Actions
node toolkit/13-Interactive-Controller/check_visual.mjs toolkit/14-Skating-Actions
python serve.py
```

原始轮滑任务截取保存在 `inputs/skating-cycle-120hz.json`，保留父任务的 SHA-256。更换机器人时必须重新提供其轴系、限位、轮径和碰撞模型，再重新拟合，不能直接套用当前姿态。

## 验证与边界

周期边界、连续多轮交替、折腿保持、两侧切换、触地保持、起身、滑行转向、模式组合及起身后跳跃均有测试。当前新增 8 组运行轨迹共 9,960 帧，原生 MuJoCo 几何复查覆盖 9 个凸包、24 组非相邻部件及原有装配排除范围。通过几何、侧滑与关节限位检查，测试中没有触发停顿保护。GLB 与原生模型轮心一致性另行检查。

这些是有限输入、平地、运动学验证，没有重力/力矩执行或真实摩擦和平衡保证。机壳接地也是几何任务，不是新增物理接触控制器。

HDM05 派生任务遵循 CC BY-SA 3.0，署名 Müller et al. (2007)；Quaternius 动画为 CC0。`inputs/sources.json` 对应四段 Quaternius 源任务，`inputs/HDM05-LICENSE-AND-ATTRIBUTION.txt` 对应轮滑数据。

资料：[HDM05 官方列表](https://resources.mpi-inf.mpg.de/HDM05/others/index.html)、[Quaternius 动作库](https://quaternius.com/packs/universalanimationlibrary.html)、[RAI 官方 Roadrunner 介绍](https://www.youtube.com/watch?v=9kae-UAME1U)。厂商没有在这些材料中提供本重建模型的确切轴系与关节限位。
