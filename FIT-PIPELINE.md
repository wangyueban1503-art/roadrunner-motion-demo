# 轮滑动捕到轮腿机器人：本次更新

本目录保存实际处理脚本、统一模型、参数轨迹、Blender 动画和检查结果。原模型与上次文件保留。网页采用相同的连续曲线。

## 数据是什么

主参考是 HDM05 的 inline skating 原始动捕，包含转向、直滑、倒滑和转圈四段。原件是 ASF（骨架、轴系、自由度）和 AMC（120 Hz 逐帧通道），转为米制 BVH 后读取。C3D 是标记点数据，用于交叉检查坐标和单位。不是从 Instagram 视频识别出的三维动作，也不是机器人电机实测数据。

inputs/*.json 保留人体根轨迹、髋膝踝位置、支撑意图、滑行方向、原始时间以及机器人任务参考。outputs/*-parameters.npz 包含 time、q、qdot、qddot、contact。JSON 还含连续曲线、采样帧、角度、轮转量及检查报告。

q 的 16 个通道顺序见 model/robot-profile.json：机身 6 项姿态，加左右各 5 项：髋转向、髋侧摆、髋俯仰、膝俯仰、轮转。机身 6 项是位姿坐标，不是新增的六个电机。坐标为 MuJoCo 的 Z 向上，单位为米、弧度、秒。网页转换为 Y 向上。

## 已实际完成的处理

1. 统一网页、Blender 与 MuJoCo 的父子层级、轴向和关节顺序，修正原 MuJoCo 髋侧摆符号差异。髋转向仍为根据外观构造的演示轴，不能宣称符合厂商设计。
2. 用整段三次 B 样条优化替代逐帧姿态回退。同时拟合机器人任务参考、关节限位、速度、加速度、接地、轮轴侧滑与非相邻部件间距；必要时放慢整段动作。允许膝在现有正负限位内求解，不再强制同一弯曲分支。
3. MuJoCo 增加 9 个 CAD 凸包碰撞包络，检查 24 组非相邻部件，在 120 Hz 中间时刻复查；不是只检查轮心高度。相邻装配件与髋轴承 35 mm 装配区域排除，以免把正常装配重叠当碰撞。凸包是保守近似，不代表逐三角面全覆盖检查。
4. 网页直接求值连续曲线；Blender 将相同曲线精确转换为三次 Bezier 跨段；MuJoCo 读取同一轨迹。独立比较三处实际轮心位置，不仅比较参数文件。
5. 输出四个带关键帧及限位约束的 .blend 文件。未修改原始 .blend。

## 查看与重新运行

- 打开 outputs/Roadrunner-hdm05-07-checked.blend（转向），时间轴播放；其余 02 为直滑、04 倒滑、01 转圈片段。
- 双击 本地MuJoCo回放.bat，默认打开转向的运动学回放。关闭窗口后再打开 Blender，减轻电脑负担。
- 双击 动力学跟踪诊断.bat，运行无机身辅助的关节跟踪，结果保存到 outputs/hdm05-07-physics-rollout.json。它目前没有通过稳定平衡，不应拿它当成功的平衡控制器。
- Python 为 D:/Roadrunner-Tools/MuJoCo/venv/Scripts/python.exe，Blender 为 D:/blender4.4/blender.exe。脚本面向本机路径。
- 重新处理顺序：build_model.py → node extract-motion.mjs → optimize_motion.py 各片段 → validate_pipeline.py → verify_web.mjs → Blender 后台执行 update_blender.py -- 片段编号。网页更新前需复制输出轨迹到 assets/motions/processed。

## 检查结果与尚未解决的问题

详见 outputs/validation-summary.json。四段在本次包络与排除范围内没有检出地面/非相邻部件穿透，也没有关节越限；最大支撑间隙小于 0.4 mm。转向侧滑峰值约 3.3 mm/s，转圈片段仍有约 26.1 mm/s 的短时峰值。检查是离散 120 Hz 复查，不是连续时间碰撞证明，也不等于与原视频完全一致。

厂商的完整 URDF/MJCF、实际轴系、机械限位、质量、惯量、扭矩及摩擦参数还未取得。当前是外形重建模型和演示参数。无机身辅助的 PD 动力学诊断明显偏离参考，主动平衡未验证。单轮滑行、低姿滑行等复杂动作不能仅靠增加动画幅度实现。

下一步应先校准实际机构，再采用轮式非完整约束的接触时序优化/全身控制，结合质心、角动量、摩擦锥、轮矩和电机限制，最后训练或求解稳定跟踪控制器。人体动捕宜提供机身与支撑任务、节奏和风格，不应把人体踝部转角照搬成轮子转角。

新机器人导入网页只提供实时预览。要得到同等级检查，必须为它建立专用轴系、限位、碰撞几何、接触类型和物理参数，然后重新离线优化，不能直接复用本模型轨迹。

## 参考与许可

- 实际产品说明：https://rai-inst.com/resources/videos/meet-roadrunner-a-bipedal-wheeled-robot-for-multi-modal-locomotion/
- HDM05 原始动作分类：https://resources.mpi-inf.mpg.de/HDM05/others/index.html
- GMR：https://github.com/YanjieZe/GMR
- Mink：https://github.com/kevinzakka/mink
- MuJoCo 碰撞与约束：https://mujoco.readthedocs.io/en/stable/computation.html

GMR/Mink 是研究过的后续实现参考，本次没有安装它们或训练其控制策略。本次优化实际使用 SciPy 与 MuJoCo。HDM05 及其派生动作数据遵循 CC BY-SA 3.0，保留原始署名，变更为轮腿机器人重定向、平滑、重定时和约束拟合。OptiTrack 样本仅保留本地研究，没有在网页中再分发。
