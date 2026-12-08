# 场景适配与大步幅轮滑 · v0.5

本轮将李和悦的五个场景接入现有网页，并在本机 Unity 2022.3.57f1c1 中生成四个可播放场景。保留原 A/B 对比和 R/T/Y/G 动作。

## 查看

打开网页 `interactive.html`，在“进入组员的场景”选择城市广场、森林、障碍场地、沙丘或人行道。

- 四个路线按钮分别演示上楼、下楼、森林坡面、人行道缓坡，按钮会从该路线起点开始。
- 楼梯使用组员原作中的三阶：每阶升高 28 mm，踏面约 0.4 m；不是普通住宅楼梯尺寸。
- 路线外 WASD / 点击地面移动，两轮独立采样高度，机身随坡面调整。方向输入可接管路线。
- R 连续交替滑行，T 折腿单轮，Y 换支撑腿，G 收腿触地 / 起身，空格跳跃，F 锁定朝向。
- 新 R 动作增加沿移动方向的前后轮位置任务，目标峰峰跨度 150 mm。通过进入阶段的 C2 幅度渐入，避免原叠加过渡在刚开始时超出髋关节范围。

**当前为运动学地形适配与已检查路线。** Unity 中有真实 MeshCollider 和 PhysX 地面查询，但关节轨迹是指定的参考播放；未完成重力下的力矩平衡控制。任意新楼梯的自动落点规划、所有障碍攀越、变形松沙接触和通用新机器人适配也未被这些测试证明。超出姿态或障碍检查范围时，自由移动会停止；不会把失败的物理录像当作能力。

## 数据如何进入机器人

楼梯输入来自 [Darmstadt stair ambulation dataset](https://tudatalib.ulb.tu-darmstadt.de/items/808072bb-c1d7-4abf-b373-db654e8d06b4)，CC BY 4.0，Grimmer 等，2023。机构原始下载包经过官方 MD5 与本地 SHA-256 校验，地址和哈希见 `inputs/stair-source-manifest.json`。Git 包保留提取任务和脚本，38 MB 原始包留在本地，避免重复上传。

该输入是处理后的群体平均楼梯步态，不是原始左右脚标记点。髋膝角、段角、CoM 代理和支撑时长来自数据；相对髋踝任务由测量段角经单位两连杆前向运动学推导，左右半周期与逐帧接触为推断。原始人体角度不会直接写入机器人关节。

实际过程：

1. 提取上 / 下楼支撑比例、抬升形状和前后任务；普通轮滑继续取 HDM05 足相对髋运动沿根运动方向的投影。
2. 读取实际场景：可行走网格、解析高度与法向、可跨物体、不可跨障碍。导出与 Unity 相同的网格 / 碰撞面。
3. 为小台阶规划“滚动接近 → 第一轮摆过阶沿 → 换支撑 → 第二轮摆过 → 滚动前进”。摆轮跨边前先抬高，落点离阶沿约 105 mm。支撑轮可沿滚动方向前进，轮角连续累计。
4. 在机器人现有限位中，求解根高度、俯仰、侧倾、髋与膝，使轮心位置和法向间隙满足任务。机身俯仰 / 侧倾不是新电机自由度。坡面机身倾角是姿态任务，不能冒充真实重心平衡控制。
5. 使用连续世界高度连接起落点，避免“地面高度 + 抬升”在竖直阶沿处产生跳变。下楼源抬升回零较早，因此把测量抬升峰重新对齐到越过阶沿的时刻，并保留源参数及适配代码。
6. 用同一条三次 Hermite q/v 曲线在网页与 Unity 播放，在 120 Hz 插值样本中检查关节限位、CAD 凸包、自碰、场景 / 阶沿、支撑间隙和侧滑。

轮腿接触规划参考 [Jelavic 等，2021](https://arxiv.org/abs/2104.04247)：先给可行配置与接触时序，再优化滚动与地形约束。这里实现的是限定场景参考轨迹和几何检查，不是该论文完整的在线规划器。

## 文件

| 文件 | 用途 |
|---|---|
| `inputs/stair-source-tasks.json` | 上 / 下楼源任务、源时间、测量与推断标签 |
| `inputs/extract-stair-source.py` | 从机构 MAT / ZIP 提取任务 |
| `fit_terrain.py` | 原生机器人 IK、接触路线、世界高度摆轮 |
| `fit_stride.py` | HDM05 前后任务 + 抬升适配大步幅周期 |
| `export-scenes.html` / `export_scenes.py` | 原场景网格、解析采样和障碍共享导出 |
| `audit_terrain.py` | 插值后的原生场景几何检查 |
| `check_stride.mjs` / `check_modes.mjs` | 新周期与原动作组合运行检查 |
| `terrain-audit.json` / `native-audit.json` | 路线 / 大步幅运行的独立原生报告 |
| `mode-native-audit.json` / `mode-tests.json` | 模式组合回归 |
| `unity/TerrainUnityCheck.json` | Unity / 原生轮心对照与地形射线检查 |
| `../skill/wheeled-motion-retarget/` | 可复用流程与地形经验 |

网页运行文件在仓库根 `controller/`、`controller/scenes/`、`assets/terrain/`，不要另外复制网站目录作为新权威版本。Unity 源工程与重建脚本在 `unity/`；生成工程通过单独 ZIP 交付，以免将 Library、导入缓存和大量重复网格提交进 Git。

## 复现

独立库根目录安装 `requirements.txt` 后：

```sh
python toolkit/15-Terrain-Adaptation/fit_terrain.py
python toolkit/15-Terrain-Adaptation/audit_terrain.py
python toolkit/15-Terrain-Adaptation/fit_stride.py
node toolkit/15-Terrain-Adaptation/check_stride.mjs
python toolkit/13-Interactive-Controller/audit_runtime.py --records-dir toolkit/15-Terrain-Adaptation
node toolkit/15-Terrain-Adaptation/check_modes.mjs
python toolkit/13-Interactive-Controller/audit_runtime.py --records-dir toolkit/15-Terrain-Adaptation --records mode-records.json.gz --report mode-native-audit.json
python serve.py
```

`fit_stride.py` 先输出候选数据，验证通过后才替换 `controller/skills.json` 内的 alternate；`build_release.py` 要求所有报告通过，不会自行将候选标为通过。原始 MAT 提取需要按 manifest 下载原包到 inputs，再运行提取脚本。

## Unity 与坐标

本地工程：`D:/Roadrunner-IROS-Lab/09-Unity-MuJoCo`。打开 `Assets/Scenes/stairs-up.unity` 等场景后播放即可；`TerrainReferencePlayer` 控制 q 的参考回放。菜单 `Robot Motion / Build sourced terrain previews` 重新生成四个场景。

原生 MuJoCo 为 `[x,y,z]` / Z-up，网页映射 `[x,z,-y]`；安装的 MuJoCo Unity 插件映射 `[x,z,y]`。所以原场景导入 Unity 时镜像 Z 并翻转三角面绕序。轮心对照使用原生模型导出的独立 wheelWorld，防止“内部自己对自己比较”掩盖坐标错误。

Unity 项目已经补齐 terrain / terrainphysics / imageconversion 内置模块。Windows 中文临时路径导致插件原生 XML 保存失败时，改用带资源路径的 `ImportString`；仅清理本次生成的 `Assets/Local/MjImports/RoadrunnerTerrain-*` 对应子目录，避免重复导入名称冲突。

## 验证范围与署名

报告里的通过只针对有限路线 / 输入。地形检查使用原始解析高度导出的网格 / 高度场及障碍 AABB；旋转 / 不规则物体的 AABB 是保守近似。原模型的 9 个 CAD 凸包、24 组非相邻部件和既有装配排除范围保持不变。高度场不依赖不可靠的 `mj_geomDistance` 有符号结果，组合原生接触流形、轮法向间隙与凸包顶点查询。

场景原作：[lilykko/kk](https://github.com/lilykko/kk)，项目组授权复用；仓库没有明确公开许可证，不将其重新标为 MIT / CC0。HDM05 派生轮滑任务遵循 CC BY-SA 3.0，保留原署名。Darmstadt 派生楼梯任务为 CC BY 4.0。MuJoCo Unity 插件保留 Apache 2.0。机器人仍为原视频外观重建，厂商的完整轴系、惯量和电机规格没有得到确认。
