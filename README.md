# Roadrunner Motion Studio

[在线演示](https://wangyueban1503-art.github.io/roadrunner-motion-demo/?v=20261205-skating-trial3)

本轮已接入 HDM05 原始单排轮滑数据：直滑、倒滑、转向与转圈；按机器人自身关节、连杆几何与滚动约束进行运动学试算。支持 BVH / ASF+AMC 导入、带层级机器人 GLB+配置导入、关节轨迹导出和约束开关对照。

这是实验预览。髋转向为演示轴、真实机械参数尚待确认；转向存在较大跟踪误差，转圈的支撑接地检查未通过，主动平衡与接触动力学未验证。不能视作真实机器人可执行的控制器。

[本轮来源、方法、使用与检查边界](SKATING-TRIALS.md)

[HDM05数据许可与归属](assets/motions/hdm05/LICENSE-AND-ATTRIBUTION.txt) · [来源清单](assets/motions/hdm05/source-manifest.json) · [独立转换核查](assets/motions/hdm05/asfamc-independent-audit.json)

HDM05原始数据及改编动作遵循CC BY-SA 3.0。此前CMU滑板/舞蹈数据已从有效目录撤下，保留历史文件仅用于追溯。

本地用静态HTTP服务打开本目录即可运行；模型和Three.js均为本地资源。原有地面目标移动保留在“地面移动”标签。
