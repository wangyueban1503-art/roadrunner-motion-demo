> 后续更新：已取得并试用HDM05真实平地轮滑数据。最新成果见 SKATING-TRIALS.md。以下为先前纠正记录。

# 轮滑参考纠正（2026-12-05）

## 纠正
此前 CMU 134 系列是滑板，05 系列是舞蹈。两者均已从网页有效动作目录撤下，旧资料保留用于追溯，不作为轮滑适配依据。先前“6段生成预览”只代表那组数据能被读取，不代表轮滑动作正确。

## 已实际取得的数据
OptiTrack 官方 SIGGRAPH 2013 视频描述明确提供 roller skater 动捕下载。已从厂商现用 S3 静态资源位置下载原始 ZIP，含 Estro Jen 的 BVH、FBX、C3D。
原视频：https://www.youtube.com/watch?v=HhJ89ZxyVz8
可用下载：https://s3.amazonaws.com/optitrack-static/media/sample-data/siggraph-2013-sample-data.zip
原始文件和校验值见本目录 source-manifest.json。
注意：这是真实轮滑 U 池样本，不是平地花样轮滑。坡面/腾空部分不能压平后冒充正确机器人动作。当前只用于本地研究与读取验证，未上传数据副本，网页链接厂商原始文件。

## 对题的研究与数据筛选
1. Learning Roller-Skating Motions of Humanoid Robots Based on Adversarial Motion Priors，https://cyk579.github.io/Roller-Skating/ ，https://arxiv.org/abs/2607.10815 。研究 Pump Glide 和 Push Glide，分别使用轮滑动捕与控制策略；公开页面存在演示与方法，但未找到公开动作轨迹下载，不能称为已取得开源动作库。论文使用多轮被动轮滑鞋，与本项目单轮腿的结构不同，不能直接套用策略。
2. SKATER（v2），https://arxiv.org/html/2601.04948v2 。研究单排轮葫芦步，重点是持续滚动接触、双腿开合、轮轴方向侧滑约束与支撑稳定。v2 明确为无动捕参考的强化学习方法，不是可下载人体动捕数据库。
3. FS-Jump3D，https://github.com/ryota-skating/FS-Jump3D 。提供真实花滑3D姿态和视频，CC BY-NC-SA 4.0；主任务是跳跃，不适合替代平地连续轮滑。不作为主要移动动作来源。

## 模型与方法需要同步纠正
轮滑动作必须结合轮子朝向、接触点速度、支撑切换和重心控制求解。只提取屈膝/抬腿并在事后报告侧滑，不能构成可执行轮滑动作。需要把支撑轮侧向速度约束放进轨迹求解，并联合髋关节转向、膝屈伸、机身路径和平衡。单轮腿与多轮轮滑鞋的支撑几何及驱动方式还需分别处理。真实髋旋转轴、关节限位、质量惯量缺少确认，不能用演示配置当厂家参数。

## 当前交付状态
已经取得并保存真实轮滑动捕原件、撤下错误来源，并保留网页模型导入/BVH导入和地面移动入口。尚未交付经过轮地约束与动力学验证的新轮滑动作，不应将旧滑板动作换名继续使用。
