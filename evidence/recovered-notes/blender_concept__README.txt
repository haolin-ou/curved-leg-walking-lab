# 弧形腿机器人 · Blender 结构造型草案

直接在本机 Blender 建模，按用户提供的奶白 / 淡紫机器人参考图制作。

- 主体高度按原版约 271.6 mm 建立，顶部环另计。
- 弧形大腿、小腿承力板与转轴均为独立对象；通过关节旋转展示收拢。
- 内部电机仅为尺寸与结构示意，尚未装配真实电机 CAD。
- 时间轴是姿态演示，不能作为行走或滚翻的动力学验证。原仿真文件保留。

## 查看

打开 output/curved_robot.blend。顶部 Scene 可切换单体动画与三姿态对照。
空格播放；第 1 / 30 帧站立，第 65 帧蹲伏，第 100 / 130 帧收拢，第 170 帧展开。
关节对象名称包含 J_，可旋转本地 Y 轴调整；左右腿分开控制。

## 输出

- output/standing.png：站立图。
- output/comparison.png：同一组零件的站立、蹲伏、收拢对照。
- output/side_structure.png：侧面结构图。
- output/robot.glb：站立状态的通用 3D 模型。
- output/verification.json：Blender 实测尺寸与对象信息。
- output/build.log：真实建模、导出和渲染日志。
- geometry.py 与 build_robot.py：可重复运行的本地建模源文件。

原设计只提供单张透视概念图，因此背面、内部空间及关节构造为本次解释性设计，不是对隐藏结构的精确还原。
