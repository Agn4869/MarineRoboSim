# 三自由度教学艇的操纵响应

[MarineRoboSim](../../README.md)

[复现转向](../../README.md#复现一次转向) · [NumPy 船模](../../python/usv_demo.py) · [Simulink 模型](../../simulink/mrs_demo.slx) · [MATLAB 入口](../../simulink/run_demo.m)

这条教学艇只模拟纵荡、横荡和艏摇。舵、油门、倒斗和扰动的映射及动力学系数均为虚构示例，仅供学习和接口验证。实船预测需要单独辨识与验证。

## 先看一次操纵

![PVS 计算的东北平面轨迹和艏摇角速度](pvs.png)

左图蓝点为起点，橙点为终点。右图阴影依次对应打舵、施加负向艏摇扰动和放下倒斗。倒斗主要改变纵向速度，可在 CSV 的 `u` 列查看减速过程。

从静止、朝北开始，保持 57% 油门。9–26 秒给 32% 舵令，30–35 秒施加 −37% 扰动，44–50 秒给 68% 倒斗指令。区间含起点、不含终点。PVS 在 60 秒时到达北 53.33 m、东 51.09 m。

## 改哪里

- 想改操纵动作，编辑 Python 的 `stepInput(t)` 或 MATLAB 的 `run_demo.m` 开头。只跑一端时只改一处。对照时两边保持相同。
- 想改船模，Python 看 `USVDemo.acceleration`。Simulink 打开四个输入映射和计算三个加速度的 MATLAB Function 块。
- Python 直接使用 [Fossen PVS 主循环](https://github.com/cybergalactic/PythonVehicleSimulator/tree/85a47da8d861f715e217d1803539b8eb7fcfe5b6)（链接为测试版本）。`dynamics` 更新六维速度中的 `u, v, r`，PVS 更新位姿。第四个指令通道用来传入外部扰动。

## Simulink 端口

| 输入顺序 | 信号 | 单位与范围 |
| --- | --- | --- |
| 1 | Deltar | 舵令 −100% 到 100% |
| 2 | rpm | 油门 0% 到 100%，在模型内部换算转速 |
| 3 | butk | 倒斗 0% 到 100% |
| 4–7 | u_0、v_0、r_0、Yaw[rad]_0 | 初始纵向与横向速度 m/s、艏摇角速度 rad/s、航向 rad |
| 8 | disturbance | 艏摇扰动 −100% 到 100% |

11 个输出依次为纵向、横向速度 (m/s)，艏摇角速度 (rad/s)，北、东位置 (m)，艏摇角加速度 (rad/s²)，北、东速度 (m/s)，航迹角、航向角、侧滑角 (°)。位置采用北东地坐标，艇体采用前右下坐标。

旧 FMU 运行器使用 7 个输入，初始航向按度传递。接入前需处理第 8 个扰动输入，并明确换算航向单位。

## 对照两端

先运行 Python，再运行 MATLAB 的 `run_demo`。两个入口各自在 `demo_output/` 下写入 PNG 和 CSV。CSV 列顺序为 `t,north,east,yaw,u,v,r`，时间为秒，航向统一为连续弧度。步长 0.05 秒，共 1201 个采样点。

检测到 `pvs.csv` 时，MATLAB 脚本会检查时间轴，并要求三个速度分量各自的最大绝对差小于 `1e-6`（按各自 SI 单位）。PVS 用更新后的速度推进位姿，Simulink 的 ode1 用当前速度推进位姿，因此脚本另行报告最大轨迹偏差。这里给出的是验收方法，尚无 MATLAB 实跑结果。单独修改工况后，请移走旧的 `pvs.csv` 或同步重跑 Python。
