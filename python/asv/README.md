# 无人艇路径跟踪

[MarineRoboSim](../../README.md) · [仿真入口](../asv_demo.py) · [回归测试](../test_asv_core.py)

从仓库根目录运行。使用 Python 3.10 或更高版本。

```bash
python -m pip install numpy matplotlib
python python/asv_demo.py
```

灰色虚线是规划航线，蓝线是艇的实际航迹。每次运行更新 `demo_output/asv.png` 和 `asv.csv`。两种模式的完整记录分别保存。

| 运行方式 | 模型和控制 | 记录 |
| --- | --- | --- |
| 默认 | surface，纵向推力和舵角，参考 Simulink 积分顺序 | surface.jsonl |
| 加 `--mini` | engineering，转速、舵角和倒斗，欧拉积分 | mini.jsonl |

默认用 ALOS 估计侧滑，航向 PID 根据罗盘反馈调舵。末段剩余纵向距离向下穿过 4 m 时结束。默认运行 1,739 步，末段横向偏差约 0.067 m。MiniASV 演示在 600 步时停止，未完成整条航线。两种模式的参数与输入不同。这里没有验证 MATLAB 逐步数值等价性。

## 换航线、改海流、检查误差

以下命令在上面的演示之后运行。第一条读取默认记录，第二条用 LOS、三段航线和新的流速生成一份单独的记录。

```bash
cd python
python -m asv.diagnostics --history ../demo_output/surface.jsonl --out ../demo_output/diagnostics
python -m asv.simulation --duration 150 --guidance LOS --waypoints "0,30;30,30;30,0" --current-speed 0.15 --current-direction 30 --n-disturb 0.01 --history ../demo_output/los.jsonl
```

打开 `diagnostic_summary.md` 查看是否完成航线、舵角饱和和速度异常。配套四张图展示航迹、运动状态、航向控制和路径误差。流速用 m/s，流向用度，艏摇扰动力矩用 N·m。此处的力矩输入用于默认 surface 模式。海流为常值，罗盘模型含偏置和采样噪声。

可在 [simulation.py](simulation.py) 中用 `SimulationConfig` 传入控制器与制导参数。模型系数支持局部覆盖。例如将 `{"m": 40.0}` 保存到仓库的 `data/local.json`，给第二条命令追加 `--coefficients ../data/local.json`。只填写 [models.py](models.py) 对应模型已有的字段。请自行检查物理合理性。`data/` 下的本地参数和 `demo_output/` 下的结果默认被 Git 忽略。

<a id="io"></a>
## 通信与校验

默认离线。给 `python -m asv.simulation` 追加选项即可启用相应接口。以下协议与 FMU 运行器各自独立。

| 接口 | 选项 | 范围 |
| --- | --- | --- |
| MQTT | `--mqtt-dry-run` 或 `--mqtt-host localhost` | 状态、控制及运行事件，联网需 paho-mqtt |
| UDP | `--udp-enable --udp-host 127.0.0.1 --udp-port 9000` | JSON 数据报 |
| DDS | `--dds-enable --dds-dry-run` | 离线记录，实际发布需 Cyclone DDS 和 Python 绑定 |
| TCP JSON-RPC | `--rpc-enable --realtime` | 默认 127.0.0.1:8765，支持快照、暂停、恢复和调整水流。无认证，仅限可信本机环境 |

UDP 和 TCP 测试使用本机回环，MQTT 与 DDS 仅验证离线消息。回到仓库根目录后，可选用 `python python/asv_demo.py --mini --lab ../MarineRoboLab` 检查 599 次速度更新。它仅比较纵荡、横荡和艏摇角速度，未校验两套坐标系的位姿转换。

<a id="csv"></a>
## 导入已有轨迹

从仓库根目录运行 `python python/asv_demo.py --csv path/to/track.csv`。首行为 `time_s,x_m,y_m,surge_m_s,sway_m_s,yaw_rate_rad_s,rudder_rad`。至少两行有限数值，时间严格递增，保留原局部坐标。

仍可用 `--source ../my-asv` 调用可信工程的 `examples/export_asv.py`。该选项会执行外部 Python 代码，内置仿真无需此选项。

## 模型出处

surface 的方程、公开系数和制导逻辑参考 [chuanstudyup/ASV-Path-Following-Simulation](https://github.com/chuanstudyup/ASV-Path-Following-Simulation/tree/c631ada6a33febb8d28e18acb5ca4a702266a4d2)（[Apache 2.0](LICENSE-APACHE-2.0)）。本项目将水平面方程和信号更新流程改写为 Python，加入可配置积分、通信和诊断。MiniASV 对照 [MarineRoboLab 的公开实现](https://github.com/Agn4869/MarineRoboLab/blob/3706b0f/src/simulation/simulation/dynamics/mini_asv_3dof.py)。
