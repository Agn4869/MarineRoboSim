<h1 align="center">MarineRoboSim</h1>

<p align="center">用 Python 或 Simulink 模拟船舶运动，也可以接入自己的 FMU。</p>

<p align="center"><a href="docs/model/">船模说明</a>　 · 　<a href="docs/protocol/">通信协议</a>　 · 　<a href="https://agn4869.github.io/MarineRoboLab/simulation.html">航迹回放</a></p>

[![教学艇的平面轨迹和艏摇角速度，阴影表示打舵、外部扰动和倒斗动作](cover.svg)](docs/model/)

<a id="先跑一条船"></a>

## 复现一次转向

教学艇从静止开始，朝北加速。第 9 秒打舵，船向东转。右图的三段阴影依次对应打舵、施加扰动和放下倒斗。整个过程持续 60 秒，采用虚构的教学参数。

**Python**　示例使用 NumPy 和 Fossen 的 Python Vehicle Simulator。在仓库根目录执行以下命令。如果相邻目录中已有 PythonVehicleSimulator，跳过第一行。

```bash
git clone --depth 1 https://github.com/cybergalactic/PythonVehicleSimulator.git ../PythonVehicleSimulator
python -m pip install numpy matplotlib
python python/usv_demo.py
```

打开 `demo_output/pvs.png` 查看曲线，逐时刻的状态保存在 `demo_output/pvs.csv`。

**Simulink**　在 MATLAB 中进入 [simulink](simulink/) 目录，执行 `run_demo`。两个版本使用相同的操纵序列。Simulink 模型已完成静态检查，尚未在 MATLAB 中验证。[对照两端输出](docs/model/)

## 回放无人艇路径跟踪

装好 NumPy 和 Matplotlib 后，可用 [asv_demo.py](python/asv_demo.py) 查看本地航迹、纵横向速度、艏摇角速度和舵角。

```bash
python python/asv_demo.py --csv path/to/track.csv
```

CSV 首行须为 `time_s,x_m,y_m,surge_m_s,sway_m_s,yaw_rate_rad_s,rudder_rad`。保留输入的局部坐标，时间严格递增。每次运行覆盖本地 `demo_output/asv.png` 和 `demo_output/asv.csv`。

已有可信的仿真工程时，可用 `--source ../my-asv` 替代 `--csv`。程序会在该目录执行 `python examples/export_asv.py <临时 CSV 路径>`，可追加 `--lab ../MarineRoboLab` 让适配器在导出前校验动力学。适配器及其依赖由外部工程提供。

## 接入自己的 FMU

仓库不分发 FMU。先检查模型的 FMI 版本、协同仿真支持和 18 个必需变量。

```bash
python -m pip install -r python/requirements.txt
python python/check_model.py path/to/ship.fmu
```

检查程序只读取模型描述。运行前还需确认平台、单位和坐标系。教学艇的端口与 FMU 运行器不同，无法直接替换。

| 运行器 | 通信方式 |
| --- | --- |
| [Python](python/) | MQTT |
| [C++ · Windows x64](cpp/) | MQTT、UDP，支持 WGS-84 坐标转换 |

[本地数据目录](data/) · [跨项目接口约定](https://github.com/Agn4869/MarineRoboLab/blob/main/docs/integration.md)

与 MarineRoboStudio 的端到端通信尚未验证。

---

[控制算法](https://github.com/Agn4869/MarineRoboLab) · [三维显示](https://agn4869.github.io/MarineRoboLab/simulation.html#display) · [机器人模型](https://github.com/Agn4869/MarineRoboAssets)
