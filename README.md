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

<a id="回放无人艇路径跟踪"></a>
## 跟踪一条六航点路线

安装 NumPy 和 Matplotlib 后，在仓库根目录运行。这个案例可独立离线使用，无需 FMU、MATLAB 或外部模型仓库。

```bash
python python/asv_demo.py
```

打开 `demo_output/asv.png` 比较规划航线和实际航迹。默认示例在海流和罗盘误差下运行，173.9 秒时满足末段切换条件，距终点仍有 3.95 米。加入 `--mini` 可切换到 60 秒转速控制示例。

[调整航点与扰动](python/asv/) · [查看控制与通信接口](python/asv/#io) · [回放自己的 CSV](python/asv/#csv)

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
