# ![MarineRoboSim](cover.svg)

[MarineRoboLab](https://agn4869.github.io/MarineRoboLab/) · **MarineRoboSim** · [MarineRoboStudio](https://agn4869.github.io/MarineRoboLab/simulation.html#display) · [MarineRoboAssets](https://agn4869.github.io/MarineRoboLab/simulation.html#assets)

[**查看仿真与通信**](https://agn4869.github.io/MarineRoboLab/simulation.html) · [读懂海况扰动](https://agn4869.github.io/MarineRoboLab/research.html#sea)

船舶动力学仿真。可以直接跑公开的三自由度教学艇，也可以用已有的 C++ 或 Python 运行器接入自己的 FMU。

[跨仓库协作指南](https://github.com/Agn4869/MarineRoboLab/blob/main/docs/integration.md) 说明了模型、算法与三维展示如何分工，并列出坐标转换示例和联调检查步骤。后续更新见[算法库首页](https://github.com/Agn4869/MarineRoboLab)。
[模型与仿真数据](data/) 预留在 `data/`，本地数据默认不提交。


## 先跑一条船

两种入口使用同一组虚构参数和同一段 60 秒操纵。任选其一，无需 FMU、MQTT 或额外配置文件。

**Python / NumPy**　从本仓库根目录运行。首次使用时将 Fossen 的 [Python Vehicle Simulator](https://github.com/cybergalactic/PythonVehicleSimulator) 克隆到旁边。

```bash
git clone --depth 1 https://github.com/cybergalactic/PythonVehicleSimulator.git ../PythonVehicleSimulator
python -m pip install numpy matplotlib
python python/usv_demo.py
```

**Simulink**　在 MATLAB 中进入本仓库的 [simulink](simulink/) 目录，输入 `run_demo`。脚本打开 `mrs_demo.slx`、送入操纵信号并画图。模型已做静态检查，尚待 MATLAB 实跑验证。

结果保存在 `demo_output/`。[查看轨迹、信号单位和两端对照方法](docs/model/README.md)。

## 接入已有 FMU

[cpp/](cpp/) 支持 MQTT 与 UDP，[python/main.py](python/README.md) 支持 MQTT。参见[通信协议](docs/protocol/)。仓库不分发 FMU，教学模型的端口与旧运行器有差异，不能直接替换。

[算法与数值验证](https://github.com/Agn4869/MarineRoboLab) 可以使用其内置模型独立运行。MarineRoboStudio 负责三维展示，尚未通过本项目验证端到端连接。

### 检查模型接口

在仓库根目录运行，将路径替换为本地导出的 FMU。

```bash
python -m pip install -r python/requirements.txt
python python/check_model.py path/to/ship.fmu
```

检查工具和 Python 运行器共用同一套变量定义。工具读取模型描述，检查 FMI 2.0、Co-Simulation 支持及 18 个必需变量的名称和 Real 类型，并列出因果属性和单位。缺项时返回非零退出码。此步骤不会加载模型动态库或连接 MQTT。检查通过后仍需核对单位、坐标系、平台二进制和实际运行结果。

## 当前状态

C++ 版本已完成基础 FMU 调用、MQTT 通信、UDP 通信、mqtt编解码和 WGS-84 经纬度转换。
