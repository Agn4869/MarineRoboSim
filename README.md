# MarineRoboSim

[MarineRoboLab](https://agn4869.github.io/MarineRoboLab/) · **MarineRoboSim** · [MarineRoboStudio](https://agn4869.github.io/MarineRoboLab/simulation.html#display) · [MarineRoboAssets](https://agn4869.github.io/MarineRoboLab/simulation.html#assets)

船舶 FMU 仿真项目，提供 C++ 和 Python 两套相互独立的实现。

[跨仓库协作指南](https://github.com/Agn4869/MarineRoboLab/blob/main/docs/integration.md) 说明了模型、算法与三维展示如何分工，并列出坐标转换示例和联调检查步骤。后续更新见[算法库首页](https://github.com/Agn4869/MarineRoboLab)。

## 目录

- `cpp/`：C++ 仿真程序，支持 MQTT 和 UDP；
- `python/`：Python 版本，支持 FMU 调用和 MQTT 通信；
- `docs/protocol/`：通信协议说明；
- `docs/model/`：模型相关文件和说明。

## FMU 文件

本仓库负责船舶模型接入、状态输出与独立验证。当前未随仓库分发 .slx 或 .fmu 文件。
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
