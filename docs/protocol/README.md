# 仿真控制与状态消息

[MarineRoboSim](../../README.md) · [Python 运行器](../../python/) · [C++ 运行器](../../cpp/)

仿真端接收操纵指令，每个仿真步更新船舶状态。使用 MQTT 时，发送端和接收端应配置相同的主题。下表采用 Python 示例的默认值。

| 主题 | 方向 | 内容 |
| --- | --- | --- |
| `1234` | 控制端 → 仿真端 | 油门、舵角、倒斗百分比 |
| `4321` | 仿真端 → 显示端 | 经纬度、速度、航迹向与艏向等 |

Python 使用 [usv.yaml](../../python/config/usv.yaml)，C++ 使用 [usv.ini](../../cpp/config/usv.ini)。C++ 另支持 UDP，端口配置见 [UDP 示例](../../cpp/README.md#udp)。

[控制报文示例](../../cpp/README.md#控制报文-1234) · [状态字段对照](../../cpp/README.md#状态报文-4321)
