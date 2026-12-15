"""角度归一化工具。

艏向角使用 0~360 deg，艏向误差使用 -180~180 deg。内部动力学仍然
使用弧度，只有和控制器、遥测协议交互时才转换为角度。
"""

from __future__ import annotations

import math


def wrap_radians_pi(angle: float) -> float:
    """把弧度角归一化到 [-pi, pi)。"""

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def wrap_degrees_360(angle: float) -> float:
    """把角度归一化到 [0, 360)。"""

    return angle % 360.0


def wrap_degrees_180(angle: float) -> float:
    """把角度误差归一化到 [-180, 180)。"""

    return (angle + 180.0) % 360.0 - 180.0


def radians_to_degrees_360(angle: float) -> float:
    """弧度转角度，并按罗盘/显示习惯折算到 0~360 deg。"""

    return wrap_degrees_360(math.degrees(angle))


def degrees_to_radians(angle: float) -> float:
    """角度转弧度。"""

    return math.radians(angle)
