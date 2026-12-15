"""局部 ENU 坐标转换。

ASV-mini 中注释采用经纬度航点到局部 ENU 的近似投影：x 为 East，
y 为 North。本模块把这部分独立出来，便于后续接真实 GPS 航点或地图。
小范围路径跟踪（几十米到几公里）使用等距矩形近似足够稳定；如果未来
要跨更大范围，可以只替换本模块为 pyproj/UTM，不影响控制层。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence


EARTH_RADIUS_M = 6_371_000.0


@dataclass(frozen=True)
class GeoReference:
    """局部坐标系原点。

    Attributes:
        lat0: 原点纬度，单位 deg。
        lon0: 原点经度，单位 deg。
    """

    lat0: float
    lon0: float


def latlon_to_enu(
    points: Iterable[Sequence[float]],
    ref: GeoReference,
) -> list[tuple[float, float]]:
    """把经纬度航点转换为局部 ENU 坐标。

    输入点格式为 ``(lat, lon)``，输出为 ``(x_east, y_north)``，单位 m。
    """

    result: list[tuple[float, float]] = []
    lat0_rad = math.radians(ref.lat0)
    for lat, lon in points:
        d_lat = math.radians(lat - ref.lat0)
        d_lon = math.radians(lon - ref.lon0)
        avg_lat = 0.5 * (math.radians(lat) + lat0_rad)
        x_east = d_lon * EARTH_RADIUS_M * math.cos(avg_lat)
        y_north = d_lat * EARTH_RADIUS_M
        result.append((x_east, y_north))
    return result


def enu_to_latlon(
    points: Iterable[Sequence[float]],
    ref: GeoReference,
) -> list[tuple[float, float]]:
    """把局部 ENU 坐标近似反算为经纬度。

    反算时使用原点纬度修正经度比例，适合遥测回显和调试显示。
    """

    result: list[tuple[float, float]] = []
    lat0_rad = math.radians(ref.lat0)
    for x_east, y_north in points:
        lat = ref.lat0 + math.degrees(y_north / EARTH_RADIUS_M)
        lon = ref.lon0 + math.degrees(x_east / (EARTH_RADIUS_M * math.cos(lat0_rad)))
        result.append((lat, lon))
    return result
