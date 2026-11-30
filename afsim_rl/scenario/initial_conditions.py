"""按 seed 确定性采样 1v1 初始态势，并渲染进单局场景文本。

依据 ``Doc/AFSIM强化学习设计文档.md`` §2.1 / §14.2：

| 参数 | 范围 |
|---|---|
| 初始间距 | 45–95 km，均匀采样 |
| 相对方位（红方相对蓝方的真方位） | 0–360° |
| 航向扰动（双方各自相对“指向对方”的偏置） | -30–30° |
| 初始高度 | 4000–10000 m，双方独立 |
| 初始空速 | 220–320 m/s，双方独立 |

蓝方起点固定为模板原点（插件以蓝方首帧位置为战场中心），红方按“距离 + 方位”放置；
整体几何随相对方位旋转，因此同时覆盖迎头、交叉与侧翼切入构型。

采样只依赖 ``random.Random(seed)``，同一 seed 在任何机器上得到同一初始态势；
AFSIM 的 ``random_seed`` 仍由 :class:`ScenarioRunManager` 单独注入。
"""

from __future__ import annotations

import math
import random
import re
from dataclasses import asdict, dataclass

EARTH_RADIUS_M = 6_371_000.0
ROUTE_LEG_M = 100_000.0
"""航路第二点沿初始航向前推的距离；插件从首步起逐步下发航向指令，第二点只决定初始航向。"""

DEFAULT_ORIGIN_LAT = 39.0
DEFAULT_ORIGIN_LON = 116.0


@dataclass(frozen=True)
class InitProfile:
    """初始态势采样范围（闭区间，单位见字段名）。"""

    name: str
    range_km: tuple[float, float]
    bearing_deg: tuple[float, float]
    heading_offset_deg: tuple[float, float]
    altitude_m: tuple[float, float]
    speed_mps: tuple[float, float]


INIT_PROFILES: dict[str, InitProfile] = {
    "design": InitProfile(
        name="design",
        range_km=(45.0, 95.0),
        bearing_deg=(0.0, 360.0),
        heading_offset_deg=(-30.0, 30.0),
        altitude_m=(4000.0, 10000.0),
        speed_mps=(220.0, 320.0),
    ),
}
FIXED_PROFILE = "fixed"
"""不改写模板初始态势（用于复现 spec v3 之前的固定开局实验）。"""

SUPPORTED_INIT_PROFILES = (FIXED_PROFILE, *INIT_PROFILES.keys())


@dataclass(frozen=True)
class PlatformInit:
    lat_deg: float
    lon_deg: float
    altitude_m: float
    speed_mps: float
    heading_deg: float


@dataclass(frozen=True)
class InitialConditions:
    profile: str
    seed: int
    range_km: float
    bearing_deg: float
    blue: PlatformInit
    red: PlatformInit

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def _wrap_360(angle_deg: float) -> float:
    return angle_deg % 360.0


def destination(lat_deg: float, lon_deg: float, bearing_deg: float, distance_m: float) -> tuple[float, float]:
    """球面大圆：从起点沿真方位前进 ``distance_m`` 后的经纬度。"""
    lat1 = math.radians(lat_deg)
    lon1 = math.radians(lon_deg)
    theta = math.radians(bearing_deg)
    delta = distance_m / EARTH_RADIUS_M
    lat2 = math.asin(math.sin(lat1) * math.cos(delta) + math.cos(lat1) * math.sin(delta) * math.cos(theta))
    lon2 = lon1 + math.atan2(
        math.sin(theta) * math.sin(delta) * math.cos(lat1),
        math.cos(delta) - math.sin(lat1) * math.sin(lat2),
    )
    return math.degrees(lat2), (math.degrees(lon2) + 540.0) % 360.0 - 180.0


def initial_bearing(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """球面大圆：点 1 指向点 2 的初始真方位（度，0–360）。"""
    lat1 = math.radians(lat1_deg)
    lat2 = math.radians(lat2_deg)
    dlon = math.radians(lon2_deg - lon1_deg)
    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    return _wrap_360(math.degrees(math.atan2(y, x)))


def great_circle_distance(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    lat1 = math.radians(lat1_deg)
    lat2 = math.radians(lat2_deg)
    dlat = lat2 - lat1
    dlon = math.radians(lon2_deg - lon1_deg)
    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def sample_initial_conditions(
    seed: int,
    profile: str | InitProfile = "design",
    origin: tuple[float, float] = (DEFAULT_ORIGIN_LAT, DEFAULT_ORIGIN_LON),
) -> InitialConditions:
    """由 seed 确定性采样双方初始态势。"""
    spec = INIT_PROFILES[profile] if isinstance(profile, str) else profile
    rng = random.Random(int(seed))
    range_km = rng.uniform(*spec.range_km)
    bearing = _wrap_360(rng.uniform(*spec.bearing_deg))
    blue_offset = rng.uniform(*spec.heading_offset_deg)
    red_offset = rng.uniform(*spec.heading_offset_deg)
    blue_alt = rng.uniform(*spec.altitude_m)
    red_alt = rng.uniform(*spec.altitude_m)
    blue_speed = rng.uniform(*spec.speed_mps)
    red_speed = rng.uniform(*spec.speed_mps)

    blue_lat, blue_lon = origin
    red_lat, red_lon = destination(blue_lat, blue_lon, bearing, range_km * 1000.0)
    red_to_blue = initial_bearing(red_lat, red_lon, blue_lat, blue_lon)

    return InitialConditions(
        profile=spec.name,
        seed=int(seed),
        range_km=round(range_km, 6),
        bearing_deg=round(bearing, 6),
        blue=PlatformInit(
            lat_deg=blue_lat,
            lon_deg=blue_lon,
            altitude_m=round(blue_alt, 3),
            speed_mps=round(blue_speed, 3),
            heading_deg=round(_wrap_360(bearing + blue_offset), 6),
        ),
        red=PlatformInit(
            lat_deg=red_lat,
            lon_deg=red_lon,
            altitude_m=round(red_alt, 3),
            speed_mps=round(red_speed, 3),
            heading_deg=round(_wrap_360(red_to_blue + red_offset), 6),
        ),
    )


def format_lat(lat_deg: float) -> str:
    return _format_dms(lat_deg, "n", "s")


def format_lon(lon_deg: float) -> str:
    return _format_dms(lon_deg, "e", "w")


def _format_dms(value: float, positive: str, negative: str) -> str:
    hemisphere = positive if value >= 0.0 else negative
    total_hundredths = round(abs(value) * 3600.0 * 100.0)
    degrees, rest = divmod(total_hundredths, 3600 * 100)
    minutes, hundredths = divmod(rest, 60 * 100)
    seconds = hundredths / 100.0
    return f"{degrees:d}:{minutes:02d}:{seconds:05.2f}{hemisphere}"


def _route_block(init: PlatformInit, indent: str) -> str:
    end_lat, end_lon = destination(init.lat_deg, init.lon_deg, init.heading_deg, ROUTE_LEG_M)
    point = f"altitude {init.altitude_m:.1f} m speed {init.speed_mps:.2f} m/s"
    return (
        f"{indent}route\n"
        f"{indent}   position {format_lat(init.lat_deg)} {format_lon(init.lon_deg)} {point}\n"
        f"{indent}   position {format_lat(end_lat)} {format_lon(end_lon)} {point}\n"
        f"{indent}end_route"
    )


def _rl_bridge_value(text: str, key: str) -> str:
    block = re.search(r"(?ms)^\s*rl_bridge\b(.*?)^\s*end_rl_bridge\b", text)
    if block is None:
        raise ValueError("scenario has no rl_bridge block")
    match = re.search(rf"(?m)^[ \t]*{re.escape(key)}[ \t]+(\S+)[ \t]*$", block.group(1))
    if match is None:
        raise ValueError(f"rl_bridge block has no {key!r} entry")
    return match.group(1)


def _render_platform(text: str, platform: str, init: PlatformInit) -> str:
    instance = re.search(
        rf"(?ms)^(?P<head>platform\s+{re.escape(platform)}\s+(?P<type>\S+)\s*\n)(?P<body>.*?)^end_platform\b",
        text,
    )
    if instance is None:
        raise ValueError(f"scenario has no platform block for {platform!r}")
    platform_type = instance.group("type")

    body = instance.group("body")
    body, heading_count = re.subn(
        r"(?m)^([ \t]*)heading[ \t]+\S+[ \t]+deg[ \t]*$",
        lambda m: f"{m.group(1)}heading {init.heading_deg:.4f} deg",
        body,
        count=1,
    )
    if heading_count != 1:
        raise ValueError(f"platform {platform!r} has no 'heading <x> deg' line")
    text = text[: instance.start("body")] + body + text[instance.end("body") :]

    type_block = re.search(
        rf"(?ms)^platform_type\s+{re.escape(platform_type)}\s+\S+\s*\n(?P<body>.*?)^end_platform_type\b",
        text,
    )
    if type_block is None:
        raise ValueError(f"scenario has no platform_type block for {platform_type!r}")
    type_body = type_block.group("body")
    type_body, route_count = re.subn(
        r"(?ms)^(?P<indent>[ \t]*)route\s*\n.*?^[ \t]*end_route\b",
        lambda m: _route_block(init, m.group("indent")),
        type_body,
        count=1,
    )
    if route_count != 1:
        raise ValueError(f"platform_type {platform_type!r} has no route block")
    return text[: type_block.start("body")] + type_body + text[type_block.end("body") :]


def render_initial_conditions(text: str, conditions: InitialConditions) -> str:
    """把初始态势写入场景：改写双方机型的 ``route`` 与平台实例的 ``heading``。

    受控方/对手平台名取自 ``rl_bridge`` 块的 ``platform`` 与 ``opponent_platform``
    （缺省时退回 ``target``）。模板结构不满足时抛 ``ValueError``，不静默跳过。
    """
    blue_name = _rl_bridge_value(text, "platform")
    try:
        red_name = _rl_bridge_value(text, "opponent_platform")
    except ValueError:
        red_name = _rl_bridge_value(text, "target")
    text = _render_platform(text, blue_name, conditions.blue)
    return _render_platform(text, red_name, conditions.red)
