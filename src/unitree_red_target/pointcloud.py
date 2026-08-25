from __future__ import annotations

import math
import struct
from typing import Any, Dict, Iterator, Tuple


_DATATYPE_FORMAT: Dict[int, str] = {
    1: "b",   # INT8
    2: "B",   # UINT8
    3: "h",   # INT16
    4: "H",   # UINT16
    5: "i",   # INT32
    6: "I",   # UINT32
    7: "f",   # FLOAT32
    8: "d",   # FLOAT64
}


class PointCloudFormatError(ValueError):
    pass


def _field_map(message: Any) -> Dict[str, Any]:
    result = {field.name: field for field in message.fields}
    missing = [name for name in ("x", "y", "z") if name not in result]
    if missing:
        raise PointCloudFormatError("点云缺少字段: {}".format(", ".join(missing)))
    for name in ("x", "y", "z"):
        datatype = int(result[name].datatype)
        if datatype not in _DATATYPE_FORMAT:
            raise PointCloudFormatError("字段 {} 使用不支持的数据类型 {}".format(name, datatype))
    return result


def read_xyz_points(message: Any) -> Iterator[Tuple[float, float, float]]:
    """直接解析 sensor_msgs/PointCloud2，无需 sensor_msgs_py。

    支持有序/无序点云、行填充、大小端，以及 PointField 定义的常用数值类型。
    """
    fields = _field_map(message)
    endian = ">" if bool(message.is_bigendian) else "<"
    buffer = memoryview(bytes(message.data))
    point_step = int(message.point_step)
    row_step = int(message.row_step)
    width = int(message.width)
    height = int(message.height)
    if point_step <= 0 or row_step <= 0 or width < 0 or height < 0:
        raise PointCloudFormatError("PointCloud2 尺寸或步长无效")
    expected_minimum = row_step * height
    if len(buffer) < expected_minimum:
        raise PointCloudFormatError(
            "点云数据长度不足: data={} expected>={}".format(len(buffer), expected_minimum)
        )

    unpackers = {}
    for name in ("x", "y", "z"):
        field = fields[name]
        unpackers[name] = (
            struct.Struct(endian + _DATATYPE_FORMAT[int(field.datatype)]),
            int(field.offset),
        )

    for row in range(height):
        row_base = row * row_step
        for column in range(width):
            point_base = row_base + column * point_step
            values = []
            for name in ("x", "y", "z"):
                unpacker, offset = unpackers[name]
                if offset + unpacker.size > point_step:
                    raise PointCloudFormatError("字段 {} 超出 point_step".format(name))
                values.append(float(unpacker.unpack_from(buffer, point_base + offset)[0]))
            if all(math.isfinite(value) for value in values):
                yield values[0], values[1], values[2]
