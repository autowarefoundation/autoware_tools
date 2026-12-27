#!/usr/bin/env python3
"""Make two small ROS 2 CDR MCAPs with a moving point cloud and TF."""

import argparse
import math
from pathlib import Path
import struct

from mcap.writer import Writer


class Cdr:
    def __init__(self):
        self.data = bytearray(b"\x00\x01\x00\x00")

    def add(self, fmt, *values):
        size = struct.calcsize("<" + fmt)
        alignment = min(size, 8)
        self.data.extend(b"\x00" * (-(len(self.data) - 4) % alignment))
        self.data.extend(struct.pack("<" + fmt, *values))

    def string(self, value):
        raw = value.encode() + b"\x00"
        self.add("I", len(raw))
        self.data.extend(raw)

    def byte_array(self, value):
        self.add("I", len(value))
        self.data.extend(value)

    def stamp(self, ns, frame):
        self.add("I", ns // 1_000_000_000)
        self.add("I", ns % 1_000_000_000)
        self.string(frame)


TF_SCHEMA = """std_msgs/Header header
string child_frame_id
geometry_msgs/Transform transform
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/Transform
geometry_msgs/Vector3 translation
geometry_msgs/Quaternion rotation
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
"""

POINT_SCHEMA = """std_msgs/Header header
uint32 height
uint32 width
sensor_msgs/PointField[] fields
bool is_bigendian
uint32 point_step
uint32 row_step
uint8[] data
bool is_dense
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: sensor_msgs/PointField
string name
uint32 offset
uint8 datatype
uint32 count
"""


def tf(ns, moving):
    c = Cdr()
    c.add("I", 1)
    c.stamp(ns, "map")
    c.string("base_link")
    for v in (moving, 0, 0, 0, 0, 0, 1):
        c.add("d", v)
    return bytes(c.data)


def cloud(ns, moving):
    points = bytearray()
    for i in range(280):
        angle = i * math.pi * (3 - math.sqrt(5))
        z = 1 - 2 * (i + 0.5) / 280
        radius = math.sqrt(1 - z * z)
        points.extend(
            struct.pack(
                "<fff",
                moving + 0.9 * radius * math.cos(angle),
                0.9 * radius * math.sin(angle),
                1.3 + 0.9 * z,
            )
        )
    c = Cdr()
    c.stamp(ns, "map")
    c.add("I", 1)
    c.add("I", 280)
    c.add("I", 3)
    for i, name in enumerate(("x", "y", "z")):
        c.string(name)
        c.add("I", i * 4)
        c.add("B", 7)
        c.add("I", 1)
    c.add("B", 0)
    c.add("I", 12)
    c.add("I", len(points))
    c.byte_array(points)
    c.add("B", 1)
    return bytes(c.data)


def write_part(path, indexes, start_ns):
    with path.open("wb") as out:
        writer = Writer(out)
        writer.start(profile="ros2", library="lichtblick-test-fixture")
        tf_schema = writer.register_schema(
            name="tf2_msgs/msg/TFMessage",
            encoding="ros2msg",
            data=(
                "geometry_msgs/TransformStamped[] transforms\n"
                + "================================================================================\n"
                + "MSG: geometry_msgs/TransformStamped\n"
                + TF_SCHEMA
            ).encode(),
        )
        pc_schema = writer.register_schema(
            name="sensor_msgs/msg/PointCloud2", encoding="ros2msg", data=POINT_SCHEMA.encode()
        )
        tf_ch = writer.register_channel(topic="/tf", message_encoding="cdr", schema_id=tf_schema)
        pc_ch = writer.register_channel(
            topic="/points", message_encoding="cdr", schema_id=pc_schema
        )
        static_ch = writer.register_channel(
            topic="/tf_static", message_encoding="cdr", schema_id=tf_schema
        )
        for index in indexes:
            ns = start_ns + index * 100_000_000
            moving = -3 + 6 * index / 40
            if index == 0:
                writer.add_message(
                    channel_id=static_ch, log_time=ns, publish_time=ns, data=tf(ns, 0)
                )
            writer.add_message(channel_id=tf_ch, log_time=ns, publish_time=ns, data=tf(ns, moving))
            writer.add_message(
                channel_id=pc_ch, log_time=ns, publish_time=ns, data=cloud(ns, moving)
            )
        writer.finish()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("."))
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    start_ns = 1_700_000_000_000_000_000
    write_part(args.output_dir / "part1.mcap", range(21), start_ns)
    write_part(args.output_dir / "part2.mcap", range(21, 41), start_ns)
    print("Created 4-second /tf, /tf_static, /points test bags")


if __name__ == "__main__":
    main()
