#!/usr/bin/env python3
"""Convert a Phase-3A render folder (cam0/*.png + imu0.csv) into a ROS 2 bag with
/cam0/image_raw (sensor_msgs/Image mono8) + /imu0 (sensor_msgs/Imu), time-ordered.
Runs inside esvio:humble (has rosbags + Pillow + numpy).

    python3 folder_to_bag.py <render_dir> <out_bag_dir>
"""
import sys
import csv
import os
import numpy as np
from PIL import Image as PILImage
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

src, out = sys.argv[1], sys.argv[2]
ts = get_typestore(Stores.ROS2_HUMBLE)
Image = ts.types['sensor_msgs/msg/Image']
Imu = ts.types['sensor_msgs/msg/Imu']
Header = ts.types['std_msgs/msg/Header']
Time = ts.types['builtin_interfaces/msg/Time']
Vector3 = ts.types['geometry_msgs/msg/Vector3']
Quaternion = ts.types['geometry_msgs/msg/Quaternion']


def stamp(ns):
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def header(ns, frame):
    return Header(stamp=stamp(ns), frame_id=frame)


# gather events (ns, kind, payload) and write in time order
events = []
with open(os.path.join(src, "imu0.csv")) as f:
    for row in csv.reader(f):
        if row[0].startswith("#"):
            continue
        ns = int(row[0]); wx, wy, wz, ax, ay, az = map(float, row[1:7])
        events.append((ns, "imu", (wx, wy, wz, ax, ay, az)))
with open(os.path.join(src, "cam0.csv")) as f:
    for row in csv.reader(f):
        if row[0].startswith("#"):
            continue
        events.append((int(row[0]), "cam", row[1]))
events.sort(key=lambda e: e[0])

z9 = np.zeros(9, dtype=np.float64)
n_img = n_imu = 0
with Writer(out, version=8) as writer:   # version 8 = ROS2 Humble metadata
    c_img = writer.add_connection('/cam0/image_raw', Image.__msgtype__, typestore=ts)
    c_imu = writer.add_connection('/imu0', Imu.__msgtype__, typestore=ts)
    for ns, kind, payload in events:
        if kind == "imu":
            wx, wy, wz, ax, ay, az = payload
            msg = Imu(header=header(ns, "imu0"),
                      orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                      orientation_covariance=np.array([-1.0] + [0.0] * 8, dtype=np.float64),
                      angular_velocity=Vector3(x=wx, y=wy, z=wz), angular_velocity_covariance=z9.copy(),
                      linear_acceleration=Vector3(x=ax, y=ay, z=az), linear_acceleration_covariance=z9.copy())
            writer.write(c_imu, ns, ts.serialize_cdr(msg, Imu.__msgtype__)); n_imu += 1
        else:
            arr = np.asarray(PILImage.open(os.path.join(src, "cam0", payload)).convert("L"), dtype=np.uint8)
            h, w = arr.shape
            msg = Image(header=header(ns, "cam0"), height=h, width=w, encoding="mono8",
                        is_bigendian=0, step=w, data=arr.reshape(-1))
            writer.write(c_img, ns, ts.serialize_cdr(msg, Image.__msgtype__)); n_img += 1
print("[bag] wrote %d images + %d imu to %s" % (n_img, n_imu, out))
