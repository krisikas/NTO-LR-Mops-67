"""Repeat tower inspection directly from an MCAP without commanding the drone."""

import argparse
import json

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

from inspect_checkpoint1 import FRONT, VIEW_TOPIC, InspectionFrames, map_alias
from tower_vision import SCAN_VIEWS


def replay(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id="mcap"), ConverterOptions("", ""))
    buffer = Buffer(cache_time=reader.get_metadata().duration)
    buffer.set_transform_static(map_alias(), "NTO")
    frames = InspectionFrames(buffer)
    transforms = {
        "/tf": buffer.set_transform,
        "/tf_static": buffer.set_transform_static,
    }
    receivers = {
        FRONT + "/image_raw": frames.images.append,
        FRONT + "/camera_info": frames.intrinsics.append,
        "/aruco_tracker/pose": frames.aruco_poses.append,
        VIEW_TOPIC: lambda msg: frames.select_view(msg.data),
    }
    required = receivers.keys() | transforms.keys()
    types = {
        topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()
        if topic.name in required
    }
    missing = required - types.keys()
    if missing:
        raise ValueError(f"В записи отсутствуют топики: {', '.join(sorted(missing))}")

    # Load the recorded transform history first so interpolation is independent of DDS arrival order.
    reader.set_filter(StorageFilter(topics=list(transforms)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        for transform in deserialize_message(data, types[topic]).transforms:
            transforms[topic](transform, "rosbag")

    reader.set_filter(StorageFilter(topics=list(receivers)))
    reader.seek(0)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        receivers[topic](deserialize_message(data, types[topic]))
        if frames.view in SCAN_VIEWS:
            frames.process_image()
    return frames.inspector.report()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    args = parser.parse_args()
    report = replay(args.bag)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["rear_confirmed"] or not all(len(view) == 4 for view in report["views"].values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
