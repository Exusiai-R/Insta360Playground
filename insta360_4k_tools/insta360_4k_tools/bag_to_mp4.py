#!/usr/bin/env python3

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CompressedImage


def parse_args():
    parser = argparse.ArgumentParser(
        description="Convert Insta360 ROS2 4K H.264 compressed bag data to dual-fisheye and equirectangular MP4 files."
    )
    parser.add_argument("bag", type=Path, help="Path to a ROS2 bag directory.")
    parser.add_argument(
        "-t",
        "--topic",
        default="/dual_fisheye/image/compressed",
        help="Compressed H.264 topic to extract.",
    )
    parser.add_argument(
        "-o",
        "--output-dir",
        type=Path,
        default=None,
        help="Output directory. Defaults to <bag>/mp4.",
    )
    parser.add_argument("--fps", type=float, default=30.0, help="Output MP4 frame rate.")
    parser.add_argument("--width", type=int, default=3840, help="Dual-fisheye input width.")
    parser.add_argument("--height", type=int, default=1920, help="Dual-fisheye input height.")
    parser.add_argument("--equirect-width", type=int, default=3840, help="Equirectangular output width.")
    parser.add_argument("--equirect-height", type=int, default=1920, help="Equirectangular output height.")
    parser.add_argument(
        "--v360-extra",
        default="",
        help="Extra FFmpeg v360 options, for example 'yaw=180:pitch=0:roll=0'.",
    )
    parser.add_argument(
        "--encoder",
        default="libx264",
        help="FFmpeg encoder for generated equirectangular MP4. Use h264_v4l2m2m if available.",
    )
    parser.add_argument("--crf", type=int, default=18, help="CRF for libx264 equirectangular encoding.")
    parser.add_argument("--preset", default="veryfast", help="Preset for libx264 equirectangular encoding.")
    parser.add_argument("--keep-h264", action="store_true", help="Keep the extracted raw .h264 file.")
    parser.add_argument("--dual-only", action="store_true", help="Only generate dual-fisheye MP4.")
    parser.add_argument("--equirect-only", action="store_true", help="Only generate equirectangular MP4.")
    parser.add_argument("--overwrite", action="store_true", help="Overwrite existing output files.")
    return parser.parse_args()


def find_storage_id(bag_path: Path) -> str:
    if list(bag_path.glob("*.mcap")):
        return "mcap"
    if list(bag_path.glob("*.db3")):
        return "sqlite3"
    raise RuntimeError(f"Cannot find .mcap or .db3 storage files under {bag_path}")


def make_reader(bag_path: Path) -> rosbag2_py.SequentialReader:
    storage_id = find_storage_id(bag_path)
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader.open(storage_options, converter_options)
    return reader


def topic_types(reader: rosbag2_py.SequentialReader) -> dict[str, str]:
    return {topic.name: topic.type for topic in reader.get_all_topics_and_types()}


def extract_h264(bag_path: Path, topic: str, h264_path: Path) -> tuple[int, int | None, int | None]:
    reader = make_reader(bag_path)
    types = topic_types(reader)
    if topic not in types:
        available = "\n".join(sorted(types))
        raise RuntimeError(f"Topic {topic!r} not found in bag. Available topics:\n{available}")
    if types[topic] != "sensor_msgs/msg/CompressedImage":
        raise RuntimeError(f"Topic {topic!r} has type {types[topic]!r}, expected sensor_msgs/msg/CompressedImage")

    msg_type = get_message(types[topic])
    count = 0
    first_stamp = None
    last_stamp = None

    with h264_path.open("wb") as output:
        while reader.has_next():
            current_topic, data, timestamp = reader.read_next()
            if current_topic != topic:
                continue

            msg = deserialize_message(data, msg_type)
            if not isinstance(msg, CompressedImage):
                continue
            if msg.format.lower() != "h264":
                continue
            if not msg.data:
                continue

            output.write(bytes(msg.data))
            count += 1
            first_stamp = timestamp if first_stamp is None else first_stamp
            last_stamp = timestamp

    return count, first_stamp, last_stamp


def run_ffmpeg(command: list[str]):
    print("+ " + " ".join(str(part) for part in command))
    subprocess.run(command, check=True)


def build_v360_filter(args) -> str:
    options = [
        "input=dfisheye",
        "output=equirect",
        f"w={args.equirect_width}",
        f"h={args.equirect_height}",
        "interp=line",
    ]
    if args.v360_extra:
        options.extend(part for part in args.v360_extra.split(":") if part)
    return "v360=" + ":".join(options)


def remux_dual_fisheye(h264_path: Path, output_path: Path, fps: float, overwrite: bool):
    command = ["ffmpeg", "-hide_banner"]
    if overwrite:
        command.append("-y")
    else:
        command.append("-n")
    command += [
        "-fflags",
        "+genpts",
        "-r",
        str(fps),
        "-i",
        str(h264_path),
        "-c:v",
        "copy",
        "-movflags",
        "+faststart",
        str(output_path),
    ]
    run_ffmpeg(command)


def encode_equirect(h264_path: Path, output_path: Path, args):
    vf = build_v360_filter(args)
    command = ["ffmpeg", "-hide_banner"]
    if args.overwrite:
        command.append("-y")
    else:
        command.append("-n")
    command += [
        "-fflags",
        "+genpts",
        "-r",
        str(args.fps),
        "-i",
        str(h264_path),
        "-vf",
        vf,
        "-c:v",
        args.encoder,
    ]
    if args.encoder == "libx264":
        command += ["-preset", args.preset, "-crf", str(args.crf)]
    command += [
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(output_path),
    ]
    run_ffmpeg(command)


def main():
    args = parse_args()
    if args.dual_only and args.equirect_only:
        print("--dual-only and --equirect-only cannot be used together", file=sys.stderr)
        return 2

    if shutil.which("ffmpeg") is None:
        print("ffmpeg not found in PATH", file=sys.stderr)
        return 2

    bag_path = args.bag.expanduser().resolve()
    if not bag_path.is_dir():
        print(f"Bag path does not exist or is not a directory: {bag_path}", file=sys.stderr)
        return 2

    output_dir = args.output_dir.expanduser().resolve() if args.output_dir else bag_path / "mp4"
    output_dir.mkdir(parents=True, exist_ok=True)

    base_name = bag_path.name
    h264_path = output_dir / f"{base_name}_{args.topic.strip('/').replace('/', '_')}.h264"
    dual_mp4 = output_dir / f"{base_name}_dual_fisheye.mp4"
    equirect_mp4 = output_dir / f"{base_name}_equirect.mp4"

    print(f"Extracting H.264 topic {args.topic} from {bag_path}")
    count, first_stamp, last_stamp = extract_h264(bag_path, args.topic, h264_path)
    if count == 0:
        print(f"No H.264 CompressedImage messages found on {args.topic}", file=sys.stderr)
        return 1

    print(f"Extracted {count} H.264 chunks to {h264_path}")
    if first_stamp is not None and last_stamp is not None and last_stamp > first_stamp:
        duration = (last_stamp - first_stamp) / 1e9
        print(f"ROS timestamp duration: {duration:.3f}s, estimated chunk rate: {count / duration:.2f} Hz")

    if not args.equirect_only:
        print(f"Writing dual-fisheye MP4: {dual_mp4}")
        remux_dual_fisheye(h264_path, dual_mp4, args.fps, args.overwrite)

    if not args.dual_only:
        print(f"Writing equirectangular MP4: {equirect_mp4}")
        encode_equirect(h264_path, equirect_mp4, args)

    if not args.keep_h264:
        h264_path.unlink(missing_ok=True)

    print("Done.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
