#!/usr/bin/env python3
"""Extract static transforms between configured robot aliases from an MCAP bag."""

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional

import networkx as nx
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Transform:
    rotation: np.ndarray
    translation: np.ndarray


def identity_transform() -> Transform:
    return Transform(
        rotation=np.eye(3, dtype=float), translation=np.zeros(3, dtype=float)
    )


def normalize_frame_id(frame_id: str) -> str:
    return frame_id.lstrip("/")


def compose_transform(first: Transform, second: Transform) -> Transform:
    return Transform(
        rotation=first.rotation @ second.rotation,
        translation=first.translation + first.rotation @ second.translation,
    )


def inverse_transform(transform: Transform) -> Transform:
    inv_rotation = transform.rotation.T
    return Transform(
        rotation=inv_rotation, translation=-inv_rotation @ transform.translation
    )


def quaternion_xyzw_to_rotation_matrix(
    x: float, y: float, z: float, w: float
) -> np.ndarray:
    return Rotation.from_quat([x, y, z, w]).as_matrix()


def extract_robot_alias_map(config_path: Path) -> Dict[str, str]:
    with config_path.open("r", encoding="utf-8") as handle:
        doc = yaml.safe_load(handle) or {}

    params = doc
    if isinstance(doc, dict):
        for section_key in ("/**", "slam"):
            section = doc.get(section_key)
            if not isinstance(section, dict):
                continue
            ros_params = section.get("ros__parameters")
            if isinstance(ros_params, dict):
                params = ros_params
                break
        else:
            ros_params = doc.get("ros__parameters")
            if isinstance(ros_params, dict):
                params = ros_params

    coordinate_frames = (
        params.get("coordinate_frames", {}) if isinstance(params, dict) else {}
    )
    robot = (
        coordinate_frames.get("robot", {})
        if isinstance(coordinate_frames, dict)
        else {}
    )
    if not isinstance(robot, dict):
        return {}

    ordered_aliases = ["imu", "lidar", "robot", "base"]
    alias_to_frame: Dict[str, str] = {}
    consumed_aliases = set()

    for alias in ordered_aliases:
        frame_id = robot.get(alias, "")
        if not isinstance(frame_id, str):
            continue
        normalized = normalize_frame_id(frame_id)
        if not normalized:
            continue
        alias_to_frame[alias] = normalized
        consumed_aliases.add(alias)

    for alias, frame_id in robot.items():
        if alias in consumed_aliases or not isinstance(alias, str):
            continue
        if not isinstance(frame_id, str):
            continue
        normalized = normalize_frame_id(frame_id)
        if not normalized:
            continue
        alias_to_frame[alias] = normalized

    return alias_to_frame


def add_transform_pair(
    graph: nx.DiGraph, parent: str, child: str, transform: Transform
) -> None:
    graph.add_edge(parent, child, transform=transform)
    graph.add_edge(child, parent, transform=inverse_transform(transform))


def are_all_frame_pairs_connected(graph: nx.DiGraph, frame_ids: List[str]) -> bool:
    for parent in frame_ids:
        for child in frame_ids:
            if parent == child:
                continue
            if parent not in graph or child not in graph:
                return False
            if not nx.has_path(graph, parent, child):
                return False
    return True


def extract_transforms_from_bag(
    bag_path: Path, tf_topic: str, robot_frame_ids: List[str]
) -> nx.DiGraph:
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="mcap"),
        ConverterOptions(input_serialization_format="", output_serialization_format=""),
    )

    topic_types = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    if tf_topic not in topic_types:
        raise RuntimeError(f"Topic '{tf_topic}' not found in bag.")
    tf_message_type = get_message(topic_types[tf_topic])

    graph = nx.DiGraph()
    target_frame_ids = set(robot_frame_ids)

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != tf_topic:
            continue

        tf_message = deserialize_message(data, tf_message_type)
        for transform_stamped in tf_message.transforms:
            parent = normalize_frame_id(transform_stamped.header.frame_id)
            child = normalize_frame_id(transform_stamped.child_frame_id)
            if not parent or not child or parent == child:
                continue
            if parent not in target_frame_ids or child not in target_frame_ids:
                continue

            rotation = quaternion_xyzw_to_rotation_matrix(
                transform_stamped.transform.rotation.x,
                transform_stamped.transform.rotation.y,
                transform_stamped.transform.rotation.z,
                transform_stamped.transform.rotation.w,
            )
            translation = np.array(
                [
                    transform_stamped.transform.translation.x,
                    transform_stamped.transform.translation.y,
                    transform_stamped.transform.translation.z,
                ],
                dtype=float,
            )
            add_transform_pair(
                graph,
                parent,
                child,
                Transform(rotation=rotation, translation=translation),
            )

            # Early stop once every ordered frame pair is connected in the graph.
            if are_all_frame_pairs_connected(graph, robot_frame_ids):
                return graph

    if graph.number_of_edges() == 0:
        raise RuntimeError(f"No transforms read from topic '{tf_topic}'.")
    return graph


def find_transform(graph: nx.DiGraph, source: str, target: str) -> Optional[Transform]:
    if source == target:
        return identity_transform()
    if source not in graph or target not in graph:
        return None
    if not nx.has_path(graph, source, target):
        return None

    path = nx.shortest_path(graph, source, target)
    accumulated = identity_transform()
    for parent, child in zip(path, path[1:]):
        edge_transform = graph[parent][child]["transform"]
        accumulated = compose_transform(accumulated, edge_transform)
    return accumulated


def format_vector(vector: np.ndarray) -> str:
    return "[" + ", ".join(f"{float(value):.9f}" for value in vector) + "]"


def format_transform(parent_alias: str, child_alias: str, transform: Transform) -> str:
    symbol = f"T_{parent_alias}_{child_alias}"
    rotation_rows = ["    " + format_vector(row) for row in transform.rotation]
    rotation_block = ",\n".join(rotation_rows)
    translation_block = format_vector(transform.translation)
    return (
        f"{symbol}:\n"
        f"  rotation: [\n"
        f"{rotation_block}\n"
        f"  ]\n"
        f"  translation: {translation_block}\n"
    )


def write_output(
    output_path: Path, alias_to_frame_id: Dict[str, str], graph: nx.DiGraph
) -> None:
    blocks: List[str] = []
    missing_pairs: List[str] = []

    for parent_alias, parent_frame in alias_to_frame_id.items():
        for child_alias, child_frame in alias_to_frame_id.items():
            if parent_alias == child_alias:
                continue
            transform = find_transform(graph, parent_frame, child_frame)
            if transform is None:
                missing_pairs.append(f"{parent_alias} -> {child_alias}")
                continue
            blocks.append(format_transform(parent_alias, child_alias, transform))

    with output_path.open("w", encoding="utf-8") as handle:
        for index, block in enumerate(blocks):
            handle.write(block)
            if index < len(blocks) - 1:
                handle.write("\n")

        if missing_pairs:
            if blocks:
                handle.write("\n")
            handle.write("missing_transforms:\n")
            for pair in missing_pairs:
                handle.write(f"  - {pair}\n")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Extract static transforms between configured robot frames from an MCAP bag."
    )
    parser.add_argument("--bag", required=True, help="Path to MCAP directory.")
    parser.add_argument(
        "--config", required=True, help="Path to sensor configuration YAML."
    )
    parser.add_argument("--output", required=True, help="Output file path.")
    parser.add_argument(
        "--tf-topic",
        default="/tf_static",
        help="Topic name for static TF messages (default: /tf_static).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    bag_path = Path(args.bag).expanduser().resolve()
    config_path = Path(args.config).expanduser().resolve()
    output_path = Path(args.output).expanduser().resolve()

    if not bag_path.exists():
        raise RuntimeError(f"Bag path does not exist: {bag_path}")
    if not config_path.exists():
        raise RuntimeError(f"Config path does not exist: {config_path}")

    alias_to_frame_id = extract_robot_alias_map(config_path)
    if len(alias_to_frame_id) < 2:
        raise RuntimeError(
            "Need at least two aliases under coordinate_frames/robot (for example imu/lidar/robot)."
        )

    robot_frame_ids = sorted(set(alias_to_frame_id.values()))
    graph = extract_transforms_from_bag(bag_path, args.tf_topic, robot_frame_ids)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    write_output(output_path, alias_to_frame_id, graph)

    print(
        f"Wrote transforms for aliases {list(alias_to_frame_id.keys())} to {output_path}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
