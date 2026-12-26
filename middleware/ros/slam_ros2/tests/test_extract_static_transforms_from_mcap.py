from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np


SCRIPT_PATH = (
    Path(__file__).resolve().parents[1] / "scripts" / "extract_static_transforms_from_mcap.py"
)


def _load_script_module(monkeypatch):
    # Minimal networkx shim for local test environments without python3-networkx.
    networkx_module = types.ModuleType("networkx")

    class _DiGraph:
        def __init__(self):
            self._adj = {}

        def add_edge(self, source, target, **attrs):
            self._adj.setdefault(source, {})
            self._adj.setdefault(target, {})
            self._adj[source][target] = dict(attrs)

        def __contains__(self, node):
            return node in self._adj

        def __getitem__(self, node):
            return self._adj[node]

        def number_of_edges(self):
            return sum(len(targets) for targets in self._adj.values())

    def _shortest_path(graph: _DiGraph, source, target):
        if source == target:
            return [source]
        queue = [[source]]
        visited = {source}
        while queue:
            path = queue.pop(0)
            node = path[-1]
            for neighbor in graph._adj.get(node, {}):
                if neighbor in visited:
                    continue
                next_path = path + [neighbor]
                if neighbor == target:
                    return next_path
                visited.add(neighbor)
                queue.append(next_path)
        raise RuntimeError(f"No path from {source} to {target}")

    def _has_path(graph: _DiGraph, source, target):
        try:
            _shortest_path(graph, source, target)
            return True
        except RuntimeError:
            return False

    networkx_module.DiGraph = _DiGraph
    networkx_module.shortest_path = _shortest_path
    networkx_module.has_path = _has_path
    monkeypatch.setitem(sys.modules, "networkx", networkx_module)

    # Stub ROS Python modules so tests can import the script in isolation.
    rclpy_module = types.ModuleType("rclpy")
    rclpy_serialization_module = types.ModuleType("rclpy.serialization")
    rclpy_serialization_module.deserialize_message = lambda data, _msg_type: data
    rclpy_module.serialization = rclpy_serialization_module
    monkeypatch.setitem(sys.modules, "rclpy", rclpy_module)
    monkeypatch.setitem(sys.modules, "rclpy.serialization", rclpy_serialization_module)

    rosbag_module = types.ModuleType("rosbag2_py")

    class _SequentialReader:
        pass

    class _StorageOptions:
        def __init__(self, uri: str, storage_id: str):
            self.uri = uri
            self.storage_id = storage_id

    class _ConverterOptions:
        def __init__(self, input_serialization_format: str, output_serialization_format: str):
            self.input_serialization_format = input_serialization_format
            self.output_serialization_format = output_serialization_format

    rosbag_module.SequentialReader = _SequentialReader
    rosbag_module.StorageOptions = _StorageOptions
    rosbag_module.ConverterOptions = _ConverterOptions
    monkeypatch.setitem(sys.modules, "rosbag2_py", rosbag_module)

    rosidl_module = types.ModuleType("rosidl_runtime_py")
    rosidl_utilities_module = types.ModuleType("rosidl_runtime_py.utilities")
    rosidl_utilities_module.get_message = lambda _msg_type: object
    rosidl_module.utilities = rosidl_utilities_module
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py", rosidl_module)
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", rosidl_utilities_module)

    module_name = "extract_static_transforms_from_mcap_under_test"
    sys.modules.pop(module_name, None)
    spec = importlib.util.spec_from_file_location(module_name, SCRIPT_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Failed to load module spec from {SCRIPT_PATH}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


def _make_transform_stamped(parent: str, child: str, translation):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=parent),
        child_frame_id=child,
        transform=SimpleNamespace(
            translation=SimpleNamespace(
                x=float(translation[0]),
                y=float(translation[1]),
                z=float(translation[2]),
            ),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )


def _make_tf_message(parent: str, child: str, translation):
    return SimpleNamespace(transforms=[_make_transform_stamped(parent, child, translation)])


def test_extract_robot_alias_map(monkeypatch):
    extractor = _load_script_module(monkeypatch)
    config_path = Path(__file__).resolve().parent / "data" / "sensor_configuration_example.yaml"

    alias_map = extractor.extract_robot_alias_map(config_path)

    assert alias_map == {
        "imu": "imu_link",
        "lidar": "lidar_link",
        "robot": "base_link",
    }


def test_extract_transforms_stops_when_robot_frames_are_connected(monkeypatch):
    extractor = _load_script_module(monkeypatch)

    class FakeTopicType:
        def __init__(self, name: str, type_: str):
            self.name = name
            self.type = type_

    class FakeSequentialReader:
        configured_messages = []
        instances = []

        def __init__(self):
            self.messages = list(FakeSequentialReader.configured_messages)
            self.index = 0
            FakeSequentialReader.instances.append(self)

        def open(self, *_args, **_kwargs):
            return None

        def get_all_topics_and_types(self):
            return [FakeTopicType("/tf_static", "tf2_msgs/msg/TFMessage")]

        def has_next(self):
            return self.index < len(self.messages)

        def read_next(self):
            message = self.messages[self.index]
            self.index += 1
            return message

    FakeSequentialReader.configured_messages = [
        ("/tf_static", _make_tf_message("base", "imu", [1.0, 0.0, 0.0]), 1),
        ("/tf_static", _make_tf_message("base", "lidar", [0.0, 2.0, 0.0]), 2),
        ("/tf_static", _make_tf_message("imu", "camera", [0.0, 0.0, 3.0]), 3),
    ]
    FakeSequentialReader.instances.clear()

    monkeypatch.setattr(extractor, "SequentialReader", FakeSequentialReader)
    monkeypatch.setattr(extractor, "deserialize_message", lambda data, _msg_type: data)
    monkeypatch.setattr(extractor, "get_message", lambda _msg_type: object)

    graph = extractor.extract_transforms_from_bag(
        Path("/tmp/fake_bag"),
        "/tf_static",
        ["base", "imu", "lidar"],
    )

    assert FakeSequentialReader.instances[0].index == 2
    assert extractor.nx.has_path(graph, "imu", "lidar")


def test_find_transform_resolves_composed_path(monkeypatch):
    extractor = _load_script_module(monkeypatch)
    graph = extractor.nx.DiGraph()

    t_base_imu = extractor.Transform(rotation=np.eye(3), translation=np.array([1.0, 0.0, 0.0]))
    t_base_lidar = extractor.Transform(rotation=np.eye(3), translation=np.array([0.0, 2.0, 0.0]))
    extractor.add_transform_pair(graph, "base", "imu", t_base_imu)
    extractor.add_transform_pair(graph, "base", "lidar", t_base_lidar)

    transform = extractor.find_transform(graph, "imu", "lidar")

    assert transform is not None
    np.testing.assert_allclose(transform.rotation, np.eye(3))
    np.testing.assert_allclose(transform.translation, np.array([-1.0, 2.0, 0.0]))


def test_write_output_uses_alias_names(monkeypatch, tmp_path):
    extractor = _load_script_module(monkeypatch)
    alias_map = {
        "imu": "imu_link",
        "lidar": "lidar_link",
        "robot": "base_link",
    }

    graph = extractor.nx.DiGraph()
    extractor.add_transform_pair(
        graph,
        "base_link",
        "imu_link",
        extractor.Transform(rotation=np.eye(3), translation=np.array([1.0, 0.0, 0.0])),
    )
    extractor.add_transform_pair(
        graph,
        "base_link",
        "lidar_link",
        extractor.Transform(rotation=np.eye(3), translation=np.array([0.0, 2.0, 0.0])),
    )

    output_path = tmp_path / "transforms.txt"
    extractor.write_output(output_path, alias_map, graph)

    content = output_path.read_text(encoding="utf-8")
    assert "T_imu_lidar:" in content
    assert "T_robot_lidar:" in content
    assert "rotation:" in content
    assert "translation:" in content
    assert "imu_link" not in content
    assert "lidar_link" not in content


def test_write_output_reports_missing_paths(monkeypatch, tmp_path):
    extractor = _load_script_module(monkeypatch)
    alias_map = {
        "imu": "imu_link",
        "lidar": "lidar_link",
        "robot": "base_link",
    }

    graph = extractor.nx.DiGraph()
    extractor.add_transform_pair(
        graph,
        "base_link",
        "imu_link",
        extractor.Transform(rotation=np.eye(3), translation=np.array([1.0, 0.0, 0.0])),
    )

    output_path = tmp_path / "missing.txt"
    extractor.write_output(output_path, alias_map, graph)
    content = output_path.read_text(encoding="utf-8")

    assert "missing_transforms:" in content
    assert "- imu -> lidar" in content
