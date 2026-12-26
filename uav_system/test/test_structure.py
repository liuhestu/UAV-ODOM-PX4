import ast
import unittest
from pathlib import Path
import yaml
from support import ROOT, WORKSPACE
from uav_core.source_config import load_source


def imported(path):
    tree = ast.parse(path.read_text(), filename=str(path))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(a.name.split(".")[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module.split(".")[0])
    return names


class StructureTests(unittest.TestCase):
    def test_domain_ownership_and_shared_dependency_direction(self):
        for p in (ROOT / "src/support/uav_core").rglob("*.py"):
            if p.name == "runtime.py":
                continue
            self.assertFalse(
                {"rclpy", "rospy", "mavros_msgs", "mission_executor", "control_backend", "flight_supervisor"}.intersection(imported(p)),
                str(p),
            )
        for folder in ("flight_supervisor", "mission_executor", "mission"):
            for p in (ROOT / "src" / folder).rglob("*.py"):
                if p.name in ("flight_supervisor_node.py", "px4_ev_observer.py", "mission_executor_node.py"):
                    continue
                self.assertFalse(
                    {"rclpy", "rospy", "mavros_msgs", "control_backend"}.intersection(imported(p)),
                    str(p),
                )

    def test_supervisor_and_backend_config_ownership(self):
        backend = yaml.safe_load((ROOT / "config/system/px4.yaml").read_text())
        supervisor = yaml.safe_load((ROOT / "config/system/flight_supervisor.yaml").read_text())
        self.assertEqual(set(backend), {"backend"})
        self.assertNotIn("observer", backend)
        self.assertIn("observer", supervisor)
        self.assertNotIn("backend", supervisor)

    def test_namespace_packages_and_script_only_missions(self):
        self.assertTrue((ROOT / "src/support/uav_core/__init__.py").is_file())
        for folder in ("state_source_manager", "state_adapter", "flight_supervisor", "control_backend", "mission", "mission_executor"):
            self.assertFalse((ROOT / "src" / folder / "__init__.py").exists())
        for path in (ROOT / "src/mission").glob("*.py"):
            self.assertIn("def create_task", path.read_text())

    def test_source_schemas(self):
        for p in (ROOT / "config").rglob("mock.yaml"):
            self.assertEqual(p, ROOT / "config/state_sources/mock.yaml")
        for p in (ROOT / "config/state_sources").glob("*.yaml"):
            cfg = load_source(p)
            self.assertEqual(cfg["schema_version"], 1)
            self.assertIs(type(cfg["extrinsic"]["calibrated"]), bool)
            self.assertIs(type(cfg["world_alignment"]["verified"]), bool)
            if p.stem == "openvins":
                self.assertTrue(cfg["extrinsic"]["calibrated"])
                self.assertTrue(cfg["world_alignment"]["verified"])
            elif p.stem != "mock":
                self.assertFalse(cfg["extrinsic"]["calibrated"])
        self.assertFalse((ROOT / "config/state_sources/nokov_odometry.yaml").exists())
        self.assertTrue((ROOT / "config/state_sources/nokov.yaml").is_file())
        self.assertTrue((ROOT / "config/state_sources/mock.yaml").is_file())

    def test_all_native_python_parses(self):
        for d in ("support/uav_core", "state_source_manager", "state_adapter", "flight_supervisor", "control_backend", "mission", "mission_executor"):
            for p in (ROOT / "src" / d).rglob("*.py"):
                ast.parse(p.read_text(), filename=str(p))
        for p in (ROOT / "launch").rglob("*.launch.py"):
            ast.parse(p.read_text(), filename=str(p))
        for p in (WORKSPACE / "perception/nokov/nokov_odometry").rglob("*.py"):
            ast.parse(p.read_text(), filename=str(p))

    def test_manifests_and_ros2_launches(self):
        import xml.etree.ElementTree as ET
        pkg_xml = ET.parse(ROOT / "package.xml").getroot()
        self.assertEqual(pkg_xml.attrib.get("format"), "3")
        self.assertEqual(pkg_xml.findtext("name"), "uav_system")
        cmake = (ROOT / "CMakeLists.txt").read_text()
        self.assertIn("rosidl_generate_interfaces", cmake)
        for rel in (
            "scripts/prepare_px4.py",
            "src/state_source_manager/state_source_manager.py",
            "src/state_adapter/state_adapter.py",
            "src/flight_supervisor/flight_supervisor_node.py",
            "src/flight_supervisor/px4_ev_observer.py",
            "src/control_backend/px4_backend.py",
            "src/mission_executor/mission_executor_node.py",
            "test/mock_state_source.py",
        ):
            target = (ROOT / rel).resolve()
            self.assertTrue(target.exists(), str(target))
            self.assertTrue(target.stat().st_mode & 0o111, str(target))
            self.assertIn(rel, cmake)
        self.assertTrue((ROOT / "launch/uav_system.launch.py").is_file())
        self.assertTrue((ROOT / "launch/mission_executor.launch.py").is_file())
        self.assertEqual(list((ROOT / "launch").glob("*.launch")), [])
        for msg in ("SourceStatus", "SystemStatus", "EvStatus"):
            self.assertTrue((ROOT / "msg" / f"{msg}.msg").is_file())

    def test_root_layout_and_launch_references(self):
        for p in (ROOT / "config/state_sources").glob("*.yaml"):
            for item in load_source(p)["source"]["launches"]:
                root = ROOT if item["package"] == "uav_system" else WORKSPACE / "perception/open_vins" / item["package"]
                self.assertEqual(len(list((root / "launch").glob("**/" + item["file"]))), 1, (p, item))
        self.assertFalse((WORKSPACE / "src").exists())
        self.assertTrue((WORKSPACE / "perception/open_vins").is_dir())
        self.assertTrue((WORKSPACE / "perception/nokov/package.xml").is_file())
        self.assertTrue((WORKSPACE / "scripts/build.sh").stat().st_mode & 0o111)
        gitignore = (WORKSPACE / ".gitignore").read_text()
        self.assertIn("third_party/", gitignore)
