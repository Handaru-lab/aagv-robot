"""Offline integrity tests for aagv-robot (no ROS 2 runtime or hardware required)."""
import ast
from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET


REPO_ROOT = Path(__file__).resolve().parent.parent


class TestRepoIntegrity(unittest.TestCase):
    def test_python_files_compile(self):
        py_files = [
            p for p in REPO_ROOT.rglob("*.py")
            if ".git" not in p.parts
        ]
        self.assertGreater(len(py_files), 0)
        for path in py_files:
            source = path.read_text(encoding="utf-8")
            ast.parse(source, filename=str(path))

    def test_xml_and_xacro_files_parse(self):
        xml_exts = {".xml", ".xacro", ".srdf", ".sdf"}
        files = [
            p for p in REPO_ROOT.rglob("*")
            if p.is_file() and p.suffix in xml_exts and ".git" not in p.parts
        ]
        self.assertGreater(len(files), 0)
        for path in files:
            ET.parse(path)

    def test_no_hardcoded_tmp_xacro_include(self):
        moveit_xacro = REPO_ROOT / "aagv_moveit_config" / "config" / "aagv.urdf.xacro"
        content = moveit_xacro.read_text(encoding="utf-8")
        self.assertNotIn("/tmp/aagv.urdf", content)
        self.assertIn("$(find aagv_description)/urdf/aagv.urdf.xacro", content)
        setup_assistant = (REPO_ROOT / "aagv_moveit_config" / ".setup_assistant").read_text(encoding="utf-8")
        self.assertNotIn("/tmp/aagv.urdf", setup_assistant)
        self.assertIn("urdf/aagv.urdf.xacro", setup_assistant)

    def test_package_xml_no_empty_or_duplicate_exec_depends(self):
        for pkg_xml in REPO_ROOT.rglob("package.xml"):
            if ".git" in pkg_xml.parts:
                continue
            root = ET.parse(pkg_xml).getroot()
            exec_deps = [el.text.strip() if el.text else "" for el in root.findall("exec_depend")]
            self.assertNotIn("", exec_deps, f"Empty <exec_depend> in {pkg_xml}")
            self.assertEqual(
                len(exec_deps),
                len(set(exec_deps)),
                f"Duplicate <exec_depend> in {pkg_xml}",
            )

    def test_gripper_controller_matches_moveit_config(self):
        ros2_ctl = (REPO_ROOT / "aagv_moveit_config" / "config" / "ros2_controllers.yaml").read_text(encoding="utf-8")
        moveit_ctl = (REPO_ROOT / "aagv_moveit_config" / "config" / "moveit_controllers.yaml").read_text(encoding="utf-8")
        self.assertIn("GripperActionController", ros2_ctl)
        self.assertIn("GripperCommand", moveit_ctl)

    def test_readme_scripts_exist_and_fences_balanced(self):
        readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
        fences = re.findall(r"^```", readme, flags=re.MULTILINE)
        self.assertEqual(len(fences) % 2, 0, "Unclosed Markdown code fence in README.md")
        for rel in re.findall(r"scripts/hardware/[A-Za-z0-9_.-]+", readme):
            self.assertTrue((REPO_ROOT / rel).is_file(), f"README references missing script: {rel}")

    def test_pinhole_deprojection_math(self):
        fx, fy, cx, cy = 600.0, 600.0, 320.0, 240.0
        u, v, z = 380.0, 180.0, 0.5
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy
        self.assertAlmostEqual(x, 0.05, places=6)
        self.assertAlmostEqual(y, -0.05, places=6)


if __name__ == "__main__":
    unittest.main()
