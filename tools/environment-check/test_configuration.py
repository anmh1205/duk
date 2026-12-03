"""Check development instructions and CI triggers without starting containers."""

import configparser
import re
import shlex
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]


def workflow(name):
    path = ROOT / ".github/workflows" / f"{name}.yml"
    return yaml.load(path.read_text(), Loader=yaml.BaseLoader)


class ConfigurationTests(unittest.TestCase):
    def test_workflow_filters_cover_job_inputs(self):
        inputs = {
            "environment": {
                "research/experiments/duk-v3/**",
                "research/benchmarks/**",
                "robot/software/core/**",
                "applications/workbench/**",
                "pytest.ini",
            },
            "python-core": {"compose.yaml"},
            "simulation": {
                "applications/workbench/pyproject.toml",
                "applications/workbench/README.md",
                "pytest.ini",
            },
        }
        for name, paths in inputs.items():
            triggers = workflow(name)["on"]
            for event in ("push", "pull_request"):
                with self.subTest(workflow=name, event=event):
                    self.assertLessEqual(paths, set(triggers[event]["paths"]))

    def test_documented_full_verification_matches_ci(self):
        docs = ROOT / "docs/development"
        self.assertNotIn("linkage example", (docs / "environment.md").read_text())
        testing = (docs / "testing.md").read_text().replace("\\\n", " ")
        blocks = re.findall(r"```bash\n(.*?)\n```", testing, re.DOTALL)
        commands = [
            shlex.split(line) for block in blocks for line in block.splitlines()
        ]
        (install,) = [
            cmd for cmd in commands if cmd[:4] == ["python", "-m", "pip", "install"]
        ]
        (core,) = [arg for arg in install if arg.startswith("./robot/software/core[")]
        self.assertLessEqual(
            {"test", "dev", "research", "verification"},
            set(core.split("[")[1][:-1].split(",")),
        )
        self.assertIn("./applications/workbench", install)
        (pytest,) = [cmd for cmd in commands if "pytest" in cmd]
        self.assertIn("QT_QPA_PLATFORM=offscreen", pytest)
        self.assertEqual(
            pytest[pytest.index("-m", pytest.index("pytest")) + 1], "not ros"
        )

    def test_python_ci_selects_registered_slow_benchmarks(self):
        config = configparser.ConfigParser()
        config.read(ROOT / "pytest.ini")
        markers = config["pytest"]["markers"].splitlines()
        self.assertIn("slow", {marker.partition(":")[0] for marker in markers})
        steps = workflow("python-core")["jobs"]["core"]["steps"]
        (pytest,) = [
            shlex.split(step["run"])
            for step in steps
            if step.get("run", "").startswith("python -m pytest ")
        ]
        self.assertEqual(
            pytest[pytest.index("-m", pytest.index("pytest")) + 1], "not ros"
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
