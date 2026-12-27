"""What pip installs with pib3 fits what the code imports."""

import ast
import re
import subprocess
import sys
import textwrap
import tomllib
from pathlib import Path

ROOT = Path(__file__).parent.parent

#: The package on PyPI that brings a module, where the names differ.
PACKAGES = {
    "PIL": "pillow", "cv2": "opencv-python", "yaml": "pyyaml",
    "piper": "piper-tts", "piper_tts": "piper-tts",
    "roboticstoolbox": "roboticstoolbox-python", "spatialmath": "spatialmath-python",
}


def names(requirements):
    return {re.match(r"[\w.-]+", requirement).group().lower() for requirement in requirements}


def test_every_import_is_declared_and_every_dependency_is_used():
    project = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    extras = project["optional-dependencies"]
    imported = set()
    for file in (ROOT / "pib3").rglob("*.py"):
        for node in ast.walk(ast.parse(file.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Import):
                imported |= {alias.name.split(".")[0] for alias in node.names}
            elif isinstance(node, ast.ImportFrom) and not node.level:
                imported.add(node.module.split(".")[0])
    # Webots brings "controller" itself.
    third_party = imported - sys.stdlib_module_names - {"pib3", "controller"}
    used = {PACKAGES.get(name, name).lower() for name in third_party}
    declared = names(project["dependencies"]).union(*(names(extras[e]) for e in ("audio", "sim", "toolbox")))
    assert used == declared


def test_pib3_works_without_the_extras():
    """And without packages that used to come along with the Robotics Toolbox."""
    code = """
        import sys

        for name in ("roboticstoolbox", "spatialmath", "scipy", "matplotlib", "sounddevice", "piper",
                     "ultralytics", "mediapipe"):
            sys.modules[name] = None                      # "import name" fails now

        import numpy as np
        import pib3
        from pib3.backends.audio import resample_audio
        from pib3.kinematics import camera_to_base

        assert pib3.solve_ik("left", [-350, -200, 400])
        assert pib3.verify_ik("left", [-350, -200, 400])[2]
        assert camera_to_base([0, 0, 500])[0] < -500
        picture = np.full((200, 200), 255, np.uint8)
        picture[100:104, 40:160] = 0
        assert len(pib3.generate_trajectory(picture)) > 10
        assert len(resample_audio(np.zeros(1600, np.int16), 16000, 44100)) == 4410
        pib3.Robot(host="127.0.0.1", estop_keys=False, stop_button=False)
        try:
            import pib3.dh_model
        except ImportError as error:
            assert "pib3[toolbox]" in str(error)
        else:
            raise AssertionError("pib3.dh_model worked without the toolbox")
        print("fine")
    """
    result = subprocess.run([sys.executable, "-c", textwrap.dedent(code)], cwd=ROOT,
                            capture_output=True, text=True, timeout=60)
    assert result.stdout.strip() == "fine", result.stderr
