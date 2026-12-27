"""The URDF of pib: does it describe the same robot as the Webots proto?"""

import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from pib3 import kinematics
from pib3.tools import convert_proto_to_urdf, proto_converter

RESOURCES = Path(proto_converter.PACKAGED_PROTO).parent


def turn(axis, angle):
    """4x4 matrix of a turn; written differently than in the converter."""
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis) * math.sin(angle / 2)
    w = math.cos(angle / 2)
    out = np.eye(4)
    out[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                   [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                   [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    return out


def link_frames(urdf, angles):
    """Where every link is, by the rules of URDF, for joint angles in radians."""
    robot = ET.fromstring(urdf)
    joints = robot.findall("joint")

    def numbers(element, name):
        return [float(v) for v in element.get(name).split()]

    frames = {"base_link": np.eye(4)}
    for joint in joints:                       # parents stand before their children
        origin = joint.find("origin")
        roll, pitch, yaw = numbers(origin, "rpy")
        frame = np.eye(4)
        frame[:3, 3] = numbers(origin, "xyz")
        frame = frame @ turn([0, 0, 1], yaw) @ turn([0, 1, 0], pitch) @ turn([1, 0, 0], roll)
        if joint.get("type") != "fixed":
            frame = frame @ turn(numbers(joint.find("axis"), "xyz"), angles.get(joint.get("name"), 0.0))
        frames[joint.find("child").get("link")] = frames[joint.find("parent").get("link")] @ frame
    return frames


@pytest.fixture(scope="module")
def packaged():
    return (RESOURCES / "pib_model.urdf").read_text(encoding="utf-8")


def test_the_packaged_urdf_is_up_to_date(packaged):
    text = (RESOURCES / "pib.proto").read_text(encoding="utf-8")
    robot = proto_converter.parse_proto(proto_converter.tokenize(text))
    made = proto_converter.generate_urdf(robot, lambda url: "stl/" + url.split("/")[-1])
    assert made == packaged, "run: python -m pib3.tools.proto_converter pib3/resources/pib.proto " \
                             "pib3/resources/pib_model.urdf"


def test_every_mesh_of_the_packaged_urdf_exists(packaged):
    names = {mesh.get("filename") for mesh in ET.fromstring(packaged).iter("mesh")}
    assert len(names) == 15
    assert [name for name in names if not (RESOURCES / name).is_file()] == []


def test_links_and_joints(packaged):
    robot = ET.fromstring(packaged)
    links = [link.get("name") for link in robot.findall("link")]
    moving = {j.get("name"): j for j in robot.findall("joint") if j.get("type") == "revolute"}
    assert len(links) == len(set(links)) == 38
    assert len(moving) == 36
    # The camera has no joint. It used to be left out.
    camera = next(j for j in robot.findall("joint") if j.find("child").get("link") == "urdf_camera_link")
    assert camera.get("type") == "fixed" and camera.find("parent").get("link") == "urdf_head"
    # Rounded: some programs get lost on an axis that is off by 0.0000001.
    assert {j.find("axis").get("xyz") for j in moving.values()} == {"0 0 1"}
    # The limits are those of the motors.
    limit = moving["elbow_left"].find("limit")
    assert [round(math.degrees(float(limit.get(k)))) for k in ("lower", "upper")] == [-45, 90]


@pytest.mark.parametrize("arm", ["left", "right"])
def test_the_arms_move_like_the_arm_model(packaged, arm):
    # pib3.kinematics comes from the pib SDK and was measured against Webots.
    motors = [f"shoulder_vertical_{arm}", f"shoulder_horizontal_{arm}", f"upper_arm_{arm}",
              f"elbow_{arm}", f"forearm_{arm}", f"wrist_{arm}"]
    signs = [-1.0 if name in kinematics.WEBOTS_MIRRORED_JOINTS else 1.0 for name in kinematics.ARM_JOINTS[arm]]
    world = np.eye(4)                          # from the torso frame (mm) to the world of Webots
    world[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]

    seen = []
    for seed in range(5):
        q = np.random.default_rng(seed).uniform(-0.7, 0.7, 6)
        hand = link_frames(packaged, dict(zip(motors, q * signs)))[f"urdf_palm_{arm}"]
        hand[:3, 3] *= 1000.0
        hand[:3, 3] -= [-13.0, 5.0, 355.0]
        model = world @ kinematics._link_frames(arm, q[None])[-1][0]
        seen.append(np.linalg.inv(model) @ hand)
    # Both frames sit on the same hand: how they lie to each other never changes.
    for other in seen[1:]:
        assert np.abs(other[:3, :3] - seen[0][:3, :3]).max() < 0.01
        assert np.linalg.norm(other[:3, 3] - seen[0][:3, 3]) < 2.0


def test_meshes_get_paths_that_work_from_the_new_file(tmp_path):
    urdf = convert_proto_to_urdf(urdf_path=tmp_path / "pib.urdf")
    assert (tmp_path / "pib.urdf").read_text(encoding="utf-8") == urdf
    names = {mesh.get("filename") for mesh in ET.fromstring(urdf).iter("mesh")}
    assert names and all(Path(name).is_absolute() and Path(name).is_file() for name in names)


PROTO = """#VRML_SIM R2025a utf8
PROTO lamp [ field SFVec3f translation 0 0 0 ]
{ Robot { translation IS translation children [ Solid { name "foot" children [
  HingeJoint {
    jointParameters HingeJointParameters { position 0.5 axis 0 0 1 anchor 1 0 0 }
    %s
    endPoint Solid {
      translation 1 2 0
      name "foot"
      children [ Shape { geometry Mesh { url "arm.stl" } } ]
    }
  }
] } ] } }
"""


def test_a_joint_that_is_not_at_zero_and_a_link_beside_its_axis(tmp_path):
    (tmp_path / "lamp.proto").write_text(PROTO % 'device [ RotationalMotor { name "motor" } ]', encoding="utf-8")
    urdf = convert_proto_to_urdf(tmp_path / "lamp.proto", tmp_path / "lamp.urdf")
    robot = ET.fromstring(urdf)
    # Without limits in Webots, a joint turns on and on; and names are used once.
    assert robot.find("joint").get("type") == "continuous"
    child = robot.find("joint/child").get("link")
    assert child == "foot"
    # At the angle 0.5, the Solid is where the proto says: at (1, 2, 0), not turned.
    mesh = robot.find(f"link[@name='{child}']/visual/origin")
    place = link_frames(urdf, {"motor": 0.5})[child] @ [*map(float, mesh.get("xyz").split()), 1.0]
    assert place[:3] == pytest.approx([1.0, 2.0, 0.0], abs=1e-6)


def test_commas_are_spaces_and_numbers_may_begin_with_a_dot():
    """VRML allows both; a comma kept the converter busy for ever."""
    assert proto_converter.tokenize("axis 1, .5,-.25 # x, y\n}") == ["axis", "1", ".5", "-.25", "}"]
    assert proto_converter.tokenize("a.b ; c") == ["a.b", ";", "c"]


def test_the_command(tmp_path):
    def run(*arguments):
        return subprocess.run([sys.executable, "-m", "pib3.tools.proto_converter", *arguments],
                              cwd=tmp_path, capture_output=True, text=True, timeout=60,
                              env={**os.environ, "PYTHONPATH": str(RESOURCES.parent.parent)})

    done = run()
    assert (done.returncode, done.stderr) == (0, "")
    assert done.stdout.strip() == "pib_model.urdf: 38 links and 37 joints"
    assert (tmp_path / "pib_model.urdf").is_file()
    lost = run("nothing.proto")
    assert lost.returncode == 1
    assert "nothing.proto" in lost.stderr and "Traceback" not in lost.stderr
