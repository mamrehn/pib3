#!/usr/bin/env python3
"""Convert pib's Webots description (``.proto``) to URDF, for RViz, PyBullet and others.

An angle means the same in both: 0 in the URDF is 0 of the motor in Webots.
"""

import argparse
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Callable, Iterator, List, Optional, Tuple, Union

import numpy as np

#: The description of pib that pib3 brings along.
PACKAGED_PROTO = Path(__file__).resolve().parent.parent / "resources" / "pib.proto"


# --- Parsing ---

class Node:
    """Represents a node in the Webots proto file tree."""
    def __init__(self, type_name):
        self.type = type_name
        self.fields = {}
    def __repr__(self):
        return f"{self.type}(...)"

def tokenize(text):
    """Tokenize Webots proto file text."""
    tokens = []
    i = 0
    n = len(text)
    while i < n:
        if text[i].isspace() or text[i] == ',':       # VRML: a comma is a space
            i += 1
            continue
        if text[i] == '#':
            while i < n and text[i] != '\n':
                i += 1
            continue
        if text[i] in '{}[]' or (text[i] == '.' and not text[i + 1:i + 2].isdigit()):
            tokens.append(text[i])
            i += 1
            continue
        if text[i] == '"':
            j = i + 1
            while j < n and text[j] != '"':
                j += 1
            tokens.append(text[i:j+1])
            i = j + 1
            continue
        j = i
        while j < n and (text[j].isalnum() or text[j] in '_-+.'):
            j += 1
        j = max(j, i + 1)
        tokens.append(text[i:j])
        i = j
    return tokens

def parse_proto(tokens):
    """Parse proto file tokens into a Robot node tree."""
    defs: dict = {}
    idx = 0

    def parse_value():
        nonlocal idx
        if idx >= len(tokens):
            return None
        token = tokens[idx]
        if token == 'USE':
            idx += 1
            ref = tokens[idx]
            idx += 1
            return defs.get(ref, Node(f"USE_{ref}"))
        if token == 'DEF':
            idx += 1
            name = tokens[idx]
            idx += 1
            val = parse_value()
            defs[name] = val
            return val
        if token == '[':
            idx += 1
            arr = []
            while idx < len(tokens) and tokens[idx] != ']':
                arr.append(parse_value())
            idx += 1
            return arr
        if idx + 1 < len(tokens) and tokens[idx+1] == '{':
            return parse_node()
        idx += 1
        return token

    def parse_node():
        nonlocal idx
        node = Node(tokens[idx])
        idx += 1
        if idx < len(tokens) and tokens[idx] == '{':
            idx += 1
            while idx < len(tokens) and tokens[idx] != '}':
                field = tokens[idx]
                idx += 1
                if tokens[idx] == 'IS':        # the value is an argument of the proto
                    idx += 2
                    continue
                if tokens[idx] in ['DEF', 'USE', '['] or (idx+1 < len(tokens) and tokens[idx+1] == '{'):
                    node.fields[field] = parse_value()
                else:
                    vals = []
                    while idx < len(tokens):
                        t = tokens[idx]
                        if t in ['}', '{', ']', 'DEF', 'USE', 'IS']:
                            break
                        vals.append(t)
                        idx += 1
                        if field in ['translation','anchor','centerOfMass','baseColor','axis'] and len(vals)==3:
                            break
                        if field in ['rotation'] and len(vals)==4:
                            break
                        if field in ['inertiaMatrix'] and len(vals)==6:
                            break
                        if field in ['mass', 'name', 'url', 'maxVelocity', 'minPosition', 'maxPosition',
                                     'maxTorque', 'roughness', 'metalness'] and len(vals)==1:
                            break
                        if idx < len(tokens) and tokens[idx][0].islower() and tokens[idx] not in ['TRUE','FALSE']:
                            if not re.match(r'^-?\d', tokens[idx]):
                                break
                    node.fields[field] = vals if len(vals) > 1 else (vals[0] if vals else None)
            idx += 1
        return node

    while idx < len(tokens) and tokens[idx] != 'Robot':
        idx += 1
    return parse_node()

# --- Geometry: poses are 4x4 matrices ---

def get_vec3(node, field, default=None):
    """Extract a 3D vector from a node field."""
    if default is None:
        default = [0, 0, 0]
    if field in node.fields:
        v = node.fields[field]
        if isinstance(v, list):
            return [float(x) for x in v[:3]]
    return default

def get_rot(node, field):
    """Extract axis-angle rotation from a node field."""
    if field in node.fields:
        v = node.fields[field]
        if isinstance(v, list) and len(v) >= 4:
            return [float(x) for x in v[:3]], float(v[3])
    return [0, 0, 1], 0

def _pose(rotation=None, translation=(0.0, 0.0, 0.0)) -> np.ndarray:
    out = np.eye(4)
    if rotation is not None:
        out[:3, :3] = rotation
    out[:3, 3] = translation
    return out

def _rotation(axis, angle: float) -> np.ndarray:
    """The 3x3 matrix that turns by ``angle`` (radians) around ``axis``."""
    length = np.linalg.norm(axis)
    if not length:
        return np.eye(3)
    x, y, z = np.asarray(axis, dtype=float) / length
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * cross + (1.0 - math.cos(angle)) * cross @ cross

def _node_pose(node: Node) -> np.ndarray:
    """Where a Solid or Transform is, seen from the node around it."""
    return _pose(_rotation(*get_rot(node, "rotation")), get_vec3(node, "translation"))

def _roll_pitch_yaw(rotation: np.ndarray) -> Tuple[float, float, float]:
    """URDF's angles: the turns around the fixed x, then y, then z axis."""
    flat = math.hypot(rotation[0, 0], rotation[1, 0])
    pitch = math.atan2(-rotation[2, 0], flat)
    if flat < 1e-6:                    # straight up or down, roll and yaw are the same turn
        return 0.0, pitch, math.atan2(-rotation[0, 1], rotation[1, 1])
    return math.atan2(rotation[2, 1], rotation[2, 2]), pitch, math.atan2(rotation[1, 0], rotation[0, 0])


# --- URDF Generation ---

def _numbers(values, digits: int = 9) -> str:
    return " ".join(f"{round(float(v), digits) + 0.0:.9g}" for v in values)

def _add_origin(element: ET.Element, pose: np.ndarray) -> None:
    ET.SubElement(element, "origin", xyz=_numbers(pose[:3, 3]), rpy=_numbers(_roll_pitch_yaw(pose[:3, :3])))

def _children(node: Node) -> List[Node]:
    return [child for child in node.fields.get("children") or [] if isinstance(child, Node)]

def _meshes(node: Node, pose: np.ndarray) -> Iterator[Tuple[str, np.ndarray]]:
    """The mesh files of a Solid with their poses, without those of other Solids in it."""
    for child in _children(node):
        if child.type in ("Transform", "Pose", "Group"):
            yield from _meshes(child, pose @ _node_pose(child))
        elif child.type == "Shape":
            geometry = child.fields.get("geometry")
            if isinstance(geometry, Node) and geometry.type == "Mesh":
                url = geometry.fields.get("url") or ""
                yield (url[0] if isinstance(url, list) else url).replace('"', ""), pose


class _UrdfWriter:
    """Builds the URDF of one robot, link by link."""

    def __init__(self, name: str, mesh_file: Callable[[str], str]):
        self.robot = ET.Element("robot", name=name)
        self._mesh_file = mesh_file
        self._names: set = set()

    def _unique(self, name: str) -> str:
        """URDF needs a different name for every link and joint, Webots does not."""
        unique, number = name, 2
        while unique in self._names:
            unique, number = f"{name}_{number}", number + 1
        self._names.add(unique)
        return unique

    def add_link(self, solid: Node, name: str, shift: np.ndarray) -> None:
        """A Solid and all that hangs on it.

        ``shift`` is where the origin of the link is in the Solid: URDF wants
        it on the axis of the joint that moves the link, Webots does not.
        """
        link = ET.SubElement(self.robot, "link", name=name)
        to_link = _pose(translation=-shift)
        for url, pose in _meshes(solid, to_link):
            for kind in ("visual", "collision"):
                element = ET.SubElement(link, kind)
                _add_origin(element, pose)
                ET.SubElement(ET.SubElement(element, "geometry"), "mesh", filename=self._mesh_file(url))
        self._add_inertia(link, solid.fields.get("physics"), to_link)

        for child in _children(solid):
            if child.type == "HingeJoint":
                self._add_hinge(child, name, to_link)
            elif child.type == "Solid":            # fixed to this one, like the camera to the head
                child_name = self._unique(str(child.fields.get("name", "link")).replace('"', ""))
                self._add_joint(f"{child_name}_fixed", "fixed", name, child_name, to_link @ _node_pose(child))
                self.add_link(child, child_name, np.zeros(3))

    def _add_inertia(self, link: ET.Element, physics, to_link: np.ndarray) -> None:
        if not isinstance(physics, Node) or float(physics.fields.get("mass") or -1.0) <= 0:
            return
        inertial = ET.SubElement(link, "inertial")
        _add_origin(inertial, to_link @ _pose(translation=get_vec3(physics, "centerOfMass")))
        ET.SubElement(inertial, "mass", value=str(physics.fields["mass"]))
        given = physics.fields.get("inertiaMatrix")
        values = [float(v) for v in given] if isinstance(given, list) and len(given) == 6 else [0.001] * 3 + [0.0] * 3
        ET.SubElement(inertial, "inertia", {
            name: f"{value:.6g}" for name, value in zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), values)})

    def _add_joint(self, name: str, kind: str, parent: str, child: str, pose: np.ndarray) -> ET.Element:
        joint = ET.SubElement(self.robot, "joint", name=self._unique(name), type=kind)
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        _add_origin(joint, pose)
        return joint

    def _add_hinge(self, hinge: Node, parent: str, to_parent_link: np.ndarray) -> None:
        solid, parameters = hinge.fields.get("endPoint"), hinge.fields.get("jointParameters")
        if not isinstance(solid, Node):
            return
        if not isinstance(parameters, Node):
            parameters = Node("HingeJointParameters")
        anchor, axis = np.array(get_vec3(parameters, "anchor")), np.array(get_vec3(parameters, "axis", [1, 0, 0]))
        # Webots notes where the Solid is at the angle "position"; URDF wants to know it at 0.
        back = _rotation(axis, -float(parameters.fields.get("position") or 0.0))
        at_zero = _pose(back, anchor - back @ anchor) @ _node_pose(solid)

        devices = hinge.fields.get("device") or []
        motor = next((d for d in (devices if isinstance(devices, list) else [devices])
                      if isinstance(d, Node) and d.type == "RotationalMotor"), Node("RotationalMotor"))
        low, high = (float(motor.fields.get(name) or 0.0) for name in ("minPosition", "maxPosition"))
        child = self._unique(str(solid.fields.get("name", "link")).replace('"', ""))
        name = str(motor.fields.get("name", f"{child}_joint")).replace('"', "")

        joint = self._add_joint(name, "revolute" if low < high else "continuous", parent, child,
                                to_parent_link @ _pose(at_zero[:3, :3], anchor))
        direction = at_zero[:3, :3].T @ axis
        # Few digits: the Robotics Toolbox gets lost on an axis like "0 -2e-07 1".
        ET.SubElement(joint, "axis", xyz=_numbers(direction / np.linalg.norm(direction), 5))
        limits = {"effort": str(motor.fields.get("maxTorque", 10.0)),
                  "velocity": str(motor.fields.get("maxVelocity", 10.0))}
        if low < high:
            limits.update(lower=_numbers([low]), upper=_numbers([high]))
        ET.SubElement(joint, "limit", limits)
        self.add_link(solid, child, at_zero[:3, :3].T @ (anchor - at_zero[:3, 3]))


def generate_urdf(robot_node: Node, mesh_file: Callable[[str], str] = str) -> str:
    """Generate URDF from parsed Robot node.

    Args:
        robot_node: What :func:`parse_proto` returns.
        mesh_file: Turns the address of a mesh in the proto into the one in
            the URDF.

    Returns:
        The URDF XML as a string.
    """
    writer = _UrdfWriter("pib", mesh_file)
    for child in _children(robot_node):
        if child.type == "Solid":
            writer.add_link(child, writer._unique("base_link"), np.zeros(3))
            break
    ET.indent(writer.robot)
    return f'<?xml version="1.0"?>\n{ET.tostring(writer.robot, encoding="unicode")}\n'


def convert_proto_to_urdf(
    proto_path: Optional[Union[str, Path]] = None,
    urdf_path: Union[str, Path] = "pib_model.urdf",
) -> str:
    """
    Convert a Webots proto file to URDF.

    Joints keep their names, limits and angles: 0 in the URDF is 0 of the motor
    in Webots.

    Args:
        proto_path: The Webots proto file. None: the pib that pib3 brings along.
        urdf_path: Where to write the URDF. Meshes in the same folder or below
            get relative paths, others absolute ones.

    Returns:
        The generated URDF as a string.

    Raises:
        FileNotFoundError: If proto file does not exist.

    Examples:
        >>> from pib3.tools import convert_proto_to_urdf
        >>> urdf = convert_proto_to_urdf()                    # writes pib_model.urdf
        >>> urdf = convert_proto_to_urdf("my_pib.proto", "my_pib.urdf")
    """
    proto = Path(PACKAGED_PROTO if proto_path is None else proto_path)
    if not proto.exists():
        raise FileNotFoundError(f"Proto file not found: {proto}")
    target = Path(urdf_path).resolve()

    def mesh_file(url: str) -> str:
        places = [proto.parent / url, proto.parent / "stl" / Path(url).name]
        if "/pibsim_webots/" in url:
            places.append(Path("pibsim_webots") / url.split("/pibsim_webots/")[1])
        found = next((place.resolve() for place in places if place.is_file()), None)
        if found is None:
            return url
        return (found.relative_to(target.parent) if target.parent in found.parents else found).as_posix()

    urdf = generate_urdf(parse_proto(tokenize(proto.read_text(encoding="utf-8"))), mesh_file)
    target.write_text(urdf, encoding="utf-8")
    return urdf


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="python -m pib3.tools.proto_converter",
        description="Convert a Webots proto file to URDF.")
    parser.add_argument("proto", nargs="?", help="the proto file (default: the pib that pib3 brings along)")
    parser.add_argument("urdf", nargs="?", default="pib_model.urdf", help="the file to write (default: pib_model.urdf)")
    args = parser.parse_args()
    try:
        urdf = convert_proto_to_urdf(args.proto, args.urdf)
    except OSError as exc:
        parser.exit(1, f"{exc}\n")
    print(f"{args.urdf}: {urdf.count('<link name=')} links and {urdf.count('<joint name=')} joints")


if __name__ == "__main__":
    main()
