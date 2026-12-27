"""The code in the documentation fits the code of the library.

Every Python block of the README, of ``docs/`` and of the docstrings must be
valid Python, and every pib3 name in it must exist: imports, enum members, the
methods of a robot, a simulator, a camera, a trajectory, and their arguments.
"""

import ast
import doctest
import importlib
import importlib.util
import inspect
import pkgutil
import re
import textwrap
from pathlib import Path

import pytest

import pib3
from pib3 import AIModel, HandPose, Joint
from pib3.backends.camera import AISubsystem, CameraSubsystem
from pib3.backends.robot import RealRobotBackend
from pib3.backends.webots import WebotsBackend
from pib3.backends.webots_camera import WebotsAISubsystem, WebotsCameraSubsystem

ROOT = Path(__file__).parent.parent
PAGES = [ROOT / "README.md", *sorted((ROOT / "docs").rglob("*.md"))]

#: What the documentation's variables are.
OBJECTS = {
    "robot": RealRobotBackend, "sim": WebotsBackend,
    "robot.ai": AISubsystem, "robot.camera": CameraSubsystem,
    "sim.ai": WebotsAISubsystem, "sim.camera": WebotsCameraSubsystem,
    "trajectory": pib3.Trajectory, "traj": pib3.Trajectory, "sketch": pib3.Sketch,
    "Joint": Joint, "AIModel": AIModel, "HandPose": HandPose, "pib3": pib3,
    "Trajectory": pib3.Trajectory, "Robot": pib3.Robot, "Webots": pib3.Webots,
}


def blocks_of(page):
    """``(line, code)`` for each Python block, also indented ones."""
    text = page.read_text(encoding="utf-8")
    for match in re.finditer(r"^([ ]*)```(?:python|py)\b[^\n]*\n(.*?)^\1```", text, re.S | re.M):
        yield text.count("\n", 0, match.start()) + 1, textwrap.dedent(match.group(2))


def load(name):
    """A module of pib3; None if it needs the Robotics Toolbox and that is not installed."""
    if name == "pib3.dh_model" and importlib.util.find_spec("roboticstoolbox") is None:
        return None
    return importlib.import_module(name)


def docstrings():
    """``(place, code)`` for the examples of each docstring in the package."""
    for info in pkgutil.walk_packages(pib3.__path__, "pib3."):
        module = load(info.name)
        if module is None:
            continue
        tree = ast.parse(Path(module.__file__).read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if not isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef)):
                continue
            examples = doctest.DocTestParser().get_examples(ast.get_docstring(node) or "")
            if examples:
                name = getattr(node, "name", "module")
                yield f"{info.name}:{name}", "".join(e.source for e in examples)


def dotted(node):
    """``robot.ai.set_model`` for such an expression, else None."""
    parts = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    return ".".join(reversed([*parts, node.id])) if isinstance(node, ast.Name) else None


#: What these calls return.
RESULTS = {
    "Robot": RealRobotBackend, "RealRobotBackend": RealRobotBackend,
    "Webots": WebotsBackend, "WebotsBackend": WebotsBackend,
    "Trajectory": pib3.Trajectory, "from_json": pib3.Trajectory,
    "generate_trajectory": pib3.Trajectory, "sketch_to_trajectory": pib3.Trajectory,
    "image_to_sketch": pib3.Sketch, "solve_ik": pib3.IKSolution,
}


def variables(tree):
    """The block's own names: what it imports from pib3, robots, trajectories, ..."""
    pairs, found = [], {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and (node.module or "").split(".")[0] == "pib3":
            module = load(node.module)
            for name in node.names:
                if inspect.isclass(getattr(module, name.name, None)):
                    found[name.asname or name.name] = getattr(module, name.name)
        elif isinstance(node, ast.With):
            pairs += [(item.optional_vars, item.context_expr) for item in node.items]
        elif isinstance(node, ast.Assign) and len(node.targets) == 1:
            pairs.append((node.targets[0], node.value))
    for target, value in pairs:
        if isinstance(target, ast.Name) and isinstance(value, ast.Call) and dotted(value.func):
            cls = RESULTS.get(dotted(value.func).rpartition(".")[2])
            if cls is not None:
                found[target.id] = cls
                if cls is RealRobotBackend:
                    found[target.id + ".ai"] = AISubsystem
                    found[target.id + ".camera"] = CameraSubsystem
                elif cls is WebotsBackend:
                    found[target.id + ".ai"] = WebotsAISubsystem
                    found[target.id + ".camera"] = WebotsCameraSubsystem
    return found


def problems(code):
    """What is wrong with a block, as a list of sentences."""
    try:
        tree = ast.parse(code)
    except SyntaxError as exc:
        return [f"no valid Python: {exc}"]
    found = []
    known = {**OBJECTS, **variables(tree)}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and (node.module or "").split(".")[0] == "pib3":
            module = load(node.module)
            found += [f"{node.module} has no {a.name}" for a in node.names
                      if module is not None and not hasattr(module, a.name)
                      and not (hasattr(module, "__path__")
                               and importlib.util.find_spec(f"{node.module}.{a.name}"))]
        elif isinstance(node, ast.Attribute):
            owner = known.get(dotted(node.value))
            if owner is not None and not hasattr(owner, node.attr) \
                    and node.attr not in instance_attributes(owner):
                found.append(f"{dotted(node.value)} has no {node.attr}")
        elif isinstance(node, ast.Call) and dotted(node.func):
            owner, _, method = dotted(node.func).rpartition(".")
            function = getattr(known.get(owner), method, None)
            if owner == "" and hasattr(pib3, method):
                function = getattr(pib3, method)
            if not callable(function):
                continue
            try:
                names = inspect.signature(function).parameters
            except ValueError:
                continue
            if any(p.kind is p.VAR_KEYWORD for p in names.values()):
                continue
            found += [f"{dotted(node.func)} has no argument {k.arg}" for k in node.keywords
                      if k.arg and k.arg not in names]
    return found


def places_of_the_hand(code):
    """``(function, arm, place, options)`` for each call that names a place of the hand."""
    tree = ast.parse(code)
    values = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            values[node.targets[0].id] = node.value
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and dotted(node.func) and len(node.args) >= 2:
            function = dotted(node.func).rpartition(".")[2]
            if function not in ("move_hand", "solve_ik", "verify_ik"):
                continue
            place = values.get(node.args[1].id) if isinstance(node.args[1], ast.Name) else node.args[1]
            try:
                arm, place = ast.literal_eval(node.args[0]), ast.literal_eval(place)
                options = {k.arg: ast.literal_eval(k.value) for k in node.keywords
                           if k.arg in ("point", "pointing", "pen_length")}
            except (TypeError, ValueError):
                continue                                  # a variable: nothing to check
            yield function, arm, place, options


def instance_attributes(owner):
    """Attributes the constructors set: ``self.x = ...`` and dataclass fields."""
    names = set()
    for cls in owner.__mro__[:-1]:
        names |= set(getattr(cls, "__annotations__", {}))
        try:
            names |= set(re.findall(r"self\.(\w+)(?::[^=\n]+)? = ", inspect.getsource(cls)))
        except (OSError, TypeError):
            pass
    return names


@pytest.mark.parametrize("page", PAGES, ids=lambda p: str(p.relative_to(ROOT)))
def test_code_on_the_pages(page):
    wrong = [f"{page.name}:{line}: {text}" for line, code in blocks_of(page)
             for text in problems(code)]
    assert not wrong, "\n".join(wrong)


def test_the_hand_gets_to_every_place_in_the_documentation():
    """Nobody shall copy an example that ends with "out of reach"."""
    pages = [(f"{page.name}:{line}", code) for page in PAGES for line, code in blocks_of(page)]
    checked = 0
    for where, code in [*pages, *docstrings()]:
        for function, arm, place, options in places_of_the_hand(code):
            solution = pib3.solve_ik(arm, place, **options)
            assert solution, f"{where}: {function}({arm!r}, {place}): {solution.reason}"
            checked += 1
    assert checked > 15


def test_code_in_the_docstrings():
    wrong = [f"{place}: {text}" for place, code in docstrings() for text in problems(code)]
    assert not wrong, "\n".join(wrong)
