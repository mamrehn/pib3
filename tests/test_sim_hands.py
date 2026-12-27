"""The simulated hand model, with a stand-in for the ``mediapipe`` package."""

import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from pib3.backends import sim_ai
from pib3.backends.camera import Handedness, parse_detection_message
from pib3.backends.detection_messages import make_detection_array


class FakeLandmarker:
    """MediaPipe's HandLandmarker in VIDEO mode, as far as pib3 uses it."""

    def __init__(self, options):
        self.options = options
        self.times = []
        self.images = []
        self.answer = SimpleNamespace(hand_landmarks=[], handedness=[])

    def detect_for_video(self, image, time_ms):
        if self.times and time_ms <= self.times[-1]:
            raise ValueError("Input timestamp must be monotonically increasing.")
        self.times.append(time_ms)
        self.images.append(image.data)
        return self.answer

    def sees(self, *hands):
        """``("Right", 0.9)`` for each hand, all with the same points."""
        points = [SimpleNamespace(x=0.25 + i / 100, y=0.5) for i in range(21)]
        self.answer = SimpleNamespace(
            hand_landmarks=[points for _ in hands],
            handedness=[[SimpleNamespace(category_name=name, score=score)]
                        for name, score in hands],
        )

    def close(self):
        pass


@pytest.fixture
def mediapipe(monkeypatch):
    """MediaPipe 1.x: the Tasks API and no ``mp.solutions``."""
    package = ModuleType("mediapipe")
    package.ImageFormat = SimpleNamespace(SRGB="srgb")
    package.Image = lambda image_format, data: SimpleNamespace(data=data)
    tasks = ModuleType("mediapipe.tasks")
    python = ModuleType("mediapipe.tasks.python")
    python.BaseOptions = lambda **options: SimpleNamespace(**options)
    vision = ModuleType("mediapipe.tasks.python.vision")
    vision.RunningMode = SimpleNamespace(VIDEO="video")
    vision.HandLandmarkerOptions = lambda **options: SimpleNamespace(**options)
    vision.HandLandmarker = SimpleNamespace(create_from_options=FakeLandmarker)
    python.vision, tasks.python, package.tasks = vision, python, tasks
    for module in (package, tasks, python, vision):
        monkeypatch.setitem(sys.modules, module.__name__, module)


@pytest.fixture
def places(tmp_path, monkeypatch):
    """Empty folders for the weights, the program and the cache."""
    names = SimpleNamespace(**{name: tmp_path / name for name in ("script", "cwd", "cache")})
    for folder in vars(names).values():
        folder.mkdir()
    monkeypatch.setattr(sim_ai.sys, "argv", [str(names.script / "run.py")])
    monkeypatch.chdir(names.cwd)
    monkeypatch.delenv(sim_ai.WEIGHTS_DIR_VARIABLE, raising=False)
    monkeypatch.setattr(sim_ai, "CACHE_DIR", names.cache)
    return names


@pytest.fixture
def runner(mediapipe, places):
    (places.script / sim_ai.HAND_MODEL_FILE).write_bytes(b"the model")
    return sim_ai.MediaPipeHands()


def test_the_model_is_given_as_bytes(runner):
    """MediaPipe cannot open a path with umlauts on Windows."""
    assert runner._hands.options.base_options.model_asset_buffer == b"the model"
    assert runner._hands.options.running_mode == "video"


def test_a_hand_in_the_simulation_reads_like_one_from_the_robot(runner):
    image = np.zeros((200, 400, 3), np.uint8)
    image[:, :, 0] = 255                                    # blue, in BGR
    runner._hands.sees(("Right", 0.9), ("Left", 0.8))

    detections = runner.infer(image)
    right, left = parse_detection_message(make_detection_array("hand", detections, 400, 200))

    assert runner._hands.images[0][0, 0].tolist() == [0, 0, 255], "MediaPipe gets RGB"
    assert (right.handedness, left.handedness) == (Handedness.RIGHT, Handedness.LEFT)
    assert right.handedness == "right"
    assert right.wrist_position == pytest.approx((0.25, 0.5))
    assert len(right.landmarks) == 21
    assert (right.confidence, left.confidence) == pytest.approx((0.9, 0.8))


def test_every_image_gets_a_later_time(runner, monkeypatch):
    """Two images within a millisecond must not end the program."""
    monkeypatch.setattr(sim_ai.time, "monotonic_ns", lambda: 5_000_000)
    image = np.zeros((20, 20, 3), np.uint8)

    for _ in range(3):
        assert runner.infer(image) == []

    assert runner._hands.times == [5, 6, 7]


def test_the_hand_model_is_downloaded_once(places, monkeypatch):
    loads = []

    def download(url, target):
        loads.append(url)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(b"from the internet")

    monkeypatch.setattr(sim_ai, "download", download)

    first, second = sim_ai._hand_model_file(), sim_ai._hand_model_file()

    assert first == second == str(places.cache / "models" / sim_ai.HAND_MODEL_FILE)
    assert loads == [sim_ai.HAND_MODEL_URL]


def test_a_copy_next_to_the_program_needs_no_internet(places, monkeypatch):
    monkeypatch.setattr(sim_ai, "download", lambda url, target: pytest.fail("downloaded"))
    copy = places.script / sim_ai.HAND_MODEL_FILE
    copy.write_bytes(b"x")

    assert sim_ai._hand_model_file() == str(copy)


def test_without_internet_the_message_says_what_to_do(places, monkeypatch):
    def download(url, target):
        raise OSError("no route to host")

    monkeypatch.setattr(sim_ai, "download", download)

    with pytest.raises(RuntimeError, match="next to your program") as error:
        sim_ai._hand_model_file()
    assert sim_ai.HAND_MODEL_URL in str(error.value)
    assert not (places.cache / "models" / sim_ai.HAND_MODEL_FILE).exists()


def test_without_mediapipe_the_message_names_the_package(monkeypatch):
    monkeypatch.setitem(sys.modules, "mediapipe", None)

    with pytest.raises(ImportError, match="pip install mediapipe"):
        sim_ai.MediaPipeHands()
