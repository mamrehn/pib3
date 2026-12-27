# Code Style Guide

Conventions for pib3. Many people who read this code are learning to program: readable beats clever.

## Python Style

[PEP 8](https://peps.python.org/pep-0008/), with lines of up to 100 characters.

### Imports

```python
# Standard library
import math
from pathlib import Path
from typing import Dict, List, Optional

# Third-party
import numpy as np
from PIL import Image

# Local
from pib3.config import TrajectoryConfig
from pib3.types import Sketch, Stroke
```

Import large or optional packages (`cv2`, `sounddevice`, `ultralytics`, `mediapipe`) inside the function that needs them, so that `import pib3` stays quick and works without them.

### Names

| What | Style | Example |
|------|-------|---------|
| Modules, functions, methods, variables | lowercase with underscores | `image_to_sketch()` |
| Classes | CamelCase | `TrajectoryConfig` |
| Constants | uppercase with underscores | `DEFAULT_HOST` |
| Private | leading underscore | `_to_backend_format()` |

Say the unit in the name or in the docstring when a number has one: `max_reach_mm`, `timeout` in seconds.

## Type Hints

Public functions have type hints:

```python
from typing import Dict, List, Optional, Union

from pib3 import Joint


def get_joints(
    names: Union[str, List[Union[str, Joint]], None] = None,
    unit: str = "percent",
    timeout: Optional[float] = None,
) -> Dict[str, float]:
    """Read several joint positions."""
    ...
```

## Docstrings

Google style. The first line says what the function does for its caller. Everything a caller has to know belongs here: units, what happens without a connection, which exceptions there are.

```python
from typing import Optional

from pib3 import ImageConfig, Sketch


def image_to_sketch(image, config: Optional[ImageConfig] = None) -> Sketch:
    """Turn a picture into strokes that the robot can draw.

    Args:
        image: Path of a picture, a NumPy array, or a PIL image.
        config: How to find the lines. None uses the defaults.

    Returns:
        The strokes, with coordinates from 0 to 1.

    Raises:
        FileNotFoundError: If there is no such file.

    Examples:
        >>> sketch = image_to_sketch("drawing.png")
        >>> print(len(sketch), "strokes")
    """
    ...
```

!!! note "`Examples:`, not `Example:`"
    The API pages are built from the docstrings. Only the plural is shown as code there.

`tests/test_docs.py` checks the code in all docstrings and on all pages of this documentation: it must be valid Python and use only names, methods and arguments that pib3 has.

## Error Handling

Say what is wrong **and what to do about it**. The reader is often a student whose program worked a minute ago.

```python
def check_threshold(threshold: int) -> None:
    # Good: a specific exception that names the value and the allowed range
    if not 0 <= threshold <= 255:
        raise ValueError(f"threshold must be 0-255, got {threshold}")
```

- Mistakes of the caller (wrong unit, unknown joint) raise `ValueError` or `TypeError` right away, before anything moves.
- Things that can go wrong while a robot is running (a lost message, a missing picture) return `False`, `None` or an empty list, and log a hint. A program should not crash in the middle of a movement because of one lost camera image.
- Hints for beginners belong in `pib3/backends/hints.py`, in German and English.

## Threads

- Callbacks from the robot arrive in other threads: protect shared values with a lock, and keep callbacks short.
- Never wait without a time limit, and never with a bare `time.sleep()` in a function that `stop()` has to interrupt.

## Testing

Every fix starts with a test that shows the bug. Tests need neither a robot nor Webots: `tests/fake_robot.py` is a small rosbridge server that behaves like pib, and `tests/fake_webots.py` replaces Webots' `controller` module.

```python
import numpy as np
import pytest

from pib3 import ImageConfig, Sketch, image_to_sketch


@pytest.fixture
def circle():
    """A black circle on white paper."""
    import cv2

    picture = np.full((200, 200), 255, dtype=np.uint8)
    cv2.circle(picture, (100, 100), 60, 0, 5)
    return picture


class TestImageToSketch:
    def test_finds_the_circle(self, circle):
        sketch = image_to_sketch(circle)
        assert isinstance(sketch, Sketch)
        assert len(sketch) > 0

    def test_missing_file(self):
        with pytest.raises(FileNotFoundError):
            image_to_sketch("there_is_no_such_file.png")

    @pytest.mark.parametrize("threshold", [64, 128, 192])
    def test_threshold(self, circle, threshold):
        assert len(image_to_sketch(circle, ImageConfig(threshold=threshold))) > 0
```

- Test what a user sees (positions, return values, messages), not how it is done inside.
- Wait for a condition with a time limit instead of sleeping for a fixed time.
- Never play or record real sound, never open a window, and never listen to the keyboard in a test: connect with `estop_keys=False, stop_button=False`.

## Comments

Explain why, not what:

```python
def limit(speed: float) -> float:
    # The servos ignore speeds below 1 deg/s and then never arrive.
    return max(1.0, speed)
```
