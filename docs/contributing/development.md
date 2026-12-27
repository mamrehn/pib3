# Development Setup

Complete guide for setting up a development environment.

## Prerequisites

- Python 3.11 or newer, 64-bit
- Git
- A code editor (VS Code, PyCharm, etc.)

## Fork and Clone

```bash
# Fork the repository on GitHub, then clone your fork
git clone https://github.com/YOUR_USERNAME/pib3.git
cd pib3

# Add upstream remote
git remote add upstream https://github.com/mamrehn/pib3.git
```

## Virtual Environment

### Linux / macOS

```bash
python -m venv venv
source venv/bin/activate
```

### Windows

```cmd
python -m venv venv
venv\Scripts\activate
```

## Install Dependencies

```bash
# Install in editable mode with the dev dependencies
pip install -e ".[dev]"

# Add the simulated-AI models (ultralytics, mediapipe) for work on sim perception,
# and the toolbox to compare the arm model with
pip install -e ".[sim,toolbox,dev]"
```

## Verify Installation

```bash
# Check import works
python -c "import pib3; print(pib3.__version__)"

# Run tests
pytest

# Run with coverage
pytest --cov=pib3 --cov-report=html
```

The tests need neither a robot nor Webots, play no sound and open no window.

## Project Structure

```
pib3/
├── pib3/                    # Source code
│   ├── __init__.py            # Public API
│   ├── config.py              # Configuration classes
│   ├── types.py               # Joint, HandPose, Sketch, ...
│   ├── image.py               # Picture -> strokes
│   ├── kinematics.py          # Place of the hand <-> angles of the arm
│   ├── trajectory.py          # Strokes -> movement of the arm
│   ├── dh_model.py            # The arms for the Robotics Toolbox (extra "toolbox")
│   ├── safety.py              # Emergency stop: keys, stop button
│   ├── backends/
│   │   ├── base.py              # What Robot and Webots have in common
│   │   ├── robot.py             # The real robot
│   │   ├── rosbridge.py         # Its network connection
│   │   ├── webots.py            # The simulated robot
│   │   ├── camera.py            # Images and AI results
│   │   ├── sim_ai.py            # AI models for Webots, on your computer
│   │   ├── audio.py             # Sound and speech
│   │   └── hints.py             # diagnose() and hints, German and English
│   ├── tools/                 # Command-line tools
│   └── resources/             # Joint limits, URDF, meshes
├── examples/                # Programs to run and change
├── tests/                   # Tests, with a simulated robot and a fake Webots
├── docs/                    # This documentation
└── pyproject.toml           # Package configuration
```

## Development Workflow

### 1. Create a Branch

```bash
# Sync with upstream
git fetch upstream
git checkout main
git merge upstream/main

# Create feature branch
git checkout -b feature/your-feature-name
```

### 2. Make Changes

Edit code, add tests, update documentation as needed. [Code Style](code-style.md) describes how pib3 is written, and how it is tested without a robot.

### 3. Run Tests

```bash
# Run all tests
pytest

# In parallel (pip install pytest-xdist)
pytest -n 4

# Run specific test file
pytest tests/test_safety.py

# Run with verbose output
pytest -v

# Run tests matching a pattern
pytest -k "test_sketch"
```

### 4. Check Code Quality

```bash
# Find mistakes such as unknown names and unused imports
ruff check --select F,E9 pib3 examples tests

# Check types
mypy pib3
```

### 5. Commit and Push

```bash
git add pib3/the_file_you_changed.py tests/its_test.py
git commit -m "Describe the change from the user's point of view"
git push origin feature/your-feature-name
```

### 6. Submit Pull Request

Go to GitHub and create a pull request from your branch.

## Running Documentation Locally

```bash
# Install docs dependencies
pip install mkdocs-material "mkdocstrings[python]" pymdown-extensions

# Serve documentation locally
mkdocs serve

# Open http://localhost:8000 in browser
```

## Testing with Webots and a Robot

### Webots Simulator

Set up a project as described under [Webots](../api/backends/webots.md), and use `examples/webots_camera_check.py` as the controller. It checks movements, camera, AI and IMU, and prints one line per check.

### Real Robot

```bash
export PIB3_HOST=172.26.34.149      # Windows: set PIB3_HOST=172.26.34.149
python tests/diagnose_connection.py
```

It moves nothing. It prints what works and what does not: network, motor current, motors, camera.

## Common Tasks

### Adding a New Feature

1. Create feature branch
2. Write tests first
3. Implement feature: for both robots, or say in the docstring for which one
4. Add documentation, and an entry in `CHANGELOG.md`
5. Submit PR

### Fixing a Bug

1. Write a failing test that reproduces the bug
2. Fix the bug
3. Verify test passes
4. Submit PR with test and fix

### Updating Documentation

```bash
# Edit docs/*.md files
# Preview changes
mkdocs serve

# Documentation is automatically deployed on merge to main
```

### Regenerating URDF

If you modify the Webots proto file (a test reminds you):

```bash
cd pib3/resources
python -m pib3.tools.proto_converter pib.proto pib_model.urdf
```

## Environment Variables

| Variable | Purpose | Default |
|----------|---------|---------|
| `PIB3_HOST` | Address of the robot for `Robot()` and the tools without `--host` | 172.26.34.149 |
| `PIB3_LANG` | Language of hints and `diagnose()`: `de` or `en` | the computer's language |
| `PIB3_WEIGHTS_DIR` | Folder in which `Webots` looks for AI model files first | none |

To see what pib3 does in detail, turn on Python's debug messages:

```python
import logging

logging.basicConfig(level=logging.DEBUG)
```

## Troubleshooting

### Import Errors

```bash
# Ensure you're in the virtual environment
which python  # Should show venv path

# Reinstall in editable mode
pip install -e ".[dev]"
```

### Test Failures

```bash
# Run with verbose output
pytest -v --tb=long

# Run single failing test
pytest tests/test_file.py::test_function -v
```

### Documentation Build Errors

```bash
# Shows broken links and unknown names as errors
mkdocs build --strict

# Checks the code on all pages
pytest tests/test_docs.py
```
