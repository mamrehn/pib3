# Installation

You need **Python 3.11 or newer**, 64-bit, and about 450 MB of disk space.

!!! tip "Which Python?"
    Take 3.14 if you want pib3 to speak through your computer's loudspeakers: one
    package of the extra `audio` has not been released for 3.15 yet. Everything
    else works with 3.15, too.

## Install

=== "Windows"

    1. Install Python from the
       [Windows downloads page](https://www.python.org/downloads/windows/): the
       *Windows installer (64-bit)*. Tick **"Add python.exe to PATH"**.
    2. Install [Git for Windows](https://git-scm.com/download/win), or take the
       [command without Git](#without-git) below.
    3. Open a **new** PowerShell window:

    ```powershell
    mkdir $env:USERPROFILE\pib_project
    cd $env:USERPROFILE\pib_project
    py -m venv venv
    .\venv\Scripts\Activate.ps1
    pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"
    ```

=== "Linux and macOS"

    ```bash
    mkdir ~/pib_project && cd ~/pib_project
    python3 -m venv venv
    source venv/bin/activate
    pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"
    ```

Did it work?

```bash
python -c "import pib3; print('pib3', pib3.__version__)"
```

The next time, only go into the folder and activate the environment again
(`.\venv\Scripts\Activate.ps1` or `source venv/bin/activate`).

### Without Git

```bash
pip install --no-cache-dir https://github.com/mamrehn/pib3/archive/refs/heads/main.zip
```

---

## Extras

Motors, camera, AI on the robot, drawings and Webots need nothing else. These
groups are optional:

| Extra | Brings | You need it for |
|-------|--------|-----------------|
| `audio` | sounddevice, piper-tts | sound, recording and speech on **your** computer; on Linux run `sudo apt-get install libportaudio2` first |
| `sim` | ultralytics, mediapipe | AI models that look through the simulated camera in Webots |
| `toolbox` | roboticstoolbox-python, spatialmath-python | [the arms in the Robotics Toolbox](../api/kinematics.md#the-arms-in-the-robotics-toolbox) |
| `dev` | pytest, ruff, mypy, ... | [developing pib3](../contributing/development.md) |

```bash
pip install "pib3[audio] @ git+https://github.com/mamrehn/pib3.git"
pip install "pib3[audio,sim] @ git+https://github.com/mamrehn/pib3.git"
```

!!! warning "Older instructions mention `[robot]`, `[image]`, `[viz]` or `[all]`"
    Those groups no longer exist; what they brought is always installed. pip only
    warns about an unknown extra.

!!! note "A computer without a screen"
    pib3 uses `opencv-python`, the version that can open windows. On a server,
    replace it: `pip uninstall -y opencv-python`, then
    `pip install opencv-python-headless`. Never keep both: they overwrite each
    other's files.

---

## Update

```bash
pip uninstall -y pib3
pip install --no-cache-dir "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

`pip install --upgrade` alone is not enough: pip keeps an installed pib3 as long
as the version number is the same. What is new is in the
[changelog](https://github.com/mamrehn/pib3/blob/main/CHANGELOG.md).

---

## If it does not work

| Message | What to do |
|---------|------------|
| `Package 'pib3' requires a different Python` | Your Python is older than 3.11. `py --list` (Windows) or `python3 --version` shows what you have. |
| `Cannot find command 'git'` | Take the [command without Git](#without-git), or install Git and open a new terminal. |
| `No matching distribution found for onnxruntime` | The extra `audio` needs Python 3.14 or older. |
| `Microsoft Visual C++ 14.0 or greater is required` | A package has no ready-made file for your Python. That happens with a 32-bit Python: `py -c "import platform; print(platform.architecture())"` must say `64bit`. |
| `Activate.ps1 cannot be loaded because running scripts is disabled` | `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, then open PowerShell again. It needs no administrator. |
| `No module named 'pib3'` | The environment is not active. Activate it, see above. |
| `error: externally-managed-environment` | You are outside the environment `venv`. Activate it, see above. |
| `DLL load failed while importing cv2` | Install the [Visual C++ Redistributable](https://aka.ms/vs/17/release/vc_redist.x64.exe). |
| `Could not install packages ... path too long` | Move the folder close to the root of the drive, such as `C:\pib`. |
| `SSL: CERTIFICATE_VERIFY_FAILED` in a school or company | The network opens encrypted connections. Ask its administrator for the certificate, and set `PIP_CERT` to that file. |
| The robot does not answer | `pib3-diagnose --host <address>` says why. |

---

**Next:** [Quick Start](quickstart.md) | [Calibration](calibration.md)
