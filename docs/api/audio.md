# Audio System

Play sounds, speak and record, on the robot or on your computer, with the same
methods on the real robot and in Webots.

```python
from pib3 import AudioInput, AudioOutput, Robot, save_audio_file

with Robot(host="172.26.34.149") as robot:
    robot.speak("Hallo! Ich bin pib.")                       # the robot's own voice
    robot.play_file("sound.wav")                             # on the robot
    robot.play_file("sound.wav", output=AudioOutput.LOCAL)   # on your computer

    recording = robot.record_audio(duration=5.0)             # with its microphone
    recording = robot.record_audio(5.0, input_source=AudioInput.LOCAL)
    save_audio_file("recording.wav", recording)
    robot.play_audio(recording)
```

## Methods

| Method | What it does |
|--------|--------------|
| [`speak()`][pib3.backends.base.RobotBackend.speak] | say a text |
| [`play_audio()`][pib3.backends.base.RobotBackend.play_audio] | play samples |
| [`play_file()`][pib3.backends.base.RobotBackend.play_file] | play a WAV file of your computer |
| [`stop_audio()`][pib3.backends.base.RobotBackend.stop_audio] | silence: end the sound, drop what waits |
| [`set_volume()`][pib3.backends.base.RobotBackend.set_volume] | how loud, from 0 to 100 |
| [`record_audio()`][pib3.backends.base.RobotBackend.record_audio] | record for a fixed time |
| [`record_to_file()`][pib3.backends.base.RobotBackend.record_to_file] | record into a WAV file |
| [`set_audio_output()`][pib3.backends.base.RobotBackend.set_audio_output] / [`set_audio_input()`][pib3.backends.base.RobotBackend.set_audio_input] | change where this robot object plays and records by default |

Playing, speaking and recording never raise because of the sound system. If
something does not work, for example because this computer has no speaker, they
log the reason and return `False` (recording: `None`). They do raise if the
robot is asked for but was never connected.

## Where the sound goes

`output=` and `input_source=` name the device; without them the backend's
default counts.

| | `Robot` | `Webots` |
|---|---|---|
| default output | `AudioOutput.ROBOT` | `AudioOutput.LOCAL` |
| default input | `AudioInput.ROBOT` | `AudioInput.LOCAL` |
| `AudioOutput.LOCAL` | your computer | your computer |
| `AudioOutput.ROBOT` | the robot | your computer (the simulation has no speaker) |
| `AudioOutput.LOCAL_AND_ROBOT` | both, roughly at the same time | your computer, once |
| `AudioInput.LOCAL` | your computer's microphone | your computer's microphone |
| `AudioInput.ROBOT` | the robot's microphone | your computer's microphone |

```python
robot.set_audio_output(AudioOutput.LOCAL)     # from now on: this computer
robot.speak("Hallo")
robot.set_audio_output(None)                  # back to the robot
```

Local sound does not need the robot: `Robot()` without `connect()` can play,
speak and record on your computer.

## Audio data

pib3 works with 16-bit mono samples (`int16`) at 16000 samples per second, and
returns recordings like that. It accepts what numpy code usually produces:

- `int16` arrays, lists of whole numbers and `bytes` are samples already,
- floats from -1.0 to 1.0 are scaled to the full range,
- arrays read from 8- or 32-bit files (`uint8`, `int32`) are converted,
- stereo arrays `(samples, 2)` are mixed to mono,
- any `sample_rate=`; pib3 converts it for the device.

```python
import numpy as np

rate = 16000
t = np.arange(2 * rate) / rate                              # two seconds
tone = 0.5 * np.sin(2 * np.pi * 440 * t)                    # half volume

fade = np.linspace(0, 1, rate // 10)                        # no click at the ends
tone[:len(fade)] *= fade
tone[-len(fade):] *= fade[::-1]

robot.play_audio(tone, sample_rate=rate)
```

!!! tip "Calculate in floats"
    An `int16` array cannot be multiplied in place by a fade of floats; numpy
    raises an error. Do the maths in floats from -1.0 to 1.0 and hand those to
    `play_audio()`.

WAV files may have 8, 16, 24 or 32 bits, any sample rate, and one or two
channels.

## Speaking

`speak()` uses the robot's own voice on the robot, and
[Piper](https://github.com/OHF-Voice/piper1-gpl) on your computer. On a robot
that has no voice, pib3 generates the speech with Piper and streams it there.

```python
robot.speak("Hallo! Wie geht es dir?")               # German is the default
robot.speak("Hello! How are you?", language="en")    # an English voice
robot.speak("Hallo!", voice="M2")                    # another voice of the robot
robot.speak("Hello!", voice="en_US-lessac-medium")   # a Piper voice
```

- **Voices of the robot:** `"F1"` to `"F5"` (female) and `"M1"` to `"M5"`
  (male). In Webots, Piper's usual voice for the `language` takes their place.
- **Voices of Piper:** any name from
  [rhasspy/piper-voices](https://huggingface.co/rhasspy/piper-voices). Without
  a name, `"de_DE-thorsten-high"` speaks German and `"en_US-lessac-medium"`
  English. For other languages, name a voice. It is downloaded on first use (20
  to 110 MB) and kept in `~/.cache/pib3/piper_models/`.
- **`use_robot_tts=True`** (real robot) allows only the robot's voice, `False`
  only Piper. Without it, pib3 picks the one that suits `output` and `voice`,
  and takes the other if that fails.

## While the program goes on

With `block=False`, `speak()`, `play_audio()` and `play_file()` return at once.
Several texts are spoken one after the other, never at the same time:

```python
robot.speak("Ich drehe jetzt den Kopf.", block=False)
robot.set_joint(Joint.TURN_HEAD, 80.0)                      # moves while it speaks
robot.speak("Fertig.")                                      # waits for its turn
```

`disconnect()`, and with it the end of a `with` block, lets the last sentence
finish (at most 5 seconds). [`stop_audio()`][pib3.backends.base.RobotBackend.stop_audio]
silences everything at once. The emergency stop does not: it concerns the
motors only.

In Webots the simulation goes on while pib speaks, so joints that are moving
keep moving.

## Recording

```python
recording = robot.record_audio(duration=5.0)
if recording is None:
    print("No recording, see the message above.")
```

`record_audio()` takes an `AudioInput`; an `AudioOutput` raises a `TypeError`.
To react to sound while it comes in, subscribe to the robot's microphone:

```python
from pib3 import AudioStreamReceiver

receiver = AudioStreamReceiver()
with robot.subscribe_audio_stream(receiver.on_audio):
    robot.sleep(10)
receiver.save_wav("recording.wav")
```

::: pib3.backends.audio.AudioStreamReceiver
    options:
      heading_level: 3
      show_root_toc_entry: false

## Speakers and microphones of your computer

The robot has one speaker and one microphone. For the sound on your computer
you can choose:

```python
for device in robot.get_audio_output_devices():
    print(device)                              # [0] Built-in Speakers (output)

robot.set_audio_output_device("Headphones")    # part of the name
robot.set_audio_output_device(3)               # or the index
robot.set_audio_output_device(None)            # back to the system's default

robot.set_audio_input_device("USB Microphone")
print(robot.get_current_audio_input_device())
```

A name or index that does not exist raises a `ValueError` that lists the
devices there are. A device that cannot do the sample rate runs at its own; pib3
converts.

::: pib3.backends.audio.list_audio_devices
    options:
      heading_level: 3
      show_root_toc_entry: false

::: pib3.backends.audio.AudioDevice
    options:
      heading_level: 3
      show_root_toc_entry: false

## WAV files and conversion

::: pib3.backends.audio.load_audio_file
    options:
      heading_level: 3
      show_root_toc_entry: false

::: pib3.backends.audio.save_audio_file
    options:
      heading_level: 3
      show_root_toc_entry: false

::: pib3.backends.audio.resample_audio
    options:
      heading_level: 3
      show_root_toc_entry: false

::: pib3.backends.audio.PiperTTS
    options:
      heading_level: 3
      show_root_toc_entry: false

## ROS Topics and Services

The audio system talks to the robot through these topics and services (see
[Robot ROS Interface](../architecture/robot-interface.md) for the connection).
All audio is signed 16-bit mono PCM in a `std_msgs/msg/Int16MultiArray`; the
message has no rate field, so the rate is fixed per topic.

| Name | Kind | Direction | Format |
|------|------|-----------|--------|
| `/audio_playback` | topic | client → robot | 44.1 kHz; played at once, consecutive messages without gaps |
| `/clear_playback_queue` | service | client → robot | drops what the robot has not played yet |
| `/audio_stream` | topic | robot → client | 16 kHz (the robot falls back to its microphone's own rate if it lacks 16 kHz), 1024 samples per message |
| `/play_audio_from_speech` | service | client → robot | text to speech on the robot |
| `/play_audio_from_file` | service | client → robot | plays a WAV file that is already on the robot |
| `/set_volume` | service | client → robot | volume of the robot's loudspeaker, `percent` 0 to 100 |

pib3 resamples to 44.1 kHz before it publishes to `/audio_playback`
(`ROBOT_PLAYBACK_SAMPLE_RATE`); audio sent at another rate plays too fast or
too slow. It sends long sounds in pieces of a few seconds, because rosbridge
closes a connection that sends a message of more than 10 MB.

`/play_audio_from_speech` (`datatypes/srv/PlayAudioFromSpeech`) takes `speech`
(the text), `gender` (the voice: `F1` to `F5`, `M1` to `M5`), `language`,
`join` (wait until playback has finished) and `tts_engine` (empty selects the
robot's local voice). `/play_audio_from_file`
(`datatypes/srv/PlayAudioFromFile`) takes `filepath`, an absolute path **on the
robot**, and `join`. There is no way to upload a file to the robot; to play your
own audio, stream it to `/audio_playback`, which is what `AudioOutput.ROBOT`
does.

## Installation

The robot's voice, speaker and microphone work with a plain pib3. Sound on your
computer needs the `audio` extra (sounddevice and piper-tts, about 110 MB):

```bash
pip install "pib3[audio] @ git+https://github.com/mamrehn/pib3.git"
```

On Linux, install PortAudio first:

```bash
sudo apt-get install libportaudio2 portaudio19-dev
```

## Troubleshooting

**"sounddevice is required to play and record audio on this computer"**: install
the `audio` extra, on Linux together with PortAudio (see above).

**"piper-tts is required for text-to-speech on this computer"**: install the
`audio` extra, or let the robot speak (`output=AudioOutput.ROBOT`).

**No sound on this computer:** `robot.get_current_audio_output_device()` shows
which device is used; choose another with `set_audio_output_device()`.

**The recording is silent or `None`:** check
`robot.get_current_audio_input_device()`, and whether the program may use the
microphone (macOS: System Settings → Privacy & Security → Microphone; Windows:
Settings → Privacy & security → Microphone).

**No sound on the robot:** `robot.is_connected` must be `True`. Another program
may have turned the volume down: `robot.set_volume(70)`.

## See Also

- [Base Backend](backends/base.md) - the methods both backends share
- [Real Robot](backends/robot.md)
- [Webots Simulation](backends/webots.md)
