"""
Audio for pib: play, record and speak, on this computer or on the robot.

Most programs use the methods of ``robot`` and never touch the classes here::

    with Robot(host="...") as robot:
        robot.speak("Hallo, ich bin pib!")                     # on the robot
        robot.play_file("sound.wav", output=AudioOutput.LOCAL)  # on this computer
        audio = robot.record_audio(duration=5.0)                # the robot's microphone
        save_audio_file("recording.wav", audio)

Audio data is always 16-bit mono (int16), at 16000 samples per second unless
you name another rate. Functions that take audio also accept what numpy code
usually produces, floats from -1.0 to 1.0 (see :func:`to_int16`).

Playing and recording on this computer needs the optional ``audio`` extra
(sounddevice, piper-tts); on Linux also PortAudio: ``sudo apt-get install
libportaudio2 portaudio19-dev``. The robot's own voice, speakers and
microphone work without it.
"""

import io
import logging
import math
import re
import sys
import threading
import time
import urllib.error
import wave
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import TYPE_CHECKING, Any, BinaryIO, List, Optional, Sequence, Tuple, Union

import numpy as np

from .._download import CACHE_DIR, download
from .._threads import BackgroundWorker, wait
from .hints import hint

if TYPE_CHECKING:
    from .rosbridge import RosConnection, Subscription

logger = logging.getLogger(__name__)

#: What the functions here accept as audio; see :func:`to_int16`.
AudioData = Union[bytes, np.ndarray, Sequence[float]]

_AUDIO_EXTRA = '    pip install "pib3[audio] @ git+https://github.com/mamrehn/pib3.git"'
_SOUNDDEVICE_HELP = (
    "sounddevice is required to play and record audio on this computer.\n"
    + ("On Linux, first install PortAudio:\n"
       "    sudo apt-get install libportaudio2 portaudio19-dev\n"
       "Then install" if sys.platform.startswith("linux") else "Install")
    + f" the audio extra:\n{_AUDIO_EXTRA}"
)

_sounddevice_module: Any = None


def _sounddevice() -> Any:
    """The ``sounddevice`` package, imported when it is first needed.

    Raises:
        ImportError: with installation help, if the package, the PortAudio
            library or a sound system (SSH, virtual machine) is missing.
    """
    global _sounddevice_module
    if _sounddevice_module is None:
        try:
            import sounddevice
        except Exception as exc:
            raise ImportError(f"{_SOUNDDEVICE_HELP}\n(The reason: {exc})") from exc
        _sounddevice_module = sounddevice
    return _sounddevice_module


def __getattr__(name: str) -> Any:
    if name == "HAS_SOUNDDEVICE":
        try:
            _sounddevice()
        except ImportError:
            return False
        return True
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


# ==================== CONSTANTS ====================

DEFAULT_SAMPLE_RATE = 16000
DEFAULT_CHANNELS = 1
DEFAULT_SAMPLE_WIDTH = 2  # 16-bit = 2 bytes
DEFAULT_CHUNK_SIZE = 1024

# The robot's audio_player node plays everything that arrives on
# /audio_playback with its SPEECH_ENCODING, 44100 Hz mono int16
# (voice_assistant/audio_player.py). The message carries no sample rate, so
# audio published at another rate plays at the wrong speed and pitch.
ROBOT_PLAYBACK_SAMPLE_RATE = 44100

# Nominal rate of the robot's /audio_stream microphone topic
# (ros_audio_io/audio_streamer.py, MIC_RATE). The streamer falls back to the
# microphone's own rate if it lacks this one; the get_mic_configuration
# service reports the real value.
ROBOT_MIC_SAMPLE_RATE = 16000

# Piper TTS settings
PIPER_MODEL_DIR = CACHE_DIR / "piper_models"
DEFAULT_PIPER_VOICE = "de_DE-thorsten-high"  # German Thorsten voice
#: The voice for a language, for programs that name none.
PIPER_VOICES = {"de": DEFAULT_PIPER_VOICE, "en": "en_US-lessac-medium"}
_PIPER_VOICES_URL = "https://huggingface.co/rhasspy/piper-voices/resolve/main"


# ==================== AUDIO ENUMS ====================


class AudioOutput(Enum):
    """
    Where to play audio.

    Attributes:
        LOCAL: The speakers of this computer.
        ROBOT: The robot's speakers.
        LOCAL_AND_ROBOT: Both, started at about the same time.

    Note:
        In Webots all three play on this computer: the simulated robot has no
        speakers.
    """
    LOCAL = "local"
    ROBOT = "robot"
    LOCAL_AND_ROBOT = "local_and_robot"


class AudioInput(Enum):
    """
    Which microphone to record from.

    Attributes:
        LOCAL: The microphone of this computer.
        ROBOT: The robot's microphone. In Webots this is LOCAL too.
    """
    LOCAL = "local"
    ROBOT = "robot"


# ==================== AUDIO DATA ====================

#: A float array whose loudest sample is above this holds int16 values, not
#: samples from -1.0 to 1.0 that overshoot a little.
_NORMALIZED_PEAK = 8.0


def to_int16(data: AudioData) -> np.ndarray:
    """
    Audio data as the mono int16 samples pib3 works with.

    - ``bytes`` are 16-bit samples, as in a WAV file.
    - Whole numbers are 16-bit samples already. Arrays read from 8- or 32-bit
      files are converted: ``uint8``, where 128 is silence, and whole numbers
      far beyond the 16-bit range.
    - Floats from -1.0 to 1.0 become -32767 to 32767. A float array with much
      larger values holds int16 samples and is only rounded.
    - An array with two dimensions ``(samples, channels)`` is mixed to mono.

    Values beyond the 16-bit range are clipped.

    Raises:
        ValueError: if the data holds no numbers, or NaN or infinity.
    """
    if isinstance(data, (bytes, bytearray, memoryview)):
        return np.frombuffer(data, dtype="<i2")
    audio = np.asarray(data)
    if audio.size == 0:
        return np.zeros(0, dtype=np.int16)
    if audio.dtype.kind not in "iuf" or audio.ndim > 2:
        raise ValueError(
            f"Audio must be bytes or an array of numbers, one per sample; "
            f"got {type(data).__name__} of {audio.dtype}, shape {audio.shape}."
        )
    if audio.dtype == np.int16 and audio.ndim == 1:
        return audio
    samples = audio.astype(np.float64)
    if not np.isfinite(samples).all():
        raise ValueError("The audio contains NaN or infinite samples.")
    peak = np.abs(samples).max()
    if audio.dtype.kind == "f" and peak <= _NORMALIZED_PEAK:
        samples *= 32767.0
    elif audio.dtype == np.uint8:
        samples = (samples - 128.0) * 256.0
    elif audio.dtype.kind != "f" and peak > 2 ** 20:      # a sum of int16 sounds stays below that
        samples /= 65536.0
    if samples.ndim == 2:
        # (samples, channels); some packages have it the other way round.
        channel_axis = 0 if samples.shape[0] <= 8 < samples.shape[1] else 1
        samples = samples.mean(axis=channel_axis)
    return np.clip(np.rint(samples), -32768, 32767).astype(np.int16)


def resample_audio(
    audio: np.ndarray,
    orig_rate: int,
    target_rate: int = DEFAULT_SAMPLE_RATE,
) -> np.ndarray:
    """
    Convert audio to another sample rate; duration and pitch stay the same.

    Frequencies the new rate cannot represent are filtered out first, so that
    they do not come back as noise.

    Args:
        audio: Audio data (see :func:`to_int16`).
        orig_rate: Its sample rate in Hz.
        target_rate: The new sample rate in Hz.

    Returns:
        The audio as int16 samples at ``target_rate``.
    """
    samples = to_int16(audio)
    orig_rate, target_rate = int(orig_rate), int(target_rate)
    if orig_rate <= 0 or target_rate <= 0:
        raise ValueError(f"Sample rates must be positive, got {orig_rate} and {target_rate}")
    if orig_rate == target_rate or not len(samples):
        return samples
    divisor = math.gcd(orig_rate, target_rate)
    resampled = _resample(samples.astype(np.float64), target_rate // divisor, orig_rate // divisor)
    return np.clip(np.rint(resampled), -32768, 32767).astype(np.int16)


def _resample(samples: np.ndarray, up: int, down: int) -> np.ndarray:
    """``samples`` at ``up / down`` times their rate, behind a low-pass filter.

    Computes what ``scipy.signal.resample_poly`` does, but scipy would add more
    than 100 MB to every installation.
    """
    # The filter, at `up` times the old rate: a sinc under a Kaiser window.
    half = 10 * max(up, down)
    low_pass = np.sinc(np.arange(-half, half + 1) / max(up, down)) * np.kaiser(2 * half + 1, 5.0)
    low_pass *= up / low_pass.sum()

    # A new sample is a weighted sum of `taps` old ones. The weights depend on
    # where between two old samples it lies: there are `up` such places.
    taps = 2 * half // up + 1
    padded = np.zeros(taps * up)
    padded[:2 * half + 1] = low_pass
    weights = padded.reshape(taps, up).T
    old = np.lib.stride_tricks.sliding_window_view(np.pad(samples, taps), taps)

    count = -(-len(samples) * up // down)
    out = np.empty(count)
    step = max(1, 2 ** 20 // taps)
    for begin in range(0, count, step):
        position = np.arange(begin, min(begin + step, count)) * down - half
        first = -(-position // up)
        out[begin:begin + step] = np.einsum("ij,ij->i", weights[first * up - position], old[first + taps])
    return out


def load_audio_file(filepath: Union[str, Path, BinaryIO]) -> Tuple[np.ndarray, int]:
    """
    Load a WAV file (8, 16, 24 or 32 bit).

    Stereo is mixed to mono; of more than two channels the first is taken,
    because on a microphone array that is the processed one.

    Args:
        filepath: Path to the WAV file, or a file opened in binary mode.

    Returns:
        ``(samples, sample_rate)``, the samples as an int16 array.

    Raises:
        FileNotFoundError: if there is no such file.
        ValueError: if it is not a WAV file pib3 can read, e.g. an MP3.
    """
    try:
        source: Any = filepath if hasattr(filepath, "read") else str(filepath)
        with wave.open(source, "rb") as wav_file:
            sample_rate = wav_file.getframerate()
            channels = wav_file.getnchannels()
            width = wav_file.getsampwidth()
            frames = wav_file.readframes(wav_file.getnframes())
    except (wave.Error, EOFError) as exc:
        raise ValueError(
            f"{filepath} is not a WAV file that pib3 can read ({exc}). Save it as "
            f"a WAV file with 16-bit PCM, e.g. with Audacity."
        ) from exc

    frames = frames[:len(frames) - len(frames) % (width * channels)]
    audio: np.ndarray
    if width == 1:                             # unsigned, 128 is silence
        audio = (np.frombuffer(frames, dtype=np.uint8).astype(np.int16) - 128) * 256
    elif width == 2:
        audio = np.frombuffer(frames, dtype="<i2")
    elif width == 3:                           # keep the upper two bytes
        audio = np.frombuffer(frames, dtype=np.uint8).reshape(-1, 3)[:, 1:].copy()
        audio = audio.view("<i2").ravel()
    elif width == 4:
        audio = (np.frombuffer(frames, dtype="<i4") >> 16).astype(np.int16)
    else:
        raise ValueError(f"{filepath}: {8 * width}-bit samples are not supported.")

    if channels == 2:
        audio = audio.reshape(-1, 2).mean(axis=1).astype(np.int16)
    elif channels > 2:
        audio = audio.reshape(-1, channels)[:, 0]
    return audio, sample_rate


def save_audio_file(
    filepath: Union[str, Path],
    audio: AudioData,
    sample_rate: int = DEFAULT_SAMPLE_RATE,
) -> None:
    """
    Save audio as a 16-bit mono WAV file.

    Args:
        filepath: Output file path.
        audio: Audio data (see :func:`to_int16`).
        sample_rate: Its sample rate in Hz.
    """
    samples = to_int16(audio)
    with wave.open(str(filepath), "wb") as wav_file:
        wav_file.setnchannels(DEFAULT_CHANNELS)
        wav_file.setsampwidth(DEFAULT_SAMPLE_WIDTH)
        wav_file.setframerate(int(sample_rate))
        wav_file.writeframes(samples.astype("<i2").tobytes())


# ==================== AUDIO DEVICES ====================


@dataclass
class AudioDevice:
    """
    A speaker or microphone of this computer.

    Attributes:
        index: Device index for sounddevice.
        name: Human-readable device name.
        channels: Number of channels supported.
        sample_rate: Default sample rate.
        is_input: True if this is an input (microphone) device.
        is_output: True if this is an output (speaker) device.
    """
    index: int
    name: str
    channels: int
    sample_rate: float
    is_input: bool
    is_output: bool

    def __str__(self) -> str:
        kinds = [kind for kind, has in (("input", self.is_input), ("output", self.is_output))
                 if has]
        return f"[{self.index}] {self.name} ({', '.join(kinds)})"


#: How a device can be chosen: its index, a part of its name, or an AudioDevice.
DeviceType = Union[int, str, AudioDevice]


def list_audio_devices(
    input: bool = True,
    output: bool = True,
) -> List[AudioDevice]:
    """
    List this computer's audio devices.

    Args:
        input: Include input (microphone) devices.
        output: Include output (speaker) devices.

    Returns:
        List of AudioDevice objects matching the criteria.

    Raises:
        ImportError: If sounddevice is not available.

    Examples:
        >>> # List all devices
        >>> devices = list_audio_devices()
        >>>
        >>> # List only microphones
        >>> mics = list_audio_devices(input=True, output=False)
        >>>
        >>> # List only speakers
        >>> speakers = list_audio_devices(input=False, output=True)
    """
    devices = []
    for index, info in enumerate(_sounddevice().query_devices()):
        inputs, outputs = info["max_input_channels"], info["max_output_channels"]
        if (input and inputs > 0) or (output and outputs > 0):
            devices.append(AudioDevice(
                index=index,
                name=info["name"],
                channels=max(inputs, outputs),
                sample_rate=info["default_samplerate"],
                is_input=inputs > 0,
                is_output=outputs > 0,
            ))
    return devices


def list_audio_input_devices() -> List[AudioDevice]:
    """
    List available audio input (microphone) devices.

    .. deprecated:: Use list_audio_devices(input=True, output=False) instead.

    Returns:
        List of AudioDevice objects that support input.
    """
    return list_audio_devices(input=True, output=False)


def list_audio_output_devices() -> List[AudioDevice]:
    """
    List available audio output (speaker) devices.

    .. deprecated:: Use list_audio_devices(input=False, output=True) instead.

    Returns:
        List of AudioDevice objects that support output.
    """
    return list_audio_devices(input=False, output=True)


def _default_device(kind: str) -> Optional[AudioDevice]:
    try:
        index = _sounddevice().query_devices(kind=kind)["index"]
        return next((d for d in list_audio_devices() if d.index == index), None)
    except Exception:       # sounddevice raises if the system has no default
        return None


def get_default_audio_input_device() -> Optional[AudioDevice]:
    """The system's default microphone, or None if there is none."""
    return _default_device("input")


def get_default_audio_output_device() -> Optional[AudioDevice]:
    """The system's default speaker, or None if there is none."""
    return _default_device("output")


def find_audio_device(device: DeviceType, kind: str) -> AudioDevice:
    """
    The device that an index, a part of its name or an AudioDevice stands for.

    Args:
        device: What to look for. Upper and lower case do not matter.
        kind: ``"input"`` or ``"output"``.

    Raises:
        ValueError: if there is no such device, naming those that exist.
    """
    if isinstance(device, AudioDevice):
        return device
    devices = list_audio_devices(input=kind == "input", output=kind == "output")
    if isinstance(device, int) and not isinstance(device, bool):
        found = [d for d in devices if d.index == device]
    elif isinstance(device, str):
        found = [d for d in devices if device.lower() in d.name.lower()]
    else:
        raise ValueError(
            f"An audio device is an index, a name or an AudioDevice, got {device!r}.")
    if not found:
        known = ", ".join(str(d) for d in devices) or "none"
        raise ValueError(f"There is no {kind} device {device!r}. Available: {known}.")
    return found[0]


class _LocalDevice:
    """What the player and the recorder share: the choice of their device."""

    _kind = ""

    def __init__(self, device: Optional[DeviceType] = None):
        """
        Args:
            device: Index, part of the name or AudioDevice; None = the
                system's default.

        Raises:
            ImportError: if this computer cannot play or record audio.
        """
        _sounddevice()
        self._device: Optional[int] = None
        self.set_device(device)

    @property
    def device(self) -> Optional[int]:
        """Index of the chosen device; None = the system's default."""
        return self._device

    def set_device(self, device: Optional[DeviceType]) -> None:
        """Choose the device: an index, a part of its name, an AudioDevice or None."""
        self._device = None if device is None else find_audio_device(device, self._kind).index

    def _open(self, stream_type: str, sample_rate: int) -> Tuple[Any, int]:
        """A mono stream at ``sample_rate``, or at the device's own rate if it
        cannot do that; and the rate it runs at."""
        sounddevice = _sounddevice()
        rate = int(sample_rate)
        make = getattr(sounddevice, stream_type)
        try:
            return make(samplerate=rate, channels=1, dtype="int16", device=self._device), rate
        except sounddevice.PortAudioError:
            own = int(sounddevice.query_devices(self._device, self._kind)["default_samplerate"])
            if own == rate:
                raise
            return make(samplerate=own, channels=1, dtype="int16", device=self._device), own


# ==================== THIS COMPUTER ====================


class LocalAudioPlayer(_LocalDevice):
    """Plays audio on this computer. A new sound replaces the one still playing."""

    _kind = "output"

    def __init__(self, device: Optional[DeviceType] = None):
        super().__init__(device)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._finished = threading.Event()
        self._finished.set()

    def play(
        self,
        data: AudioData,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        block: bool = True,
    ) -> bool:
        """
        Play audio.

        Args:
            data: Audio data (see :func:`to_int16`).
            sample_rate: Its sample rate in Hz.
            block: If True, wait until it has been played or :meth:`stop` was
                called.

        Returns:
            True if playback started.
        """
        audio = to_int16(data)
        with self._lock:
            self.stop()
            # Events per sound: a late stop() must not end the next one. They
            # are in place before the device opens, which can take a while: a
            # stop() in between holds for this sound.
            stop, finished = threading.Event(), threading.Event()
            self._stop_event, self._finished = stop, finished
            stream: Any = None
            try:
                stream, rate = self._open("OutputStream", sample_rate)
                stream.start()
                audio = resample_audio(audio, sample_rate, rate)
                threading.Thread(target=self._write, args=(stream, audio, rate, stop, finished),
                                 name="pib3 audio", daemon=True).start()
            except BaseException as exc:
                if stream is not None:
                    stream.close()
                finished.set()
                if not isinstance(exc, Exception):
                    raise
                logger.warning("Cannot play audio on this computer: %s", exc)
                return False
        if block:
            try:
                wait(finished)
            except BaseException:
                self.stop()
                raise
        return True

    @property
    def finished(self) -> threading.Event:
        """Set when the sound that was started last has ended (or none was)."""
        return self._finished

    @staticmethod
    def _write(stream: Any, audio: np.ndarray, sample_rate: int,
               stop: threading.Event, finished: threading.Event) -> None:
        chunk = max(1, int(sample_rate) // 20)
        try:
            for start in range(0, len(audio), chunk):
                if stop.is_set():
                    stream.abort()
                    break
                stream.write(audio[start:start + chunk].reshape(-1, 1))
            else:
                stream.stop()              # waits for what is still buffered
        except Exception as exc:
            logger.warning("Audio playback on this computer broke off: %s", exc)
        finally:
            stream.close()
            finished.set()

    def stop(self) -> None:
        """Stop the sound that is playing."""
        self._stop_event.set()
        wait(self._finished, timeout=1.0)

    def is_playing(self) -> bool:
        """Whether a sound is playing."""
        return not self._finished.is_set()


class LocalAudioRecorder(_LocalDevice):
    """Records from a microphone of this computer."""

    _kind = "input"

    def __init__(self, device: Optional[DeviceType] = None):
        super().__init__(device)
        self._lock = threading.Lock()
        self._recording = False
        self._stop_event = threading.Event()

    def record(
        self,
        duration: float,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
    ) -> np.ndarray:
        """
        Record for a fixed time.

        Args:
            duration: Seconds to record.
            sample_rate: Sample rate in Hz (default: 16000).

        Returns:
            The recording as int16 samples; shorter if :meth:`stop` ended it.
        """
        with self._lock:
            self._stop_event.clear()
            self._recording = True
            chunks = []
            try:
                stream, rate = self._open("InputStream", sample_rate)
                missing = round(duration * rate)
                with stream:
                    while missing > 0 and not self._stop_event.is_set():
                        frames, _overflowed = stream.read(min(missing, rate // 20 or 1))
                        chunks.append(frames[:, 0].copy())
                        missing -= len(frames)
            finally:
                self._recording = False
        audio = np.concatenate(chunks) if chunks else np.zeros(0, dtype=np.int16)
        return resample_audio(audio, rate, sample_rate)

    def record_until_stopped(
        self,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        max_duration: float = 300.0,
    ) -> np.ndarray:
        """
        Record until another thread calls :meth:`stop`.

        Args:
            sample_rate: Sample rate in Hz (default: 16000).
            max_duration: Longest recording in seconds (default: 5 minutes).

        Returns:
            The recording as int16 samples.
        """
        return self.record(max_duration, sample_rate)

    def stop(self) -> None:
        """End the running recording; it returns what it has so far."""
        self._stop_event.set()

    def is_recording(self) -> bool:
        """Whether a recording is running."""
        return self._recording


# ==================== THE ROBOT ====================

_INT16_ARRAY = "std_msgs/msg/Int16MultiArray"


def _split_at_quiet_points(samples: np.ndarray, longest: int, search: int) -> List[np.ndarray]:
    """Cut audio into pieces of at most ``longest`` samples.

    Each cut goes to the quietest spot within the last ``search`` samples of
    a piece, where a short gap is hard to hear.
    """
    pieces, window = [], max(1, search // 50)
    while len(samples) > longest:
        loudness = np.abs(samples[longest - search:longest].astype(np.int64))
        total = np.concatenate(([0], np.cumsum(loudness)))
        quietest = int(np.argmin(total[window:] - total[:-window]))
        cut = longest - search + quietest + window // 2
        pieces.append(samples[:cut])
        samples = samples[cut:]
    pieces.append(samples)
    return pieces


class RobotAudioPlayer:
    """
    Plays audio on the robot's speakers through the ``/audio_playback`` topic.

    Long audio goes out in pieces of a few seconds: rosbridge closes the
    connection when a message exceeds 10 MB, which is half a minute of audio,
    and the robot can only be silenced between two messages.
    """

    TOPIC_NAME = "/audio_playback"
    TOPIC_TYPE = _INT16_ARRAY
    CLEAR_SERVICE = "/clear_playback_queue"

    #: Rate the backend plays this topic at, regardless of what we send.
    PLAYBACK_RATE = ROBOT_PLAYBACK_SAMPLE_RATE

    #: Longest piece in seconds, and how far (s) a cut may move to a pause.
    PIECE_SECONDS = 5.0
    CUT_SEARCH_SECONDS = 1.5

    #: Send a piece this long (s) before its turn.
    LEAD_SECONDS = 2.0

    def __init__(self, ros: "RosConnection"):
        """
        Args:
            ros: The connection to the robot, ``robot.ros``.
        """
        self._ros = ros
        self._sender = BackgroundWorker("pib3 audio")
        self._stop_event = threading.Event()
        self._hurry = threading.Event()
        self._finished_at = 0.0          # time.monotonic() when all is played
        self._ends: List[float] = []     # the same for each piece the robot has

    def play(
        self,
        data: AudioData,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        block: bool = True,
    ) -> bool:
        """
        Play audio on the robot, after what it is still playing.

        Args:
            data: Audio data (see :func:`to_int16`).
            sample_rate: Its sample rate in Hz; pib3 converts it to the
                44100 Hz the robot expects.
            block: If True, wait until it should have been played. The robot
                does not report that, so the time is calculated.

        Returns:
            True if the audio was sent, or will be (``block=False``).
        """
        if not self._ros.is_connected:
            logger.warning("Cannot play audio on the robot: not connected.")
            return False
        # From now on a stop() is meant for this sound too, although it takes
        # a moment to prepare it.
        stop, sent = self._stop_event, []
        rate = self.PLAYBACK_RATE
        samples = resample_audio(to_int16(data), sample_rate, rate)
        if not len(samples):
            return True
        pieces = _split_at_quiet_points(
            samples, int(self.PIECE_SECONDS * rate), int(self.CUT_SEARCH_SECONDS * rate))
        done = self._sender.submit(lambda: sent.append(self._send(pieces, stop)))
        if not block:
            return True
        try:
            wait(done)
            return bool(sent and sent[0]) and not wait(stop, self._finished_at - time.monotonic())
        except KeyboardInterrupt:
            self.stop()
            raise

    def _send(self, pieces: List[np.ndarray], stop: threading.Event) -> bool:
        """Send every piece shortly before its turn."""
        due = max(time.monotonic(), self._finished_at)
        for piece in pieces:
            while due - self.LEAD_SECONDS > time.monotonic() and not self._hurry.is_set():
                if stop.wait(0.05):
                    break
            if stop.is_set():
                return False
            try:
                self._ros.publish(self.TOPIC_NAME, self.TOPIC_TYPE, {
                    "layout": {"dim": [], "data_offset": 0},
                    "data": piece.tolist(),
                })
            except Exception as exc:
                logger.warning("The audio did not reach the robot: %s", exc)
                return False
            now = time.monotonic()
            due = max(due, now) + len(piece) / self.PLAYBACK_RATE
            self._finished_at = due
            self._ends = [end for end in self._ends if end > now] + [due]
        return True

    def stop(self) -> None:
        """
        Silence the robot: drop everything that waits to be played.

        This includes speech. A piece the robot is playing already runs to
        its end, so it can take up to :attr:`PIECE_SECONDS` seconds.
        """
        self._sender.clear()
        self._stop_event.set()
        self._stop_event = threading.Event()
        # What comes next has to wait for the piece that is playing.
        self._ends = [end for end in self._ends if end > time.monotonic()][:1]
        self._finished_at = self._ends[0] if self._ends else 0.0
        if self._ros.is_connected:
            try:
                self._ros.call(self.CLEAR_SERVICE, timeout=2.0)
            except Exception as exc:
                logger.warning("The robot's playback queue was not cleared: %s", exc)

    def close(self) -> None:
        """Hand over what is still waiting; the robot plays it on its own."""
        self._hurry.set()
        if not self._sender.finish(timeout=5.0):
            self._sender.clear()
            self._stop_event.set()
            logger.warning("The program ended before all audio had been sent to the robot.")

    def cancel(self) -> None:
        """Send nothing more. What the robot has already, it still plays."""
        self._sender.clear()
        self._stop_event.set()


class _SampleBuffer:
    """int16 samples in the order they arrive, with an upper limit."""

    def __init__(self, longest: Optional[int] = None):
        self._longest = longest
        self._chunks: List[np.ndarray] = []
        self._count = 0
        self._changed = threading.Condition()

    def append(self, samples: AudioData) -> None:
        chunk = np.array(samples, dtype=np.int16).ravel()
        with self._changed:
            self._chunks.append(chunk)
            self._count += len(chunk)
            while self._longest is not None and self._count > self._longest:
                excess = self._count - self._longest       # the oldest go first
                oldest = self._chunks[0]
                if len(oldest) <= excess:
                    self._chunks.pop(0)
                else:
                    self._chunks[0] = oldest[excess:]
                self._count -= min(len(oldest), excess)
            self._changed.notify_all()

    def __len__(self) -> int:
        with self._changed:
            return self._count

    def get(self) -> np.ndarray:
        with self._changed:
            return np.concatenate(self._chunks) if self._chunks else np.zeros(0, np.int16)

    def clear(self) -> None:
        with self._changed:
            self._chunks.clear()
            self._count = 0

    def wait_for(self, count: int, timeout: float) -> bool:
        """Wait until ``count`` samples are there."""
        deadline = time.monotonic() + timeout
        with self._changed:
            while self._count < count:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._changed.wait(min(remaining, 0.1))
        return True


class RobotAudioRecorder:
    """
    Records from the robot's microphone through the ``/audio_stream`` topic.

    The robot streams one channel of its microphone array as mono int16. It
    asks for 16000 samples per second but falls back to the microphone's own
    rate; :attr:`sample_rate` is the real one.
    """

    TOPIC_NAME = "/audio_stream"
    TOPIC_TYPE = _INT16_ARRAY
    MIC_CONFIG_SERVICE = "/get_mic_configuration"

    #: Seconds without any sound data after which a recording gives up.
    START_TIMEOUT = 3.0

    def __init__(self, ros: "RosConnection"):
        """
        Args:
            ros: The connection to the robot, ``robot.ros``.
        """
        self._ros = ros
        self._buffer = _SampleBuffer()
        self._subscription: Optional["Subscription"] = None
        self._sample_rate: Optional[int] = None

    def get_mic_configuration(self, timeout: float = 5.0) -> Optional[dict]:
        """
        Ask the robot for its microphone settings.

        Returns:
            Dict with ``mic_channels``, ``chunk_size``, ``audio_format`` (a
            PyAudio format constant) and ``sample_rate``, or None if the
            robot's audio program (ros_audio_io) does not answer.
        """
        try:
            return self._ros.call(self.MIC_CONFIG_SERVICE, timeout=timeout)
        except Exception as exc:
            logger.warning("The robot does not tell its microphone settings: %s", exc)
            return None

    @property
    def sample_rate(self) -> int:
        """
        Sample rate of the robot's microphone in Hz.

        Asked once per connection; :data:`ROBOT_MIC_SAMPLE_RATE` (16000) if
        the robot does not tell.
        """
        if self._sample_rate is None:
            rate = int((self.get_mic_configuration(timeout=2.0) or {}).get("sample_rate", 0))
            self._sample_rate = rate if rate > 0 else ROBOT_MIC_SAMPLE_RATE
        return self._sample_rate

    def record(
        self,
        duration: float,
        sample_rate: Optional[int] = None,
    ) -> np.ndarray:
        """
        Record from the robot for a fixed time.

        The time counts from the first sound data, so nothing is missing at
        the start.

        Args:
            duration: Seconds to record.
            sample_rate: Rate to return the audio at; None = the microphone's
                own rate, see :attr:`sample_rate`.

        Returns:
            The recording as int16 samples.

        Raises:
            RuntimeError: if the robot is not connected or sends no sound.
        """
        rate = self.sample_rate
        wanted = round(duration * rate)
        self.start_recording()
        try:
            if not self._buffer.wait_for(1, self.START_TIMEOUT):
                raise RuntimeError(
                    "the robot sends no sound. Is its microphone plugged in, and does "
                    "its audio program (ros_audio_io) run?")
            if not self._buffer.wait_for(wanted, duration + self.START_TIMEOUT):
                logger.warning(
                    "The robot sent only %.1f of %.1f s of sound; the connection may "
                    "be too slow.", len(self._buffer) / rate, duration)
        finally:
            audio = self.stop()
        audio = audio[:wanted]
        return audio if sample_rate is None else resample_audio(audio, rate, sample_rate)

    def start_recording(self) -> None:
        """
        Start recording; :meth:`stop` ends it.

        Raises:
            RuntimeError: if the robot is not connected.
        """
        if not self._ros.is_connected:
            raise RuntimeError("cannot record from the robot: not connected")
        self.close()
        self._buffer = buffer = _SampleBuffer()
        self._subscription = self._ros.subscribe(
            self.TOPIC_NAME, self.TOPIC_TYPE,
            lambda message: buffer.append(message.get("data", [])), queue_size=1024)

    def stop(self) -> np.ndarray:
        """Stop recording and return the recording as int16 samples."""
        self.close()
        audio = self._buffer.get()
        self._buffer.clear()
        return audio

    def get_audio(self) -> np.ndarray:
        """What has been recorded so far; the recording goes on."""
        return self._buffer.get()

    def clear_buffer(self) -> None:
        """Forget what has been recorded so far."""
        self._buffer.clear()

    def is_recording(self) -> bool:
        """Whether a recording is running."""
        return self._subscription is not None

    def close(self) -> None:
        """End the robot's audio stream, keeping what was recorded."""
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            subscription.unsubscribe()


class AudioStreamReceiver:
    """
    Collects audio from the robot's microphone.

    Pass its :meth:`on_audio` to ``robot.subscribe_audio_stream()``. For a
    recording of known length, ``robot.record_audio()`` is simpler.

    Examples:
        >>> receiver = AudioStreamReceiver()
        >>> sub = robot.subscribe_audio_stream(receiver.on_audio)
        >>> time.sleep(10)
        >>> sub.unsubscribe()
        >>> audio = receiver.get_audio()
        >>> receiver.save_wav("recording.wav")
    """

    def __init__(
        self,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        max_buffer_seconds: float = 300.0,
    ):
        """
        Initialize audio stream receiver.

        Args:
            sample_rate: Expected sample rate in Hz.
            max_buffer_seconds: Maximum audio to buffer (default: 5 minutes);
                after that the oldest is dropped.
        """
        self.sample_rate = sample_rate
        self.max_samples = int(max_buffer_seconds * sample_rate)
        self._buffer = _SampleBuffer(self.max_samples)

    def on_audio(self, samples: Union[List[int], np.ndarray]) -> None:
        """
        Callback for incoming audio data.

        Pass this method directly to robot.subscribe_audio_stream().

        Args:
            samples: Audio samples (int16).
        """
        self._buffer.append(samples)

    def get_audio(self) -> np.ndarray:
        """Get buffered audio as numpy array of int16."""
        return self._buffer.get()

    def get_audio_float(self) -> np.ndarray:
        """Get buffered audio as normalized float32 in range [-1, 1]."""
        return self.get_audio().astype(np.float32) / 32768.0

    def clear(self) -> None:
        """Clear the audio buffer."""
        self._buffer.clear()

    @property
    def duration(self) -> float:
        """Get duration of buffered audio in seconds."""
        return len(self._buffer) / self.sample_rate

    @property
    def sample_count(self) -> int:
        """Get number of samples in buffer."""
        return len(self._buffer)

    def save_wav(self, filepath: Union[str, Path]) -> None:
        """
        Save buffered audio to WAV file.

        Args:
            filepath: Output file path.
        """
        save_audio_file(filepath, self.get_audio(), self.sample_rate)


# ==================== PIPER TTS ====================

#: Names of the robot's own voices: five female and five male ones.
ROBOT_VOICE = re.compile(r"[FM][1-5]")


def piper_voice(voice: Optional[str] = None, language: str = "de") -> str:
    """The Piper voice for a program that names one, one of the robot's, or none."""
    if voice and not ROBOT_VOICE.fullmatch(voice):
        return voice
    found = PIPER_VOICES.get(language.strip().lower()[:2])
    if found is None:
        hint("piper-language",
             f"pib3 knows no Piper voice for language={language!r}, so a German one reads the "
             "text. Name one with voice=..., from https://huggingface.co/rhasspy/piper-voices.")
    return found or DEFAULT_PIPER_VOICE


class PiperTTS:
    """
    Text-to-speech on this computer, with Piper.

    The voice (German "Thorsten" by default) is downloaded on first use, about
    110 MB, and kept in ``~/.cache/pib3/piper_models``.

    Examples:
        >>> tts = PiperTTS("en_US-lessac-medium")
        >>> audio = tts.synthesize("Hello!", sample_rate=tts.sample_rate)
    """

    def __init__(self, voice: str = DEFAULT_PIPER_VOICE):
        """
        Args:
            voice: Name of a voice from
                https://huggingface.co/rhasspy/piper-voices, such as
                ``"en_US-lessac-medium"``.
        """
        self._voice = voice
        self._piper: Any = None
        self._lock = threading.RLock()

    @property
    def voice(self) -> str:
        """Name of the voice."""
        return self._voice

    @property
    def sample_rate(self) -> int:
        """The voice's own sample rate in Hz. Loads the voice."""
        return int(self._load().config.sample_rate)

    def _load(self) -> Any:
        """The Piper voice; downloads it on first use."""
        with self._lock:
            if self._piper is None:
                try:
                    try:
                        from piper_tts import PiperVoice
                    except ModuleNotFoundError:      # its name in older releases
                        from piper import PiperVoice
                except ImportError as exc:
                    raise ImportError(
                        "piper-tts is required for text-to-speech on this computer. "
                        f"Install the audio extra:\n{_AUDIO_EXTRA}"
                    ) from exc
                self._piper = PiperVoice.load(str(self._model_file()))
            return self._piper

    def _model_file(self) -> Path:
        """The voice's model file; downloads it with its settings if missing."""
        model = PIPER_MODEL_DIR / f"{self._voice}.onnx"
        settings = PIPER_MODEL_DIR / f"{self._voice}.onnx.json"
        if model.exists() and settings.exists():
            return model

        # "de_DE-thorsten-high" is at de/de_DE/thorsten/high/de_DE-thorsten-high.onnx
        try:
            locale, speaker, quality = self._voice.split("-")
        except ValueError:
            raise ValueError(
                f"{self._voice!r} is not the name of a Piper voice, which looks like "
                f'"de_DE-thorsten-high". See https://huggingface.co/rhasspy/piper-voices.'
            ) from None
        folder = f"{_PIPER_VOICES_URL}/{locale.split('_')[0]}/{locale}/{speaker}/{quality}"
        logger.warning(
            "Downloading the voice %s (once, up to 110 MB); this can take a minute.",
            self._voice)
        # The small settings file first: a wrong name fails at once.
        for target in (settings, model):
            try:
                download(f"{folder}/{target.name}", target)
            except (OSError, ValueError) as exc:
                missing = isinstance(exc, urllib.error.HTTPError) and exc.code == 404
                raise RuntimeError(
                    f"Cannot download the Piper voice {self._voice!r}: "
                    f"{'there is no such voice' if missing else exc}.") from exc
        return model

    def synthesize(
        self,
        text: str,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
    ) -> np.ndarray:
        """
        Turn text into speech.

        Args:
            text: Text to say.
            sample_rate: Sample rate of the result in Hz. ``tts.sample_rate``
                keeps the voice's full quality.

        Returns:
            The speech as int16 samples.

        Raises:
            ImportError: If piper-tts is not installed.
            RuntimeError: If the voice cannot be downloaded.
        """
        if not text.strip():
            return np.zeros(0, dtype=np.int16)
        with self._lock:
            voice = self._load()
            wav = io.BytesIO()
            with wave.open(wav, "wb") as wav_file:
                voice.synthesize_wav(text, wav_file)
        wav.seek(0)
        audio, native_rate = load_audio_file(wav)
        return resample_audio(audio, native_rate, sample_rate)
