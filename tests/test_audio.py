"""Audio: sample formats, this computer's sound devices, and speech.

``FakeSoundDevice`` replaces the sounddevice package everywhere here: a test
must never play or record anything on the computer it runs on. How the robot
plays and records is tested in ``test_robot_network.py``.
"""

import io
import math
import subprocess
import sys
import threading
import time
import types
import urllib.error
import wave

import numpy as np
import pytest

import pib3
from pib3 import AudioInput, AudioOutput, AudioStreamReceiver, Robot, Webots
from pib3.backends import audio as audio_module
from pib3.backends.audio import (
    LocalAudioPlayer,
    LocalAudioRecorder,
    PiperTTS,
    find_audio_device,
    load_audio_file,
    resample_audio,
    save_audio_file,
    to_int16,
)
from pib3.backends.hints import reset_hints

from .fake_robot import wait_until


class PortAudioError(Exception):
    pass


class FakeSoundDevice:
    """The part of sounddevice that pib3 uses. Runs ``speed`` times faster."""

    PortAudioError = PortAudioError

    def __init__(self, rates=(8000, 16000, 22050, 44100, 48000), speed=20.0):
        self.rates, self.speed = rates, speed
        self.devices = [
            {"index": 0, "name": "Built-in Speakers", "max_input_channels": 0,
             "max_output_channels": 2, "default_samplerate": 44100.0},
            {"index": 1, "name": "USB Microphone", "max_input_channels": 1,
             "max_output_channels": 0, "default_samplerate": 48000.0},
            {"index": 2, "name": "Headset", "max_input_channels": 1,
             "max_output_channels": 2, "default_samplerate": 48000.0},
        ]
        self.played = []                 # one stream object per sound
        self.recorded = []

    def query_devices(self, device=None, kind=None):
        if device is None and kind is None:
            return self.devices
        if device is None:
            device = 0 if kind == "output" else 1
        return self.devices[device]

    def OutputStream(self, samplerate, channels, dtype, device):
        return self._stream(self.played, samplerate, channels, dtype, device)

    def InputStream(self, samplerate, channels, dtype, device):
        return self._stream(self.recorded, samplerate, channels, dtype, device)

    def _stream(self, streams, rate, channels, dtype, device):
        if rate not in self.rates:
            raise PortAudioError("Invalid sample rate [PaErrorCode -9997]")
        assert channels == 1 and dtype == "int16"
        stream = FakeStream(self, rate, device)
        streams.append(stream)
        return stream


class FakeStream:
    def __init__(self, owner, rate, device):
        self.owner, self.rate, self.device = owner, rate, device
        self.samples, self.state = np.zeros(0, np.int16), "open"
        self.position = 0

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.close()

    def start(self):
        self.state = "started"

    def write(self, frames):
        assert self.state == "started" and frames.dtype == np.int16 and frames.shape[1] == 1
        time.sleep(len(frames) / self.rate / self.owner.speed)
        self.samples = np.concatenate([self.samples, frames[:, 0]])

    def read(self, count):
        time.sleep(count / self.rate / self.owner.speed)
        frames = np.arange(self.position, self.position + count, dtype=np.int64) % 1000
        self.position += count
        return frames.astype(np.int16).reshape(-1, 1), False

    def stop(self):
        self.state = "played"

    def abort(self):
        self.state = "aborted"

    def close(self):
        self.closed = True


@pytest.fixture
def sound(monkeypatch):
    fake = FakeSoundDevice()
    monkeypatch.setattr(audio_module, "_sounddevice", lambda: fake)
    return fake


class FakePiper:
    """Speaks a tenth of a second per letter; the sample value is the voice."""

    made = []

    def __init__(self, voice="de"):
        self.voice, self.sample_rate = voice, 22050
        FakePiper.made.append(voice)

    def synthesize(self, text, sample_rate=16000):
        return np.full(int(0.1 * len(text) * sample_rate), len(text), dtype=np.int16)


@pytest.fixture
def piper(monkeypatch):
    FakePiper.made = []
    monkeypatch.setattr("pib3.backends.base.PiperTTS", FakePiper)


def tone(frequency, rate, seconds=1.0, height=10000):
    return (height * np.sin(2 * np.pi * frequency * np.arange(int(rate * seconds)) / rate)
            ).astype(np.int16)


def loudest_frequency(audio, rate):
    spectrum = np.abs(np.fft.rfft(audio))
    return np.fft.rfftfreq(len(audio), 1 / rate)[int(np.argmax(spectrum))]


# ==================== samples ====================


def test_floats_are_scaled_and_clipped():
    assert list(to_int16(np.array([0.0, 0.5, -1.0, 1.2]))) == [0, 16384, -32767, 32767]
    assert list(to_int16([0.25, -0.25])) == [8192, -8192]


def test_large_floats_and_whole_numbers_are_samples_already():
    assert list(to_int16(np.array([100.4, -2000.0]))) == [100, -2000]
    assert list(to_int16([1, 2, 40000])) == [1, 2, 32767]
    assert list(to_int16(b"\x01\x00\xff\xff")) == [1, -1]


def test_samples_of_8_and_32_bits_are_converted():
    """As scipy and soundfile read such files; 32 bits were clipped to loud noise."""
    assert list(to_int16(np.array([0, 1 << 30, -(1 << 31)], np.int32))) == [0, 16384, -32768]
    assert list(to_int16(np.array([128, 192, 0], np.uint8))) == [0, 16384, -32768]
    loud = np.full(3, 30000, np.int32)
    assert list(to_int16(loud + loud)) == [32767] * 3, "two sounds added up are still 16-bit samples"


def test_stereo_is_mixed_either_way_round():
    left, right = np.full(100, 1000, np.int16), np.full(100, 3000, np.int16)
    assert list(to_int16(np.column_stack([left, right]))) == [2000] * 100
    assert list(to_int16(np.stack([left, right]))) == [2000] * 100


def test_nonsense_is_refused():
    with pytest.raises(ValueError, match="NaN"):
        to_int16([0.1, float("nan")])
    with pytest.raises(ValueError, match="numbers"):
        to_int16(["a", "b"])
    assert len(to_int16([])) == 0


@pytest.mark.parametrize("rates", [(16000, 44100), (44100, 16000), (22050, 16000)])
def test_resampling_keeps_duration_and_pitch(rates):
    before, after = rates
    result = resample_audio(tone(440, before), before, after)
    assert result.dtype == np.int16 and len(result) == pytest.approx(after, abs=1)
    assert loudest_frequency(result, after) == pytest.approx(440, abs=1)
    assert np.abs(result[1000:-1000]).max() == pytest.approx(10000, rel=0.03)


@pytest.mark.parametrize("rates", [(16000, 44100), (44100, 16000), (22050, 48000), (48000, 8000), (7, 5)])
@pytest.mark.parametrize("count", [1, 2, 60, 5000])
def test_resampling_computes_what_scipy_does(rates, count):
    signal = pytest.importorskip("scipy.signal")
    before, after = rates
    divisor = math.gcd(before, after)
    samples = 8000 * np.random.default_rng(count).normal(size=count)
    ours = audio_module._resample(samples, after // divisor, before // divisor)
    theirs = signal.resample_poly(samples, after // divisor, before // divisor)
    assert ours.shape == theirs.shape
    assert ours == pytest.approx(theirs, abs=1e-6)


def test_resampling_removes_what_the_new_rate_cannot_hold():
    """Without a filter, 15 kHz would come back as a whistle at 1 kHz."""
    result = resample_audio(tone(15000, 44100), 44100, 16000)
    assert np.abs(result[200:-200]).max() < 200


# ==================== files ====================


@pytest.mark.parametrize("width", [1, 2, 3, 4])
def test_wav_files_of_every_width_load(tmp_path, width):
    values = np.array([0, 100, -100, 127, -128], dtype=np.int64) * 256
    if width == 1:
        data = (values // 256 + 128).astype(np.uint8).tobytes()
    elif width == 3:
        data = b"".join(int(v * 256).to_bytes(3, "little", signed=True) for v in values)
    else:
        data = (values * (1 if width == 2 else 65536)).astype(f"<i{width}").tobytes()
    path = tmp_path / "x.wav"
    with wave.open(str(path), "wb") as file:
        file.setnchannels(1)
        file.setsampwidth(width)
        file.setframerate(22050)
        file.writeframes(data)
    audio, rate = load_audio_file(path)
    assert rate == 22050 and list(audio) == list(values)


def test_a_saved_file_loads_again(tmp_path):
    path = tmp_path / "x.wav"
    save_audio_file(path, [0.0, 0.5, -0.5], sample_rate=8000)
    audio, rate = load_audio_file(path)
    assert rate == 8000 and list(audio) == [0, 16384, -16384]


def test_a_file_that_is_no_wav_is_explained(tmp_path):
    path = tmp_path / "song.mp3"
    path.write_bytes(b"ID3 something else")
    with pytest.raises(ValueError, match="not a WAV file"):
        load_audio_file(path)


def test_play_file_uses_the_files_own_rate(sound, tmp_path):
    save_audio_file(tmp_path / "x.wav", tone(440, 44100, 0.2), sample_rate=44100)
    robot = Robot()
    assert robot.play_file(tmp_path / "x.wav", output=AudioOutput.LOCAL)
    assert sound.played[0].rate == 44100 and len(sound.played[0].samples) == 8820
    assert robot.play_file(tmp_path / "missing.wav", output=AudioOutput.LOCAL) is False


# ==================== this computer ====================


def test_playing_waits_until_everything_is_played(sound):
    player = LocalAudioPlayer()
    assert player.play(np.arange(8000, dtype=np.int16))
    (stream,) = sound.played
    assert list(stream.samples) == list(range(8000)) and stream.state == "played"
    assert stream.closed and not player.is_playing()


def test_a_new_sound_replaces_the_one_that_plays(sound):
    sound.speed = 1.0
    player = LocalAudioPlayer()
    player.play(np.zeros(16000 * 5, np.int16), block=False)
    assert wait_until(lambda: len(sound.played[0].samples))
    player.play(np.ones(800, np.int16))
    first, second = sound.played
    assert first.state == "aborted" and len(second.samples) == 800


def test_stop_ends_a_blocking_sound(sound):
    sound.speed = 1.0
    player = LocalAudioPlayer()
    threading.Timer(0.2, player.stop).start()
    start = time.monotonic()
    player.play(np.zeros(16000 * 5, np.int16))
    assert time.monotonic() - start < 1.0 and sound.played[0].state == "aborted"


def test_a_stop_while_the_device_opens_holds_for_that_sound(sound, monkeypatch):
    """stop_audio() on another thread, in the very moment a sound begins."""
    player = LocalAudioPlayer()
    make = sound.OutputStream

    def slow(**options):
        threading.Thread(target=player.stop).start()
        time.sleep(0.1)
        return make(**options)
    monkeypatch.setattr(sound, "OutputStream", slow)

    assert player.play(tone(440, 16000), 16000) is True
    assert sound.played[0].state == "aborted" and len(sound.played[0].samples) == 0
    assert not player.is_playing()


def test_a_device_that_fails_to_start_is_closed_again(sound, monkeypatch, caplog):
    monkeypatch.setattr(FakeStream, "start", lambda self: 1 / 0)
    player = LocalAudioPlayer()

    assert player.play(tone(440, 16000), 16000) is False
    assert sound.played[0].closed and not player.is_playing()
    assert "Cannot play audio" in caplog.text


def test_a_device_that_lacks_the_rate_gets_its_own(sound):
    sound.rates = (48000,)
    LocalAudioPlayer(2).play(tone(440, 16000))
    (stream,) = sound.played
    assert stream.rate == 48000 and stream.device == 2
    assert len(stream.samples) == 48000
    assert loudest_frequency(stream.samples, 48000) == pytest.approx(440, abs=1)
    assert len(LocalAudioRecorder().record(0.5, sample_rate=16000)) == 8000


def test_recording_has_the_length_asked_for_and_can_be_ended(sound):
    recorder = LocalAudioRecorder()
    audio = recorder.record(1.5, sample_rate=16000)
    assert len(audio) == 24000 and list(audio[:3]) == [0, 1, 2]
    sound.speed = 1.0
    threading.Timer(0.2, recorder.stop).start()
    assert 0 < len(recorder.record_until_stopped()) < 16000


def test_devices_are_found_by_index_name_or_object(sound):
    assert find_audio_device("headset", "output").index == 2
    assert find_audio_device(1, "input").name == "USB Microphone"
    device = pib3.list_audio_devices()[0]
    assert find_audio_device(device, "output") is device
    with pytest.raises(ValueError, match="Built-in Speakers"):
        find_audio_device("Bluetooth", "output")
    with pytest.raises(ValueError, match="no input device 0"):
        find_audio_device(0, "input")


def test_devices_chosen_on_the_robot_object_are_used(sound):
    robot = Robot()
    robot.set_audio_output(AudioOutput.LOCAL)
    robot.set_audio_output_device("Headset")
    robot.play_audio([0.1] * 100)
    robot.set_audio_output_device(None)
    robot.play_audio([0.1] * 100)
    assert [stream.device for stream in sound.played] == [2, None]
    assert robot.get_current_audio_output_device().name == "Built-in Speakers"
    robot.record_audio(0.1, input_source=AudioInput.LOCAL)
    assert len(sound.recorded) == 1


def test_a_computer_without_sound_says_so_and_goes_on(monkeypatch, caplog):
    def missing():
        raise ImportError("sounddevice is required")
    monkeypatch.setattr(audio_module, "_sounddevice", missing)
    robot = Robot()
    assert robot.play_audio([0.1] * 100, output=AudioOutput.LOCAL) is False
    assert robot.record_audio(1.0, input_source=AudioInput.LOCAL) is None
    assert "sounddevice is required" in caplog.text
    with pytest.raises(ImportError):
        robot.set_audio_output_device("Headset")


def test_importing_pib3_does_not_touch_the_sound_system():
    """On Linux, importing sounddevice alone prints ALSA messages."""
    code = "import sys, pib3; sys.exit('sounddevice' in sys.modules)"
    assert subprocess.run([sys.executable, "-c", code], timeout=60).returncode == 0


# ==================== where to play, and speech ====================


def test_each_backend_has_its_own_default(sound, monkeypatch):
    """RealRobotBackend's default (the robot) used to be ignored."""
    robot, played = Robot(), []
    monkeypatch.setattr(robot, "_play_on_robot", lambda *a, **k: played.append(a) or True)
    robot.play_audio([0.1] * 100)
    assert len(played) == 1 and not sound.played
    robot.set_audio_output(AudioOutput.LOCAL_AND_ROBOT)
    robot.play_audio([0.1] * 100)
    assert len(played) == 2 and len(sound.played) == 1
    robot.set_audio_output(None)
    assert robot.default_audio_output is AudioOutput.ROBOT


def test_webots_plays_everything_on_this_computer(sound):
    sim = Webots()
    for output in (None, *AudioOutput):
        assert sim.play_audio([0.1] * 100, output=output)
    assert len(sound.played) == 4
    assert len(sim.record_audio(0.1, input_source=AudioInput.ROBOT)) == 1600


def test_the_volume_in_webots_is_that_of_this_program(sound, piper):
    sim = Webots()
    assert sim.set_volume(25) is True
    sim.play_audio(np.array([1000, -1000], np.int16))
    sim.speak("vier")
    sim.set_volume(100)
    sim.play_audio(np.array([1000, -1000], np.int16))
    assert [list(stream.samples[:2]) for stream in sound.played] == [
        [250, -250], [1, 1], [1000, -1000]]
    for wrong in (-1, 101, "laut", None, float("nan"), True):
        with pytest.raises(ValueError, match="from 0 to 100"):
            sim.set_volume(wrong)


def test_wrong_audio_arguments_are_refused():
    robot = Robot()
    with pytest.raises(ValueError, match="AudioOutput"):
        robot.set_audio_output("loudspeaker")
    with pytest.raises(TypeError, match="AudioInput"):
        robot.set_audio_input(5)
    with pytest.raises(ValueError, match="duration"):
        robot.record_audio(0)


def test_speech_in_webots_waits_its_turn(sound, piper):
    sim = Webots()
    sim.speak("eins", block=False)
    assert sim.speak("zwei!") is True                      # after the first one
    assert [stream.samples[0] for stream in sound.played] == [4, 5]
    assert sound.played[0].rate == 22050                   # the voice's own rate
    assert sim.speak("  ") is True and len(sound.played) == 2


def test_voices_are_loaded_once_each(sound, piper):
    sim = Webots()
    for voice in (None, "en_US-lessac-medium", None, "en_US-lessac-medium"):
        sim.speak("x", voice=voice)
    assert FakePiper.made == ["de_DE-thorsten-high", "en_US-lessac-medium"]


def test_a_program_for_the_robot_speaks_in_webots_too(sound, piper, caplog):
    """language=, use_robot_tts= and the robot's voices were errors there."""
    reset_hints()
    sim = Webots()
    assert sim.speak("Hello.", language="en", voice="M1") and sim.speak("Hallo.", voice="F3")
    assert sim.speak("Hello.", use_robot_tts=True, language="EN-us")
    assert sim.speak("Bonjour.", voice="fr_FR-siwis-medium", language="fr") and not caplog.text
    assert FakePiper.made == ["en_US-lessac-medium", "de_DE-thorsten-high", "fr_FR-siwis-medium"]
    assert sim.speak("Bonjour.", language="fr") and "Name one with voice=" in caplog.text


def test_stop_audio_drops_waiting_speech(sound, piper):
    sound.speed = 1.0
    sim = Webots()
    for text in ("ein langer Text", "noch einer", "und noch einer"):
        sim.speak(text, block=False)
    assert wait_until(lambda: sound.played)
    sim.stop_audio()
    time.sleep(0.3)
    assert len(sound.played) == 1 and sound.played[0].state == "aborted"


def test_disconnect_waits_for_the_last_words(sound, piper):
    sim = Webots()
    sim.speak("tschüss", block=False)
    sim.disconnect()
    assert sound.played[0].state == "played"


def test_a_voice_that_cannot_speak_is_reported_not_raised(sound, monkeypatch, caplog):
    def broken(self):
        raise ImportError("piper-tts is required for text-to-speech on this computer")
    monkeypatch.setattr(PiperTTS, "_load", broken)
    assert Webots().speak("Hallo") is False
    assert "piper-tts is required" in caplog.text


# ==================== Piper ====================


class FakeVoice:
    config = types.SimpleNamespace(sample_rate=22050)

    def synthesize_wav(self, text, wav_file):
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)
        wav_file.setframerate(22050)
        wav_file.writeframes(tone(300, 22050, 0.5).tobytes())


@pytest.fixture(params=["piper_tts", "piper"])
def voices(monkeypatch, tmp_path, request):
    """An empty voice folder and a server that offers one voice."""
    monkeypatch.setattr(audio_module, "PIPER_MODEL_DIR", tmp_path / "voices")
    monkeypatch.delitem(sys.modules, "piper_tts", raising=False)
    monkeypatch.setitem(sys.modules, request.param, types.SimpleNamespace(
        PiperVoice=types.SimpleNamespace(load=lambda path: FakeVoice())))
    requests = []

    def urlopen(url, timeout=None):
        requests.append(url)
        if "de/de_DE/thorsten/high/de_DE-thorsten-high.onnx" not in url:
            raise urllib.error.HTTPError(url, 404, "Not Found", {}, None)
        return io.BytesIO(b"model")
    monkeypatch.setattr(audio_module.urllib.request, "urlopen", urlopen)
    return types.SimpleNamespace(folder=tmp_path / "voices", requests=requests)


def test_a_voice_is_downloaded_once(voices):
    tts = PiperTTS()
    assert tts.sample_rate == 22050
    assert len(tts.synthesize("Hallo", sample_rate=16000)) == 8000
    PiperTTS().synthesize("Hallo")
    assert len(voices.requests) == 2                       # the model and its settings
    assert sorted(f.name for f in voices.folder.iterdir()) == [
        "de_DE-thorsten-high.onnx", "de_DE-thorsten-high.onnx.json"]


def test_a_broken_download_leaves_no_half_file(voices, monkeypatch):
    class BreaksOff(io.BytesIO):
        def read(self, size=-1):
            if self.tell():
                raise OSError("connection reset")
            return super().read(2)
    monkeypatch.setattr(audio_module.urllib.request, "urlopen",
                        lambda url, timeout=None: BreaksOff(b"model"))
    with pytest.raises(RuntimeError, match="connection reset"):
        PiperTTS().synthesize("Hallo")
    assert list(voices.folder.iterdir()) == []


def test_wrong_voice_names_are_explained(voices):
    with pytest.raises(RuntimeError, match="no such voice"):
        PiperTTS("de_DE-nobody-high").synthesize("Hallo")
    with pytest.raises(ValueError, match="de_DE-thorsten-high"):
        PiperTTS("thorsten").synthesize("Hallo")


# ==================== the receiver ====================


def test_the_receiver_keeps_the_newest_audio():
    receiver = AudioStreamReceiver(sample_rate=100, max_buffer_seconds=1.0)
    for start in range(0, 250, 50):
        receiver.on_audio(list(range(start, start + 50)))
    assert receiver.duration == 1.0 and list(receiver.get_audio()) == list(range(150, 250))
    assert receiver.get_audio_float().max() == pytest.approx(249 / 32768)
    receiver.clear()
    assert receiver.sample_count == 0 and len(receiver.get_audio()) == 0


def test_the_receiver_saves_a_wav_file(tmp_path):
    receiver = AudioStreamReceiver(sample_rate=8000)
    receiver.on_audio([1, 2, 3])
    receiver.save_wav(tmp_path / "x.wav")
    audio, rate = load_audio_file(tmp_path / "x.wav")
    assert rate == 8000 and list(audio) == [1, 2, 3]
