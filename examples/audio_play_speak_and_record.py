#!/usr/bin/env python3
"""
Play a tone, speak, record: on this computer or on the robot.

Usage:
    python audio_play_speak_and_record.py --demo tone            # this computer
    python audio_play_speak_and_record.py --demo speak --text "Hallo von pib3"
    python audio_play_speak_and_record.py --demo record
    python audio_play_speak_and_record.py --demo speak --on robot --host 172.26.34.149

Without --host the robot named by the environment variable PIB3_HOST is used.

Sound on this computer needs the audio extra (and on Linux the package
libportaudio2):

    pip install "pib3[audio] @ git+https://github.com/mamrehn/pib3.git"
"""

import argparse
import sys

import numpy as np

from pib3 import AudioInput, AudioOutput, Robot

SAMPLE_RATE = 16000


def tone(frequency, seconds):
    """A sine wave as int16 samples."""
    t = np.arange(int(SAMPLE_RATE * seconds)) / SAMPLE_RATE
    return (np.sin(2 * np.pi * frequency * t) * 8000).astype(np.int16)


def demo(pib, name, output, source, args):
    """Run one demo. ``pib`` need not be connected for sound on this computer."""
    if name == "tone":
        print(f"{args.frequency:.0f} Hz for {args.seconds:g} s")
        return pib.play_audio(tone(args.frequency, args.seconds), SAMPLE_RATE, output=output)
    if name == "speak":
        print(f"speaking: {args.text}")
        return pib.speak(args.text, output=output)
    print(f"recording for {args.seconds:g} s - say something ...")
    recorded = pib.record_audio(args.seconds, input_source=source)
    if recorded is None or len(recorded) == 0:
        print("no sound arrived")
        return False
    print(f"{len(recorded)} samples, loudest {np.abs(recorded.astype(int)).max()}; playing them")
    return pib.play_audio(recorded, SAMPLE_RATE, output=output)


def main():
    parser = argparse.ArgumentParser(description="Play a tone, speak, record.")
    parser.add_argument("--demo", choices=["tone", "speak", "record"], default="tone")
    parser.add_argument("--on", choices=["computer", "robot"], default="computer")
    parser.add_argument("--host", help="address of the robot (default: PIB3_HOST)")
    parser.add_argument("--text", default="Hallo von pib3")
    parser.add_argument("--frequency", type=float, default=440.0)
    parser.add_argument("--seconds", type=float, default=2.0)
    args = parser.parse_args()

    if args.on == "computer":
        ok = demo(Robot(), args.demo, AudioOutput.LOCAL, AudioInput.LOCAL, args)
    else:
        try:
            with Robot(host=args.host) as robot:
                ok = demo(robot, args.demo, AudioOutput.ROBOT, AudioInput.ROBOT, args)
        except ConnectionError as exc:
            print(exc)
            ok = False
    print("OK" if ok else "That did not work; the messages above say why.")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
