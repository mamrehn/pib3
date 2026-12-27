"""Big red on-screen STOP button for the pib3 emergency stop.

The window is the visible sign that the emergency stop is armed: it opens when
a program first moves the robot, lists every way to stop it, and closes when
the program ends.

Started by :class:`pib3.safety.StopButton` as a child process; you do not
normally run it yourself. Protocol on stdin/stdout, one word per line:

* child -> parent: ``READY`` once the window is up, ``STOP`` on every press,
  ``ERROR <text>`` if the window cannot open (e.g. no tkinter).
* parent -> child: ``STOPPED <reason>`` / ``RESUMED`` to update the look.
  End of input (the program ended) closes the window.

Run by hand to try it out::

    python pib3/tools/stop_button.py --title pib-01 --ausloeser click,space,esc,ctrl_c
"""

import argparse
import queue
import signal
import sys
import threading
from typing import Optional

# A yellow box with a round red button, like the button in the Webots course
# world: whoever practised there finds it again here.
BOX = "#ffc400"
DARK = "#1f2123"
RED = "#c62828"
RED_ACTIVE = "#e53935"
RED_OFF = "#5d2a2a"
GREY = "#424242"
YELLOW = "#ffd54f"

#: Every text the window shows, per language. Trigger names are the tokens the
#: parent passes with --ausloeser.
TEXTE = {
    "de": {
        "scharf": "NOT-AUS SCHARF", "gestoppt": "GESTOPPT",
        "click": "Klick", "space": "Leertaste", "space3d": "Leertaste im 3D-Fenster",
        "esc": "Esc", "kp_0": "Num 0", "pause": "Pause", "ctrl_c": "Strg+C",
        "robot": "hält den ganzen Roboter an", "sim": "hält die Simulation an",
        "halten": "Motoren halten die Stellung.", "neustart": "Programm neu starten.",
        "zu": "Schließt sich, wenn das Programm endet.",
    },
    "en": {
        "scharf": "E-STOP ARMED", "gestoppt": "STOPPED",
        "click": "click", "space": "Space", "space3d": "Space in the 3D view",
        "esc": "Esc", "kp_0": "Num 0", "pause": "Pause", "ctrl_c": "Ctrl+C",
        "robot": "stops the whole robot", "sim": "stops the simulation",
        "halten": "Motors hold position.", "neustart": "Restart the program.",
        "zu": "Closes when the program ends.",
    },
}


#: The parent names the stop reason in English; the German window translates
#: the ones pib3 produces.
GRUENDE_DE = {
    "Space key": "Leertaste", "Esc key": "Esc", "Numpad-0 key": "Num 0",
    "Pause key": "Pause", "STOP button": "STOP-Knopf", "Ctrl+C": "Strg+C",
}


def _grund(text: str, sprache: str) -> str:
    if sprache != "de":
        return text
    if text in GRUENDE_DE:
        return GRUENDE_DE[text]
    if text.startswith("stop from "):
        quelle, _, grund = text[len("stop from "):].partition(": ")
        return f"Stopp von {quelle}: {_grund(grund, sprache)}" if grund else f"Stopp von {quelle}"
    if text.startswith("remote stop ("):
        return "Fern-Stopp " + text[len("remote stop "):]
    return text


def _say(word: str) -> None:
    try:
        sys.stdout.write(word + "\n")
        sys.stdout.flush()
    except (OSError, ValueError):
        pass


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--title", default="pib3")
    parser.add_argument("--ausloeser", default="click",
                        help="comma-separated triggers: click,space,space3d,esc,ctrl_c,...")
    parser.add_argument("--wirkung", default="robot", choices=("robot", "sim"))
    parser.add_argument("--sprache", default="en", choices=sorted(TEXTE))
    args = parser.parse_args(argv)
    t = TEXTE[args.sprache]
    ausloeser = " · ".join(t.get(a, a) for a in args.ausloeser.split(",") if a)

    # Ctrl+C in the terminal belongs to the user's program, which freezes
    # the robot and tells us. Dying here would only remove the button.
    try:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    except (ValueError, OSError):
        pass

    try:
        import tkinter as tk
    except Exception as exc:  # pragma: no cover - depends on the Python build
        _say(f"ERROR tkinter is not available ({exc}). On Debian/Ubuntu: "
             f"sudo apt install python3-tk")
        return 3

    try:
        root = tk.Tk()
    except Exception as exc:  # pragma: no cover - no display
        _say(f"ERROR cannot open a window ({exc})")
        return 3

    root.title(f"{t['scharf']} - {args.title}")
    root.configure(bg=BOX)
    root.attributes("-topmost", True)
    width, height = 300, 290
    x = max(0, root.winfo_screenwidth() - width - 40)
    root.geometry(f"{width}x{height}+{x}+60")
    root.minsize(220, 230)

    kopf = tk.Label(root, bg=BOX, fg=DARK, font=("Helvetica", 11, "bold"))
    kopf.pack(fill="x", pady=(8, 0))
    klein = tk.Label(root, bg=BOX, fg=DARK, font=("Helvetica", 11), justify="center")
    klein.pack(side="bottom", fill="x", pady=(0, 10))
    gross = tk.Canvas(root, bg=BOX, highlightthickness=0, cursor="hand2", width=10, height=10)
    gross.pack(expand=True, fill="both")
    widgets = (root, kopf, gross, klein)

    state = {"stopped": False, "hover": False}

    def draw(_event=None) -> None:
        """The round button, as large as the window allows."""
        b, h = gross.winfo_width(), gross.winfo_height()
        r = max(20, min(b, h) / 2 - 6)
        gross.delete("all")
        stopped = state["stopped"]
        gross.create_oval(b / 2 - r, h / 2 - r, b / 2 + r, h / 2 + r, width=5, outline=DARK,
                          fill=RED_OFF if stopped else RED_ACTIVE if state["hover"] else RED)
        # Negative font sizes are pixels: the word fits the circle on every screen.
        gross.create_text(b / 2, h / 2, text="STOP", fill=YELLOW if stopped else "white",
                          font=("Helvetica", -int(r * 0.62), "bold"))

    def show_armed() -> None:
        state["stopped"] = False
        for w in widgets:
            w.configure(bg=BOX)
        kopf.configure(text=f"{t['scharf']} · {args.title}", fg=DARK, font=("Helvetica", 11, "bold"))
        klein.configure(text=f"{ausloeser}\n{t[args.wirkung]}", fg=DARK)
        draw()

    def show_stopped(reason: str) -> None:
        state["stopped"] = True
        for w in widgets:
            w.configure(bg=GREY)
        kopf.configure(text=f"{t['gestoppt']} · {args.title}", fg=YELLOW, font=("Helvetica", 16, "bold"))
        klein.configure(text=f"{reason}\n{t['halten']}\n{t['neustart']}", fg=YELLOW)
        draw()

    def press(_event=None):
        _say("STOP")
        show_stopped(_grund("STOP button", args.sprache))   # the parent's STOPPED line follows
        return "break"

    def hover(on: bool) -> None:
        state["hover"] = on
        draw()

    for widget in widgets:
        widget.bind("<Button-1>", press)
    gross.bind("<Enter>", lambda _e: hover(True))
    gross.bind("<Leave>", lambda _e: hover(False))
    gross.bind("<Configure>", draw)
    # Stop keys while the window has focus (where a global key hook is not
    # allowed). No Enter: a window that pops up under a typing hand must not
    # turn the next Return into a stop.
    for key in ("<space>", "<Escape>", "<KP_0>", "<KP_Insert>"):
        root.bind(key, press)

    def on_close():
        # The button disappears together with the program. Closing it by
        # accident must not remove the emergency stop.
        klein.configure(text=t["zu"])

    root.protocol("WM_DELETE_WINDOW", on_close)

    # Tk may only be touched from this thread, so the reader thread hands
    # lines over through a queue that the Tk loop polls.
    inbox: "queue.Queue[Optional[str]]" = queue.Queue()

    def read_parent():
        for line in sys.stdin:
            inbox.put(line)
        inbox.put(None)                   # parent gone -> close

    def poll():
        try:
            while True:
                line = inbox.get_nowait()
                if line is None:
                    root.destroy()
                    return
                word, _, rest = line.strip().partition(" ")
                if word == "STOPPED":
                    show_stopped(_grund(rest, args.sprache) or t["gestoppt"])
                elif word == "RESUMED":
                    show_armed()
        except queue.Empty:
            pass
        root.after(50, poll)

    show_armed()
    threading.Thread(target=read_parent, daemon=True).start()
    root.after(50, poll)
    root.after(100, lambda: _say("READY"))
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
