"""Waiting for other threads, and work that runs in the background."""

import logging
import threading
import time
from collections import deque
from typing import Any, Callable, Deque, Optional, Tuple

logger = logging.getLogger(__name__)

#: Longest single wait. On Windows, Python reacts to Ctrl+C only after a wait
#: has ended, and in pib3 Ctrl+C is an emergency stop.
_SLICE = 0.1


def wait(event: threading.Event, timeout: Optional[float] = None) -> bool:
    """``event.wait(timeout)`` that Ctrl+C can interrupt on every system."""
    deadline = None if timeout is None else time.monotonic() + timeout
    while True:
        remaining = _SLICE if deadline is None else deadline - time.monotonic()
        if remaining <= 0:
            return event.is_set()
        if event.wait(min(remaining, _SLICE)):
            return True


class BackgroundWorker:
    """Runs jobs one after the other on a thread of its own.

    The thread starts with the first job. It is a daemon: call :meth:`finish`
    to let the waiting jobs run before the program ends.
    """

    def __init__(self, name: str):
        self._name = name
        self._jobs: Deque[Tuple[Callable[[], Any], threading.Event]] = deque()
        self._changed = threading.Condition()
        self._busy = False
        self._thread: Optional[threading.Thread] = None

    def submit(self, job: Callable[[], Any]) -> threading.Event:
        """Queue ``job``. The returned event is set when it has run or was dropped."""
        done = threading.Event()
        with self._changed:
            self._jobs.append((job, done))
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name=self._name, daemon=True)
                self._thread.start()
            self._changed.notify_all()
        return done

    def clear(self) -> int:
        """Drop the jobs that have not started yet; returns how many."""
        with self._changed:
            dropped = list(self._jobs)
            self._jobs.clear()
        for _job, done in dropped:
            done.set()
        return len(dropped)

    def finish(self, timeout: float) -> bool:
        """Wait until every job has run. False if some are still left."""
        deadline = time.monotonic() + timeout
        with self._changed:
            while self._jobs or self._busy:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._changed.wait(min(remaining, _SLICE))
        return True

    def _run(self) -> None:
        while True:
            with self._changed:
                while not self._jobs:
                    self._changed.wait()
                job, done = self._jobs.popleft()
                self._busy = True
            try:
                job()
            except Exception:
                logger.exception("A background job (%s) failed", self._name)
            finally:
                done.set()
                with self._changed:
                    self._busy = False
                    self._changed.notify_all()
