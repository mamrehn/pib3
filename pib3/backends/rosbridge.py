"""The robot's ROS side over one rosbridge connection.

:class:`RosConnection` (``robot.ros``) wraps ``roslibpy`` and takes care of
what goes wrong when a program uses that package directly:

- **Several listeners on one topic.** ``roslibpy.Topic.unsubscribe()`` removes
  every listener of the topic, whoever added it. Here one rosbridge
  subscription feeds any number of independent :class:`Subscription` objects.
- **Callbacks that use the robot.** roslibpy calls back on its network thread.
  A callback that then calls a service waits for an answer only that thread
  could receive, so the program hangs. Here each subscription has its own
  thread.
- **Slow callbacks.** Messages a callback has no time for are dropped, oldest
  first, instead of piling up and arriving seconds late.
- **Slow services.** rosbridge gives up on a service after 5 s unless the
  request names a longer timeout, which roslibpy cannot do.
  :meth:`RosConnection.call` always names it.
- **A lost connection.** pib3 reconnects within seconds (roslibpy waits longer
  and longer, up to an hour) and a waiting service call fails at once.
- **A second connection.** ``roslibpy.Ros.terminate()`` ends an event loop that
  cannot start again in the same process. :meth:`RosConnection.close` only
  closes its own connection.
"""

import logging
import socket
import threading
import time
from collections import deque
from typing import Any, Callable, Dict, List, Mapping, Optional, Set

from .._threads import wait as wait_for

logger = logging.getLogger(__name__)

# Lazy import: only the real robot backend needs roslibpy.
# RosConnection.open() raises a clear error if it is not installed.
try:
    import roslibpy
except ImportError:
    roslibpy = None  # type: ignore[assignment]


#: Messages a subscription keeps while its callback is busy.
DEFAULT_QUEUE_SIZE = 16

# roslibpy runs one event loop per process, and the first connection starts
# it. Two connections opened at the same moment would both try.
_open_lock = threading.Lock()


class ServiceError(RuntimeError):
    """A ROS service call failed.

    Attributes:
        service: Name of the service.
        answered: True if the robot reported the failure. False if no answer
            arrived in time: the robot may still have done what was asked.
    """

    def __init__(self, service: str, reason: str, answered: bool):
        super().__init__(f"{service}: {reason}")
        self.service = service
        self.answered = answered


def check_port(host: str, port: int, timeout: float, service: str) -> None:
    """Connect to a TCP port once and explain what is wrong if that fails.

    Raises:
        ConnectionError: with the reason and what to check, for someone who
            has never looked at a network error.
    """
    try:
        socket.create_connection((host, port), timeout=timeout).close()
        return
    except socket.gaierror:
        reason = (f"this computer finds no address for the name {host!r}. Check the "
                  f"spelling, or use the robot's IP address.")
    except ConnectionRefusedError:
        reason = (f"{host} is there, but nothing answers on port {port} ({service}). "
                  f"A robot that was just switched on needs a few minutes to start.")
    except OSError as exc:
        # A timeout, or "no route to host" / "network unreachable".
        reason = (f"no answer ({exc}). Is the robot switched on, is the address "
                  f"right, and is this computer in the same network?")
    raise ConnectionError(f"Cannot reach the robot at {host}:{port}: {reason}")


class Subscription:
    """A running subscription, returned by every ``robot.subscribe_...()``.

    Call :meth:`unsubscribe` to end it, or use it as a context manager::

        with robot.subscribe_imu(on_imu):
            time.sleep(5)

    The callback runs on a thread of its own, so it may take its time and may
    use the robot. Messages that arrive while it is busy wait in a short
    queue; when that is full, the oldest are dropped.

    Attributes:
        name: Topic name.
        message_type: ROS type of the topic.
        dropped: Messages dropped because the callback was too slow.
    """

    def __init__(self, connection: "RosConnection", name: str, message_type: str,
                 callback: Callable[[Any], None], queue_size: Optional[int]):
        self.name = name
        self.message_type = message_type
        self.dropped = 0
        self._connection = connection
        self._callback = callback
        self._reported: Set[type] = set()
        self._closed = False
        # None: call back on the network thread. Only for pib3's own quick
        # handlers that never wait for the robot.
        self._thread: Optional[threading.Thread] = None
        if queue_size is not None:
            self._queue: deque = deque(maxlen=max(1, int(queue_size)))
            self._ready = threading.Condition()
            self._thread = threading.Thread(target=self._run, name=f"pib3 {name}", daemon=True)
            self._thread.start()

    @property
    def is_subscribed(self) -> bool:
        """Whether messages still arrive."""
        return not self._closed

    def unsubscribe(self) -> None:
        """End the subscription. Other subscriptions to the topic keep running.

        A callback that is running finishes first (this waits up to a second
        for it); after that, none is called any more.
        """
        self._connection._remove(self)
        self._close()

    def __enter__(self) -> "Subscription":
        return self

    def __exit__(self, *exc_info) -> None:
        self.unsubscribe()

    def __repr__(self) -> str:
        state = "subscribed" if self.is_subscribed else "ended"
        return f"<Subscription {self.name} ({self.message_type}), {state}>"

    def _close(self) -> None:
        self._closed = True
        if self._thread is None:
            return
        with self._ready:
            self._queue.clear()
            self._ready.notify_all()
        if threading.current_thread() is not self._thread:
            self._thread.join(timeout=1.0)

    def _deliver(self, message: Any) -> None:
        """Called on the network thread for each message."""
        if self._thread is None:
            self._call(message)
            return
        with self._ready:
            if self._closed:
                return
            if len(self._queue) == self._queue.maxlen:
                self.dropped += 1
            self._queue.append(message)
            self._ready.notify()

    def _run(self) -> None:
        while True:
            with self._ready:
                while not self._queue and not self._closed:
                    self._ready.wait()
                if self._closed:
                    return
                message = self._queue.popleft()
            self._call(message)

    def _call(self, message: Any) -> None:
        try:
            self._callback(message)
        except Exception as exc:
            # A broken callback fails for every message; one traceback per
            # kind of error is what helps to find the mistake.
            if type(exc) not in self._reported:
                self._reported.add(type(exc))
                logger.exception("The callback for %s raised an error (reported once):", self.name)


class _SharedTopic:
    """One rosbridge subscription and everyone who listens to it."""

    def __init__(self, topic: Any):
        self.topic = topic
        # Replaced, never changed: the network thread reads it without a lock
        # (it holds roslibpy's lock then, and a second one could deadlock).
        self.subscriptions: tuple = ()

    def dispatch(self, message: Any) -> None:
        for subscription in self.subscriptions:
            subscription._deliver(message)


class _PendingCall:
    """A service call that waits for its answer."""

    def __init__(self, service: str) -> None:
        self.service = service
        self._done = threading.Event()
        self.result: Any = None
        self.error: Optional[str] = None
        self.answered = False

    @property
    def finished(self) -> bool:
        return self._done.is_set()

    def succeed(self, result: Any) -> None:
        self.result, self.answered = result, True
        self._done.set()

    def fail(self, error: Any, answered: bool = True) -> None:
        self.error, self.answered = str(error), answered
        self._done.set()

    def wait(self, timeout: float) -> bool:
        return wait_for(self._done, timeout)


class RosConnection:
    """One rosbridge connection to the robot, as ``robot.ros``.

    Use it for topics and services pib3 has no method for::

        reply = robot.ros.call("/get_joint_position", {"joint_name": "elbow_left"})
        sub = robot.ros.subscribe("/doa_angle", "std_msgs/msg/Int32", print)
        robot.ros.publish("/timer_period_topic", "std_msgs/msg/Float64", {"data": 0.2})
    """

    #: Longest pause (s) between attempts to get a lost connection back.
    MAX_RECONNECT_DELAY = 4.0

    #: ROS needs a moment to introduce a new publisher to its subscribers;
    #: what is published earlier may reach nobody.
    PUBLISHER_SETTLE_TIME = 0.3

    #: rosbridge reports its own timeout; wait a little longer to hear it.
    _ANSWER_GRACE = 1.0

    def __init__(self, host: str, port: int = 9090):
        self.host = host
        self.port = port
        self._client: Any = None
        # Guards the two tables. roslibpy's own lock is taken inside it, so
        # code on the network thread must not take this one.
        self._lock = threading.RLock()
        self._topics: Dict[str, _SharedTopic] = {}
        self._publishers: Dict[str, tuple] = {}      # name -> (Topic, advertised at)
        self._pending: Set[_PendingCall] = set()
        self._pending_lock = threading.Lock()
        self._network_thread: Optional[threading.Thread] = None

    # ---- connection ----

    @property
    def client(self) -> Any:
        """The underlying ``roslibpy.Ros`` object, or None if closed."""
        return self._client

    @property
    def is_connected(self) -> bool:
        """Whether the connection is up right now."""
        client = self._client
        return client is not None and bool(client.is_connected)

    def open(self, timeout: float = 5.0) -> None:
        """Connect.

        Raises:
            ConnectionError: if the robot cannot be reached, saying why.
        """
        if roslibpy is None:
            raise ImportError(
                "roslibpy is required to connect to the robot. "
                "Install it with: pip install roslibpy"
            )
        if self._client is not None:
            raise RuntimeError("This connection is open already.")

        deadline = time.monotonic() + timeout
        check_port(self.host, self.port, timeout, "rosbridge")
        with _open_lock:
            client = roslibpy.Ros(host=self.host, port=self.port)
            client.factory.maxDelay = self.MAX_RECONNECT_DELAY
            client.on("ready", lambda proto: self._on_ready(client, proto))
            client.on("close", lambda _proto: self._on_close(client))
            # Older roslibpy versions do not wake an event loop that idles.
            client.call_later(0, lambda: None)
            try:
                client.run(timeout=max(1.0, deadline - time.monotonic()))
            except Exception as exc:
                self._abandon(client)
                raise ConnectionError(
                    f"Cannot reach the robot at {self.host}:{self.port}: something answers "
                    f"there, but it is not rosbridge ({exc})."
                ) from exc
        self._client = client

    def close(self) -> None:
        """Disconnect. Everything sent before still goes out."""
        client, self._client = self._client, None
        if client is None:
            return
        with self._lock:
            topics, self._topics = self._topics, {}
            self._publishers = {}
        self._fail_pending("the connection was closed")
        try:
            if client.is_connected:
                closed = threading.Event()
                client.on("close", lambda _proto: closed.set())
                client.close(timeout=1.0)
                closed.wait(1.5)
        except Exception as exc:
            logger.debug("Closing the rosbridge connection: %s", exc)
        self._abandon(client)
        for shared in topics.values():
            for subscription in shared.subscriptions:
                subscription._close()

    @staticmethod
    def _abandon(client: Any) -> None:
        """Stop roslibpy from reconnecting a connection nobody uses any more."""
        factory = client.factory

        def stop() -> None:
            if hasattr(factory, "stopTrying"):       # Twisted transport
                factory.stopTrying()
            else:                                    # asyncio transport
                factory._stop = True

        try:
            client.call_later(0, stop)
            observer = getattr(getattr(factory, "_manager", None), "_log_observer", None)
            if observer is not None:
                observer.stop()
        except Exception as exc:
            logger.debug("Giving up a rosbridge connection: %s", exc)

    def _on_ready(self, client: Any, proto: Any) -> None:
        """Network thread: connected, for the first time or again."""
        self._network_thread = threading.current_thread()
        handlers = getattr(proto, "_message_handlers", None)
        if isinstance(handlers, dict):
            # Without a handler roslibpy logs a traceback instead of the text.
            handlers["status"] = self._on_status
        if client is self._client:
            logger.warning("Connected to the robot (%s) again.", self.host)

    def _on_close(self, client: Any) -> None:
        """Network thread: the connection is gone."""
        if client is not self._client:
            return                        # closed on purpose, or never opened
        logger.warning(
            "Lost the connection to the robot (%s). pib3 reconnects by itself "
            "as soon as the robot answers again.", self.host,
        )
        self._fail_pending("the connection to the robot was lost")

    @staticmethod
    def _on_status(message: Mapping[str, Any]) -> None:
        """Network thread: rosbridge complains about something we sent."""
        level = message.get("level")
        log = logger.warning if level in ("error", "warning") else logger.debug
        log("rosbridge %s: %s", level, message.get("msg"))

    def _connected_client(self) -> Any:
        client = self._client
        if client is None or not client.is_connected:
            raise ConnectionError(
                f"Not connected to the robot ({self.host})."
            )
        return client

    # ---- topics ----

    def subscribe(
        self,
        name: str,
        message_type: str,
        callback: Callable[[Dict[str, Any]], None],
        queue_size: Optional[int] = DEFAULT_QUEUE_SIZE,
    ) -> Subscription:
        """Call ``callback(message)`` for every message on a topic.

        Args:
            name: Topic, e.g. ``"/imu"``.
            message_type: Its ROS type, e.g. ``"sensor_msgs/msg/Imu"``.
            callback: Gets the message as a dict, on a thread of its own.
            queue_size: Messages to keep while the callback is busy; 1 always
                delivers the newest. (None calls back on the network thread:
                the callback must be quick and must not use the robot.)

        Returns:
            The :class:`Subscription`; call ``unsubscribe()`` to end it.
        """
        client = self._connected_client()
        subscription = Subscription(self, name, message_type, callback, queue_size)
        with self._lock:
            shared = self._topics.get(name)
            if shared is not None:
                shared.subscriptions += (subscription,)
            else:
                shared = _SharedTopic(roslibpy.Topic(client, name, message_type))
                shared.subscriptions = (subscription,)
                self._topics[name] = shared
                shared.topic.subscribe(shared.dispatch)
        return subscription

    def _remove(self, subscription: Subscription) -> None:
        with self._lock:
            shared = self._topics.get(subscription.name)
            if shared is None or subscription not in shared.subscriptions:
                return
            shared.subscriptions = tuple(
                s for s in shared.subscriptions if s is not subscription)
            if not shared.subscriptions:
                del self._topics[subscription.name]
                shared.topic.unsubscribe()

    def advertise(self, name: str, message_type: str) -> None:
        """Announce that this program will publish on a topic.

        :meth:`publish` does this by itself. Calling it early saves the first
        message the short wait until the robot knows the new publisher.
        """
        self._publisher(name, message_type)

    def _publisher(self, name: str, message_type: str) -> tuple:
        client = self._connected_client()
        with self._lock:
            entry = self._publishers.get(name)
            if entry is None:
                topic = roslibpy.Topic(client, name, message_type)
                topic.advertise()
                entry = self._publishers[name] = (topic, time.monotonic())
            return entry

    def publish(self, name: str, message_type: str, message: Mapping[str, Any]) -> None:
        """Send one message to a topic.

        The first message on a topic waits up to
        :attr:`PUBLISHER_SETTLE_TIME` seconds, so that it does not get lost.
        """
        topic, advertised = self._publisher(name, message_type)
        wait = advertised + self.PUBLISHER_SETTLE_TIME - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        topic.publish(roslibpy.Message(dict(message)))

    # ---- services ----

    def call(
        self,
        service: str,
        request: Optional[Mapping[str, Any]] = None,
        timeout: float = 5.0,
    ) -> Dict[str, Any]:
        """Call a service and wait for its answer.

        Args:
            service: Name, e.g. ``"/list_models"``.
            request: The request's fields; missing ones are 0, "" or False.
            timeout: Seconds to wait. rosbridge is told to wait as long.

        Returns:
            The answer's fields as a dict.

        Raises:
            ServiceError: if the robot reports a failure or does not answer in
                time; ``answered`` tells the two apart.
            ConnectionError: if the robot is not connected.
        """
        client = self._connected_client()
        if threading.current_thread() is self._network_thread:
            # The answer arrives on this thread, which would wait for it.
            raise RuntimeError(f"{service} cannot be called on pib3's network thread.")

        call = _PendingCall(service)
        message = roslibpy.Message({
            "op": "call_service",
            "id": f"call_service:{service}:{client.id_counter}",
            "service": service,
            "args": dict(request or {}),
            "timeout": float(timeout),
        })

        def send(proto: Any) -> None:
            # roslibpy keeps requests for the next connection if this one just
            # broke. A motion must not start then, long after it was asked for.
            if not call.finished:
                proto.send_ros_service_request(message, call.succeed, call.fail)

        with self._pending_lock:
            self._pending.add(call)
        try:
            client.factory.on_ready(send)
            if not call.wait(timeout + self._ANSWER_GRACE):
                call.fail(f"no answer within {timeout:g} s", answered=False)
        finally:
            with self._pending_lock:
                self._pending.discard(call)

        if call.error is None:
            return dict(call.result or {})
        reason, answered = call.error, call.answered
        if "timeout exceeded" in reason.lower():
            reason, answered = f"no answer within {timeout:g} s", False
        elif "does not exist" in reason.lower():
            reason += ". The robot's program that offers it is not running."
        raise ServiceError(service, reason, answered)

    def _fail_pending(self, reason: str) -> None:
        with self._pending_lock:
            calls: List[_PendingCall] = list(self._pending)
        for call in calls:
            call.fail(reason, answered=False)

    def cancel_calls(self, service: str, reason: str) -> None:
        """Let everyone who waits for ``service`` go on without its answer."""
        with self._pending_lock:
            calls = [call for call in self._pending if call.service == service]
        for call in calls:
            call.fail(reason, answered=False)
