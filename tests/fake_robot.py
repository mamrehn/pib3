"""A pib that exists only on the network.

``FakeRobot`` answers on three local ports like the robot does:

- **rosbridge** (JSON over a websocket): topics, services, the service timeout,
  its message size limit, and the robot's audio, motor and (on request) camera
  nodes behind it
- **pib-api** (HTTP): the motor table, ``GET /motor``, and the poses, ``GET /pose``
- **brickd** (Tinkerforge's binary protocol): three Servo Bricklets 2.0 whose
  channels follow the bricklet's motion ramp

The tests can therefore run pib3 with the real ``roslibpy`` and
``tinkerforge`` packages instead of stand-ins for them. Bugs that live in the
interplay (two subscriptions on one topic, a second connection in one process,
a callback that calls a service) only show up that way.

What it does not prove: that the real robot answers the same. The message
layouts and the motor table follow pib-backend's code (commit e40178af); the
servo functions follow Tinkerforge's documentation.
"""

import base64
import hashlib
import http.server
import json
import math
import queue
import re
import socket
import struct
import threading
import time

from types import SimpleNamespace

import cv2
import numpy as np

from pib3.backends.base import RobotBackend
from pib3.backends.detection_messages import (
    COCO_KEYPOINT_NAMES, HAND_KEYPOINT_NAMES, detection_topic, make_detection,
    make_detection_array)
from pib3.backends.robot import PIB_SERVO_CHANNELS
from pib3.backends.rosbridge import ServiceError
from pib3.types import AIModel

SERVO_UIDS = {1: "2cPP", 2: "2cPm", 3: "2cPQ"}
# Stack positions as found on the robot: shoulders, left arm, right arm.
SERVO_POSITIONS = {2: "a", 3: "b", 1: "c"}

_BASE58 = "123456789abcdefghijkmnopqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ"


def _uid_number(uid):
    value = 0
    for char in uid:
        value = value * 58 + _BASE58.index(char)
    return value


def wait_until(condition, timeout=3.0):
    """Poll ``condition`` until it is true; returns whether it became true."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.005)
    return bool(condition())


class MemoryRos:
    """Stands in for ``robot.ros`` in tests that need no network.

    ``handlers`` maps a service to a function of its request. A service
    without a handler does not answer.
    """

    def __init__(self, handlers=None):
        self.is_connected = True
        self.handlers = dict(handlers or {})
        self.calls = []                          # (service, request, timeout)
        self.subscriptions = []
        self.published = []                      # (topic, type, message)

    def call(self, service, request=None, timeout=5.0):
        request = dict(request or {})
        self.calls.append((service, request, timeout))
        if service not in self.handlers:
            raise ServiceError(service, "no answer", answered=False)
        return self.handlers[service](request)

    def subscribe(self, name, message_type, callback, queue_size=16):
        subscription = SimpleNamespace(name=name, message_type=message_type,
                                       callback=callback, unsubscribe=lambda: None)
        self.subscriptions.append(subscription)
        return subscription

    def advertise(self, name, message_type):
        pass

    def publish(self, name, message_type, message):
        self.published.append((name, message_type, message))

    def cancel_calls(self, service, reason):
        pass

    def close(self):
        self.is_connected = False


class _Server:
    """Accepts TCP connections and runs ``handle(sock)`` in a thread for each."""

    def __init__(self, handle, name):
        self._handle, self._name = handle, name
        self._listener = socket.create_server(("127.0.0.1", 0))
        self.port = self._listener.getsockname()[1]
        self.sockets = set()
        self._lock = threading.Lock()
        self._closed = False
        threading.Thread(target=self._accept, name=name, daemon=True).start()

    def _accept(self):
        while True:
            try:
                sock, _ = self._listener.accept()
            except OSError:
                return
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self._lock:
                if self._closed:
                    sock.close()
                    return
                self.sockets.add(sock)
            threading.Thread(target=self._run, args=(sock,), name=self._name,
                             daemon=True).start()

    def _run(self, sock):
        try:
            self._handle(sock)
        except (OSError, EOFError):
            pass
        finally:
            with self._lock:
                self.sockets.discard(sock)
            sock.close()

    def drop_clients(self):
        """Cut every connection, like a robot that left the network."""
        with self._lock:
            sockets = list(self.sockets)
        for sock in sockets:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def close(self):
        with self._lock:
            self._closed = True
        # shutdown() wakes the thread blocked in accept(); close() alone does not.
        try:
            self._listener.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._listener.close()
        self.drop_clients()


def _read_exactly(sock, count):
    data = b""
    while len(data) < count:
        chunk = sock.recv(count - len(data))
        if not chunk:
            raise EOFError
        data += chunk
    return data


# ==================== servos ====================


class ServoChannel:
    """One bricklet output with its trapezoidal ramp. Units: 0.01 deg, seconds."""

    def __init__(self):
        self.lock = threading.RLock()
        self.enabled = False
        self.velocity, self.acceleration, self.deceleration = 9000, 9000, 9000
        self.degree = (-9000, 9000)
        self.pulse_width = (1000, 2000)
        self.period = 19500
        self.target = 0
        self.targets = []                # every set_position, for the tests
        self.callback_enabled = False
        self._position = 0.0
        self._speed = 0.0
        self._time = time.monotonic()
        self._announce = False

    def set_target(self, target):
        with self.lock:
            self._advance()
            self.target = target
            self.targets.append(target)
            self._announce = True

    def place(self, position):
        """Put the channel somewhere without a move."""
        with self.lock:
            self._time = time.monotonic()
            self._position, self._speed, self.target = float(position), 0.0, position
            self._announce = False

    def _advance(self):
        now = time.monotonic()
        while self._time < now:
            step = min(0.001, now - self._time)
            self._time += step
            gap = self.target - self._position
            if not self.enabled or (gap == 0 and self._speed == 0):
                self._time = now
                self._speed = 0.0
                return
            if not self.velocity:        # 0 = no limit
                self._position, self._speed = float(self.target), 0.0
                continue
            limit = float(self.velocity)
            if self.deceleration:
                limit = min(limit, math.sqrt(2.0 * self.deceleration * abs(gap)))
            wanted = math.copysign(limit, gap)
            if wanted * self._speed < 0:             # first brake, then turn
                brake = self.deceleration * step if self.deceleration else abs(self._speed)
                self._speed -= math.copysign(min(brake, abs(self._speed)), self._speed)
            elif self.acceleration and abs(wanted) > abs(self._speed):
                self._speed += math.copysign(
                    min(self.acceleration * step, abs(wanted - self._speed)), wanted)
            else:
                self._speed = wanted
            move = self._speed * step
            if abs(gap) <= abs(move) and move * gap >= 0:
                self._position, self._speed = float(self.target), 0.0
            else:
                self._position += move

    @property
    def position(self):
        with self.lock:
            self._advance()
            return int(round(self._position))

    @property
    def speed(self):
        with self.lock:
            self._advance()
            return int(round(abs(self._speed)))

    def arrived(self):
        """True once per move, when the ramp has reached the target."""
        with self.lock:
            self._advance()
            if self._announce and self._position == self.target:
                self._announce = False
                return self.callback_enabled
            return False


class _Brickd:
    """Tinkerforge's TCP protocol for the three servo bricklets."""

    ENUMERATE, ENUMERATE_CALLBACK, PROBE = 254, 253, 128
    SERVO_BRICKLET_V2 = 2157

    def __init__(self, bricklets):
        #: {uid: [ServoChannel] * 10}
        self.servos = {uid: [ServoChannel() for _ in range(10)] for uid in bricklets}
        self.positions = dict(bricklets)
        self._by_number = {_uid_number(uid): uid for uid in bricklets}
        self.requests = []               # (uid, function id), for counting round trips
        self.broken = set()              # (uid, channel) that answer with an error
        self._server = _Server(self._serve, "fake-brickd")
        self.port = self._server.port
        self.close, self.drop_clients = self._server.close, self._server.drop_clients

    def _serve(self, sock):
        send_lock = threading.Lock()
        done = threading.Event()
        threading.Thread(target=self._announce_arrivals, args=(sock, send_lock, done),
                         name="fake-brickd-callbacks", daemon=True).start()
        try:
            while True:
                header = _read_exactly(sock, 8)
                number, length, function, options, _ = struct.unpack("<IBBBB", header)
                payload = _read_exactly(sock, length - 8)
                if function == self.ENUMERATE:
                    for uid, position in self.positions.items():
                        body = struct.pack("<8s8sc3B3BHB", uid.encode(), b"6ab123",
                                           position.encode(), 1, 0, 0, 2, 0, 3,
                                           self.SERVO_BRICKLET_V2, 0)
                        self._send(sock, send_lock, _uid_number(uid),
                                   self.ENUMERATE_CALLBACK, 0, body)
                    continue
                if function == self.PROBE or number not in self._by_number:
                    continue
                uid = self._by_number[number]
                self.requests.append((uid, function))
                try:
                    answer, error = self._execute(uid, function, payload), 0
                except KeyError:
                    answer, error = b"", 2          # not supported
                except ValueError:
                    answer, error = b"", 1          # invalid parameter
                if options & 0x08:
                    self._send(sock, send_lock, number, function, options, answer, error)
        finally:
            done.set()

    @staticmethod
    def _send(sock, lock, number, function, options, body, error=0):
        packet = struct.pack("<IBBBB", number, 8 + len(body), function, options, error << 6)
        with lock:
            sock.sendall(packet + body)

    def _announce_arrivals(self, sock, lock, done):
        while not done.wait(0.005):
            for uid, channels in self.servos.items():
                for index, channel in enumerate(channels):
                    if channel.arrived():
                        try:
                            self._send(sock, lock, _uid_number(uid), 27, 0,
                                       struct.pack("<Hh", index, channel.target))
                        except OSError:
                            return

    def _execute(self, uid, function, payload):
        channels = self.servos[uid]
        if function == 255:                                     # get_identity
            return struct.pack("<8s8sc3B3BH", uid.encode(), b"6ab123",
                               self.positions[uid].encode(), 1, 0, 0, 2, 0, 3,
                               self.SERVO_BRICKLET_V2)
        if function == 1:                                       # get_status
            enabled = 0
            for index, channel in enumerate(channels):
                enabled |= int(channel.enabled) << index
            return struct.pack(
                "<H10h10h10HH", enabled, *[c.position for c in channels],
                *[min(c.speed, 32767) for c in channels], *[0] * 10, 5000)
        index = struct.unpack_from("<H", payload)[0]
        if index >= 10 or (uid, index) in self.broken:
            raise ValueError
        channel = channels[index]
        with channel.lock:
            if function == 2:                                   # set_enable
                channel._advance()
                channel.enabled = bool(payload[2])
            elif function == 3:
                return struct.pack("<?", channel.enabled)
            elif function == 4:                                 # set_position
                position = struct.unpack_from("<h", payload, 2)[0]
                if not channel.degree[0] <= position <= channel.degree[1]:
                    raise ValueError
                channel.set_target(position)
            elif function == 5:
                return struct.pack("<h", channel.target)
            elif function == 6:                                 # get_current_position
                return struct.pack("<h", channel.position)
            elif function == 7:
                return struct.pack("<H", channel.speed)
            elif function == 8:                                 # set_motion_configuration
                channel._advance()
                (channel.velocity, channel.acceleration,
                 channel.deceleration) = struct.unpack_from("<III", payload, 2)
            elif function == 9:
                return struct.pack("<III", channel.velocity, channel.acceleration,
                                   channel.deceleration)
            elif function == 10:
                channel.pulse_width = struct.unpack_from("<II", payload, 2)
            elif function == 11:
                return struct.pack("<II", *channel.pulse_width)
            elif function == 12:
                channel.degree = struct.unpack_from("<hh", payload, 2)
            elif function == 13:
                return struct.pack("<hh", *channel.degree)
            elif function == 14:
                channel.period = struct.unpack_from("<I", payload, 2)[0]
            elif function == 15:
                return struct.pack("<I", channel.period)
            elif function == 25:                                # position reached callback
                channel.callback_enabled = bool(payload[2])
            elif function == 26:
                return struct.pack("<?", channel.callback_enabled)
            else:
                raise KeyError(function)
        return b""


# ==================== rosbridge ====================


class _Rosbridge:
    """The part of the rosbridge v2 protocol that pib3 uses.

    Like rosbridge 2.7, it runs every service call in a thread of its own and
    handles a client's other messages in order.
    """

    #: rosbridge closes the connection when a message is longer (bytes).
    MAX_MESSAGE_SIZE = 10_000_000

    def __init__(self, service_timeout):
        self.service_timeout = service_timeout   # rosbridge's default is 5 s
        self.published = []                      # (topic, message) from clients
        self.calls = []                          # (service, args, timeout or None)
        self.operations = []                     # every message from clients
        self.services = {}                       # name -> handler(args) -> values
        self.nodes = {}                          # topic -> handler(message) on the robot
        self._clients = {}                       # socket -> (lock, {topic: [ids]})
        self._lock = threading.Lock()
        self._server = _Server(self._serve, "fake-rosbridge")
        self.port = self._server.port
        self.close, self.drop_clients = self._server.close, self._server.drop_clients

    def subscribers(self, topic):
        """How many clients rosbridge would send ``topic`` to."""
        with self._lock:
            return sum(1 for _, topics in self._clients.values() if topics.get(topic))

    def publish(self, topic, message, exclude=None):
        """A node of the robot, or another client, publishes ``message``."""
        with self._lock:
            targets = [(sock, lock) for sock, (lock, topics) in self._clients.items()
                       if topics.get(topic) and sock is not exclude]
        for sock, lock in targets:
            self._send(sock, lock, {"op": "publish", "topic": topic, "msg": message})

    # --- websocket ---

    def _serve(self, sock):
        request = b""
        while b"\r\n\r\n" not in request:
            chunk = sock.recv(4096)
            if not chunk:
                return                            # a port check, not a websocket
            request += chunk
        headers = dict(
            line.split(": ", 1) for line in request.decode("latin-1").split("\r\n")[1:]
            if ": " in line)
        key = {k.lower(): v for k, v in headers.items()}["sec-websocket-key"]
        accept = base64.b64encode(hashlib.sha1(
            (key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
        sock.sendall((
            "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n").encode())
        lock = threading.Lock()
        with self._lock:
            self._clients[sock] = (lock, {})
        try:
            self._read_frames(sock, lock)
        finally:
            with self._lock:
                self._clients.pop(sock, None)

    def _read_frames(self, sock, lock):
        text = b""
        while True:
            first, second = _read_exactly(sock, 2)
            length = second & 0x7F
            if length == 126:
                length = struct.unpack(">H", _read_exactly(sock, 2))[0]
            elif length == 127:
                length = struct.unpack(">Q", _read_exactly(sock, 8))[0]
            if len(text) + length > self.MAX_MESSAGE_SIZE:
                return
            mask = _read_exactly(sock, 4) if second & 0x80 else b"\0\0\0\0"
            payload = _read_exactly(sock, length)
            if any(mask):
                repeated = (mask * (length // 4 + 1))[:length]
                payload = (int.from_bytes(payload, "big")
                           ^ int.from_bytes(repeated, "big")).to_bytes(length, "big")
            opcode = first & 0x0F
            if opcode == 0x8:                     # close: answer it and hang up
                with lock:
                    sock.sendall(bytes([0x88, len(payload)]) + payload)
                return
            if opcode == 0x9:                     # ping
                with lock:
                    sock.sendall(bytes([0x8A, len(payload)]) + payload)
                continue
            if opcode == 0xA:
                continue
            text += payload
            if first & 0x80:
                message, text = json.loads(text.decode("utf-8")), b""
                self._handle(sock, lock, message)

    @staticmethod
    def _send(sock, lock, message):
        data = json.dumps(message).encode("utf-8")
        if len(data) < 126:
            header = struct.pack(">BB", 0x81, len(data))
        elif len(data) < 65536:
            header = struct.pack(">BBH", 0x81, 126, len(data))
        else:
            header = struct.pack(">BBQ", 0x81, 127, len(data))
        try:
            with lock:
                sock.sendall(header + data)
        except OSError:
            pass

    # --- protocol ---

    def _handle(self, sock, lock, message):
        self.operations.append(message)
        operation, topic = message["op"], message.get("topic")
        if operation == "subscribe":
            with self._lock:
                self._clients[sock][1].setdefault(topic, []).append(message.get("id"))
        elif operation == "unsubscribe":
            with self._lock:
                topics = self._clients[sock][1]
                if message.get("id") in topics.get(topic, []):
                    topics[topic].remove(message["id"])
                else:
                    topics.pop(topic, None)       # without an id: all of them
        elif operation == "publish":
            self.published.append((topic, message["msg"]))
            self.publish(topic, message["msg"])
            if topic in self.nodes:
                self.nodes[topic](message["msg"])
        elif operation == "call_service":
            threading.Thread(target=self._call, args=(sock, lock, message),
                             name=f"fake-rosbridge-{message['service']}", daemon=True).start()

    def _call(self, sock, lock, message):
        service = message["service"]
        self.calls.append((service, message.get("args", {}), message.get("timeout")))
        handler = self.services.get(service)
        answer = {"op": "service_response", "id": message.get("id"), "service": service}
        if handler is None:
            answer.update(result=False, values=f"Service {service} does not exist")
        else:
            box = {}

            def run():
                try:
                    box["values"] = handler(message.get("args", {}))
                except Exception as exc:
                    box["error"] = str(exc)

            worker = threading.Thread(target=run, name=f"fake-service-{service}", daemon=True)
            worker.start()
            worker.join(message.get("timeout") or self.service_timeout)
            if "values" in box:
                answer.update(result=True, values=box["values"])
            else:
                answer.update(result=False, values=box.get(
                    "error", "Timeout exceeded while waiting for service response"))
        self._send(sock, lock, answer)


# ==================== the robot ====================

#: Fields of datatypes/MotorSettings with the value rosbridge fills in for a
#: field the message leaves out.
MOTOR_SETTINGS_DEFAULTS = {
    "motor_name": "", "turned_on": False, "pulse_width_min": 0, "pulse_width_max": 0,
    "rotation_range_min": 0, "rotation_range_max": 0, "velocity": 0, "acceleration": 0,
    "deceleration": 0, "period": 0, "visible": False, "invert": False,
}


class _AudioPlayer:
    """The robot's audio_player node: one queue for sounds and speech.

    It plays ``speed`` times faster than the real one, so that the tests need
    not wait. A sentence takes ``synthesis_time`` seconds to prepare.
    """

    RATE = 44100
    LETTERS_PER_SECOND = 14.0

    def __init__(self, ros, speed=20.0, synthesis_time=0.05):
        self.speed, self.synthesis_time = speed, synthesis_time
        self.heard = []                          # ("sound", seconds) or ("speech", text)
        self.speech = []                         # every request of the speech service
        self.volume = 70
        self._queue = queue.Queue()
        self._lock = threading.Lock()
        self._count, self._cleared = 0, 0
        self._one_at_a_time = threading.Lock()   # the node's callback group
        ros.nodes["/audio_playback"] = self._sound
        ros.services.update({
            "/play_audio_from_speech": self._speak,
            "/play_audio_from_file": self._file,
            "/clear_playback_queue": self._clear,
            "/set_volume": self._set_volume,
        })
        threading.Thread(target=self._play, name="fake-audio", daemon=True).start()

    def _put(self, kind, content, seconds, parts):
        done = threading.Event()
        with self._lock:
            order, self._count = self._count, self._count + 1
        self._queue.put((order, kind, content, seconds, parts, done))
        return done

    def _play(self):
        while True:
            order, kind, content, seconds, parts, done = self._queue.get()
            for part in range(parts):
                if order < self._cleared:
                    break
                if part == 0:
                    self.heard.append((kind, content))
                time.sleep(seconds / parts / self.speed)
            done.set()
            self._queue.task_done()

    @property
    def silent(self):
        """Whether nothing plays, waits or is being prepared."""
        return not self._queue.unfinished_tasks and not self._one_at_a_time.locked()

    def _sound(self, message):
        seconds = len(message["data"]) / self.RATE
        self._put("sound", seconds, seconds, 1)          # one message, one piece

    def _speak(self, args):
        with self._one_at_a_time:
            self.speech.append(args)
            done = None
            for sentence in re.findall(r"[^.!?]+[.!?]*", args["speech"]):
                time.sleep(self.synthesis_time)
                seconds = len(sentence) / self.LETTERS_PER_SECOND
                done = self._put("speech", sentence.strip(), seconds, max(1, int(10 * seconds)))
            if args.get("join") and done:
                done.wait()
        return {}

    def _file(self, args):
        with self._one_at_a_time:
            done = self._put("file", args["filepath"], 1.0, 10)
            if args.get("join"):
                done.wait()
        return {}

    def _clear(self, _args):
        with self._lock:
            self._cleared = self._count
        return {}

    def _set_volume(self, args):
        self.volume = args["percent"]
        return {"successful": True}


class _Microphone:
    """The robot's audio streamer: a ramp of samples while someone listens."""

    def __init__(self, ros, rate=16000, chunk=1024, speed=20.0):
        self.rate, self.chunk, self.speed = rate, chunk, speed
        self._ros = ros
        self._closed = threading.Event()
        ros.services["/get_mic_configuration"] = lambda _args: {
            "mic_channels": 1, "chunk_size": self.chunk, "audio_format": 8,
            "sample_rate": self.rate}
        threading.Thread(target=self._stream, name="fake-microphone", daemon=True).start()

    def _stream(self):
        position = 0
        while not self._closed.wait(self.chunk / self.rate / self.speed):
            if not self._ros.subscribers("/audio_stream"):
                position = 0
                continue
            self._ros.publish("/audio_stream", {"layout": {}, "data": [
                n % 1000 for n in range(position, position + self.chunk)]})
            position += self.chunk

    def close(self):
        self._closed.set()

class _Camera:
    """The camera node: pictures, the motion sensor, and models on request.

    The camera sits in the head and sees one person, who stands still in the
    direction ``person`` (degrees, positive: to the robot's right). So the
    picture follows the head, and a program that turns the wrong way loses
    the person. Results arrive ``delay`` seconds after their picture.
    """

    WIDTH, HEIGHT = 1280, 720
    FIELD_OF_VIEW = 69.0                         # degrees, OAK-D Lite
    TASKS = {AIModel.YOLO26S.value: "object_detection",
             AIModel.POSE_YOLO.value: "pose_estimation",
             AIModel.HAND.value: "hand_tracking"}

    def __init__(self, ros, head, rate=10.0, delay=0.3, person=20.0):
        self.rate, self.delay, self.person = rate, delay, person
        self.owners = {model: set() for model in self.TASKS}
        self._ros, self._head = ros, head        # head(): where it points, degrees
        self._closed = threading.Event()
        ros.services.update({
            "/list_models": lambda _args: {"models": self._models(), "total_shaves": 16},
            "/start_model": lambda args: self._hold(args, True),
            "/stop_model": lambda args: self._hold(args, False),
        })
        threading.Thread(target=self._run, name="fake-camera", daemon=True).start()

    def close(self):
        self._closed.set()

    @property
    def x(self):
        """Where the person is in the picture now: 0 left, 0.5 middle, 1 right."""
        return 0.5 + (self.person - self._head()) / self.FIELD_OF_VIEW

    def _models(self):
        return [{"model_id": model, "task": task, "licence": "", "shaves": 6,
                 "size_bytes": 1, "available": True, "active": bool(self.owners[model])}
                for model, task in self.TASKS.items()]

    def _hold(self, args, start):
        model, owner = args["model_id"], args["owner"]
        if model not in self.owners:
            return {"success": False, "message": f"Unknown model: {model}"}
        (self.owners[model].add if start else self.owners[model].discard)(owner)
        return {"success": True, "message": ""}

    def _result(self, model, x):
        """The DetectionArray for a picture in which the person is at ``x``."""
        left, right = (x - 0.05) * self.WIDTH, (x + 0.05) * self.WIDTH
        if right <= 0 or left >= self.WIDTH:
            return make_detection_array(model, [], self.WIDTH, self.HEIGHT)
        box = (max(0, left), 200, min(self.WIDTH, right), 700)
        middle = (left + right) / 2
        names, label = (), "person"
        if model == AIModel.POSE_YOLO.value:
            names = COCO_KEYPOINT_NAMES
        elif model == AIModel.HAND.value:
            names, label = HAND_KEYPOINT_NAMES, "hand"
        points = [(name, middle + 2 * (i % 5), 210 + 20 * i) for i, name in enumerate(names)]
        return make_detection_array(
            model, [make_detection(label, 0.9, box, points)], self.WIDTH, self.HEIGHT)

    def _picture(self, x):
        image = np.full((self.HEIGHT // 4, self.WIDTH // 4, 3), 90, np.uint8)
        cv2.circle(image, (int(x * self.WIDTH / 4), 90), 12, (0, 200, 255), -1)
        return base64.b64encode(cv2.imencode(".jpg", image)[1].tobytes()).decode("ascii")

    def _run(self):
        waiting, count = [], 0                   # results: (when, topic, message)
        while not self._closed.wait(1.0 / self.rate):
            now, x, count = time.monotonic(), self.x, count + 1
            if self._ros.subscribers("/camera_topic"):
                self._ros.publish("/camera_topic", {"data": self._picture(x)})
            if self._ros.subscribers("/imu"):
                zero = {"x": 0.0, "y": 0.0, "z": 0.0}
                for _ in range(max(1, round(100 / self.rate))):       # 100 Hz
                    self._ros.publish("/imu", {
                        "header": {}, "linear_acceleration": {**zero, "z": 9.81},
                        "angular_velocity": zero})
            for model, owners in self.owners.items():
                if owners:
                    waiting.append((now + self.delay, "/" + detection_topic(model),
                                    self._result(model, x)))
            while waiting and waiting[0][0] <= now:
                self._ros.publish(*waiting.pop(0)[1:])
            if count % max(1, round(self.rate)) == 0:                 # 1 Hz
                self._ros.publish("/models_status", {"header": {}, "models": [
                    {"model_id": model, "active": bool(owners), "fps": self.rate, "shaves": 6,
                     "state": "running" if owners else "idle", "message": ""}
                    for model, owners in self.owners.items()]})

#: The poses every pib has, in 1/100 degree (pib-backend, default_pose_constants.py).
#: Joints that are not named are at 0.
POSES = {
    "Startup/Resting": {
        "shoulder_vertical_left": -6800, "shoulder_horizontal_left": 8900,
        "shoulder_vertical_right": -7000, "shoulder_horizontal_right": -9000,
        **{name: -9000 for name in RobotBackend.MOTOR_NAMES
           if name.startswith(("thumb", "index", "middle", "ring", "pinky"))},
    },
    "Calibration": {},
}


def _snake_to_camel(name):
    head, *rest = name.split("_")
    return head + "".join(part.capitalize() for part in rest)


class FakeRobot:
    """See the module docstring. Use as a context manager.

    Args:
        motor_table: Schema of pib-api's motor table: ``"controller"`` (since
            2026-09-17), ``"bricklet_pins"`` (before) or None (no pib-api).
        bricklets: Whether the brick daemon runs.
        service_timeout: rosbridge's own service timeout in seconds.
        uids: Servo bricklet UIDs per role (1 right arm, 2 shoulders/head,
            3 left arm).
        audio: Whether the robot's audio nodes run.
        camera: Whether the camera node runs.
    """

    host = "127.0.0.1"

    def __init__(self, motor_table="controller", bricklets=True, service_timeout=5.0,
                 uids=None, audio=True, camera=False):
        self.uids = dict(uids or SERVO_UIDS)
        self.motor_table_format = motor_table
        self.settings = {
            name: {
                "motor_name": name, "turned_on": True, "pulse_width_min": 700,
                "pulse_width_max": 2500, "rotation_range_min": -9000,
                "rotation_range_max": 9000, "velocity": 16000, "acceleration": 10000,
                "deceleration": 5000, "period": 19500, "visible": True, "invert": False,
            }
            for name in RobotBackend.MOTOR_NAMES
        }
        self.pin_inverts = {}                    # motor -> bool, old schema only
        self.poses = {pose: {name: angles.get(name, 0) for name in self.settings}
                      for pose, angles in POSES.items()}
        self.targets = {name: 0 for name in self.settings}
        self.brickd = _Brickd({
            uid: SERVO_POSITIONS[role] for role, uid in self.uids.items()
        }) if bricklets else None
        for name in self.settings:
            self.configure(name)
        self.ros = _Rosbridge(service_timeout)
        self.ros.services.update({
            "/apply_joint_trajectory": self._apply_joint_trajectory,
            "/apply_motor_settings": self._apply_motor_settings,
            "/get_joint_position": self._get_joint_position,
            "/rosapi/topics": lambda _args: {
                "topics": ["/imu", "/camera_topic"],
                "types": ["sensor_msgs/msg/Imu", "std_msgs/msg/String"]},
        })
        self.audio = _AudioPlayer(self.ros) if audio else None
        self.microphone = _Microphone(self.ros) if audio else None
        self.camera = _Camera(self.ros, self.head) if camera else None
        self._api = None
        if motor_table is not None:
            self._api = self._start_api()

    # --- lifecycle ---

    @property
    def port(self):
        return self.ros.port

    @property
    def tinkerforge_port(self):
        return self.brickd.port if self.brickd else 1     # port 1: refused

    @property
    def api_port(self):
        return self._api.server_address[1] if self._api else 1

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        for node in (self.microphone, self.camera):
            if node:
                node.close()
        self.ros.close()
        if self.brickd:
            self.brickd.close()
        if self._api:
            self._api.shutdown()
            self._api.server_close()

    # --- the robot's nodes ---

    def channel(self, motor):
        """The servo channel that drives ``motor``."""
        role, channel = PIB_SERVO_CHANNELS[motor]
        return self.brickd.servos[self.uids[role]][channel]

    def head(self):
        """Where the head points: degrees, positive to the robot's right."""
        return self.channel("turn_head_motor").position / 100.0

    def move(self, motor, centidegrees):
        """What motor_control does with one joint of a trajectory."""
        settings = self.settings[motor]
        low, high = settings["rotation_range_min"], settings["rotation_range_max"]
        self.targets[motor] = int(centidegrees)
        position = min(max(int(centidegrees), low), high)
        if settings["invert"]:
            position = -position
        if self.brickd:
            channel = self.channel(motor)
            channel.enabled = True
            channel.set_target(position)
        self.ros.publish("/joint_trajectory", {
            "joint_names": [motor],
            "points": [{"positions": [float(centidegrees)], "velocities": []}],
        })

    def report_motor_power(self, turned_on):
        """What relay_control publishes once per second."""
        topic = "/solid_state_relay_state"
        wait_until(lambda: self.ros.subscribers(topic))     # the next second's message
        self.ros.publish(topic, {"turned_on": turned_on})

    def _apply_joint_trajectory(self, args):
        trajectory = args["joint_trajectory"]
        for motor, point in zip(trajectory["joint_names"], trajectory["points"]):
            self.move(motor, point["positions"][0])
        return {"successful": True}

    def configure(self, motor, **changes):
        """Change a motor's settings, as Cerebra does."""
        settings = self.settings[motor]
        settings.update(changes)
        if self.brickd:
            channel = self.channel(motor)
            with channel.lock:
                channel._advance()
                channel.velocity = settings["velocity"]
                channel.acceleration = settings["acceleration"]
                channel.deceleration = settings["deceleration"]
                channel.enabled = settings["turned_on"]

    def _apply_motor_settings(self, args):
        # Fields the client left out arrive at the node as 0 / False.
        settings = {**MOTOR_SETTINGS_DEFAULTS, **args["motor_settings"]}
        motor = settings["motor_name"]
        if motor not in self.settings:
            return {"settings_applied": False, "settings_persisted": False}
        self.configure(motor, **settings)
        self.ros.publish("/motor_settings", settings)
        return {"settings_applied": True, "settings_persisted": True}

    def _get_joint_position(self, args):
        motor = args.get("joint_name")
        if motor not in self.targets:
            return {"successful": False, "position": 0, "message": f"unknown motor {motor}"}
        # The backend answers with the bricklet's target, invert not undone.
        sign = -1 if self.settings[motor]["invert"] else 1
        return {"successful": True, "position": sign * self.targets[motor], "message": ""}

    # --- pib-api ---

    def motor_table(self):
        """The body of ``GET /motor``."""
        motors = []
        for name, settings in self.settings.items():
            role, channel = PIB_SERVO_CHANNELS[name]
            motor = {_snake_to_camel(key): value for key, value in settings.items()
                     if key != "motor_name"}
            motor["name"] = name
            if self.motor_table_format == "controller":
                motor.update(
                    channel=channel, currentLimit=None, torqueLimit=None,
                    controller={"kind": "tinkerforge_bricklet", "deviceType": "Servo Bricklet",
                                "address": self.uids[role], "number": role,
                                "supplyVoltage": None})
            else:
                motor["brickletPins"] = [{
                    "pin": channel, "invert": self.pin_inverts.get(name, False),
                    "bricklet": self.uids[role]}]
            motors.append(motor)
        return {"motors": motors}

    def _start_api(self):
        robot = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                table = {m["name"]: m for m in robot.motor_table()["motors"]}
                parts = self.path.strip("/").split("/")
                poses = {f"id-{i}": name for i, name in enumerate(robot.poses)}
                if parts == ["motor"]:
                    body = robot.motor_table()
                elif parts == ["pose"]:
                    body = {"poses": [{"poseId": i, "name": name, "deletable": False}
                                      for i, name in poses.items()]}
                elif len(parts) == 3 and parts[0] == "pose" and parts[1] in poses:
                    body = {"motorPositions": [
                        {"motorName": name, "position": position}
                        for name, position in robot.poses[poses[parts[1]]].items()]}
                elif len(parts) == 3 and parts[2] == "settings" and parts[1] in table:
                    body = {k: v for k, v in table[parts[1]].items()
                            if k not in ("controller", "channel", "currentLimit",
                                         "torqueLimit", "brickletPins")}
                else:
                    self.send_error(404)
                    return
                data = json.dumps(body).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, *args):
                pass

        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05},
                         name="fake-pib-api", daemon=True).start()
        return server
