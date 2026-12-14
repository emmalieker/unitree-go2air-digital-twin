"""
unitree_webrtc_connect (twin stand-in) - makes your scripts talk to go2_twin.py.

What it does
  Has the same names your scripts import from the real unitree_webrtc_connect
  (UnitreeWebRTCConnection, WebRTCConnectionMethod, discover_ip_sn, RTC_TOPIC,
  SPORT_CMD) and the same calls they use (connect, disconnect,
  datachannel.pub_sub.publish_request_new / publish_without_callback / publish /
  subscribe / unsubscribe, video.add_track_callback / switchVideoChannel,
  audio.add_track_callback / switchAudioChannel). Instead of WebRTC to the dog it
  opens a local socket to the twin. Scripts are NOT edited: run_with_twin.sh puts
  this folder first on PYTHONPATH, so `import unitree_webrtc_connect` finds this
  stand-in instead of the real library. Run them normally and the real library is used.

Inputs   : TWIN_HOST / TWIN_PORT below, or environment variables GO2_TWIN_HOST /
           GO2_TWIN_PORT. The serial your script passes is accepted and ignored; so is the ip,
           unless it has the form "host:port" (v1.2.0: one script talking to SEVERAL twins,
           e.g. the two-player Quest race: ip="127.0.0.1:8775").
Outputs  : messages to the twin; callbacks with the twin's state; video frames
           with .to_ndarray(format="bgr24") like aiortc frames.
Limits   : no audio from the dog (audio callbacks never fire: use the laptop mic);
           only the API surface the project's scripts use is implemented.
Requires : Python 3.9+, numpy; opencv-python for video frames.

Like the real library 2.3.0: datachannel, video and audio exist only after
connect() (REAL_INIT_ORDER True), so a script that uses them before connect()
crashes here too, as it would on the dog.

Author: Emma L. D. Lieker, 2026-12-07, Version 1.2.0
"""
# =============================================================================
# MASTER VALUES
# =============================================================================
TWIN_HOST       = "127.0.0.1"     # where go2_twin.py listens (its HOST)
TWIN_PORT       = 8765            # its PORT
TWIN_SERIAL     = "TWIN-GO2-SIM"  # serial number reported by discover_ip_sn
REAL_INIT_ORDER = True            # True: datachannel/video/audio made in connect(), like the real lib
CONNECT_TIMEOUT = 5.0             # s
REQUEST_TIMEOUT = 5.0             # s, publish_request_new waits this long for the twin
# =============================================================================

import os
import sys
import json
import asyncio
import inspect
import itertools
from enum import Enum

import numpy as np

from .constants import RTC_TOPIC, SPORT_CMD, VUI_COLOR      # noqa: F401  (re-exported)

_HOST = os.environ.get("GO2_TWIN_HOST", TWIN_HOST)
_PORT = int(os.environ.get("GO2_TWIN_PORT", TWIN_PORT))
_ids = itertools.count(1)

print(f"[twin shim] unitree_webrtc_connect is the DIGITAL TWIN stand-in -> {_HOST}:{_PORT}", file=sys.stderr)


class WebRTCConnectionMethod(Enum):
    LocalAP = 1
    LocalSTA = 2
    Remote = 3


def discover_ip_sn(timeout=None, device_type=None, sn=None, *args, **kwargs):
    """Like the real discovery: {serial: ip}. The twin is always 'found'."""
    return {sn or TWIN_SERIAL: _HOST}


class _VideoFrame:
    """Minimal stand-in for aiortc's av.VideoFrame."""
    def __init__(self, jpeg):
        self._jpeg = jpeg
        self._img = None

    def _decode(self):
        if self._img is None:
            import cv2
            self._img = cv2.imdecode(np.frombuffer(self._jpeg, np.uint8), cv2.IMREAD_COLOR)
        return self._img

    @property
    def width(self):
        return self._decode().shape[1]

    @property
    def height(self):
        return self._decode().shape[0]

    def to_ndarray(self, format="bgr24"):
        img = self._decode()
        if format == "rgb24":
            return img[:, :, ::-1].copy()
        return img.copy()


class _Track:
    def __init__(self):
        self.kind = "video"
        self._q = asyncio.Queue(maxsize=2)

    def _put(self, frame):
        if self._q.full():
            try:
                self._q.get_nowait()                      # keep only the newest frame
            except asyncio.QueueEmpty:
                pass
        self._q.put_nowait(frame)

    async def recv(self):
        return await self._q.get()


class _PubSub:
    def __init__(self, conn):
        self._conn = conn
        self._subs = {}
        self._pending = {}

    def _send(self, msg):
        self._conn._send(msg)

    async def publish_request_new(self, topic, options=None):
        options = options or {}
        req_id = next(_ids)
        data = {"header": {"identity": {"id": req_id, "api_id": options.get("api_id", 0)}},
                "parameter": options.get("parameter", "")}
        if isinstance(data["parameter"], dict):
            data["parameter"] = json.dumps(data["parameter"])
        fut = asyncio.get_running_loop().create_future()
        self._pending[req_id] = fut
        self._send({"op": "req", "id": req_id, "topic": topic, "data": data})
        try:
            return await asyncio.wait_for(fut, REQUEST_TIMEOUT)
        finally:
            self._pending.pop(req_id, None)

    def publish_without_callback(self, topic, data=None, msg_type=None):
        self._send({"op": "pub", "topic": topic, "data": data or {}, "msg_type": msg_type})

    async def publish(self, topic, data=None, msg_type=None):
        self.publish_without_callback(topic, data, msg_type)
        return None

    def subscribe(self, topic, callback=None):
        self._subs.setdefault(topic, []).append(callback)
        self._send({"op": "sub", "topic": topic})

    def unsubscribe(self, topic):
        self._subs.pop(topic, None)
        self._send({"op": "unsub", "topic": topic})

    def _deliver(self, msg):
        for cb in self._subs.get(msg.get("topic"), []):
            if cb is None:
                continue
            try:
                res = cb(msg)
                if inspect.isawaitable(res):
                    asyncio.ensure_future(res)
            except Exception as e:
                print(f"[twin shim] callback error on {msg.get('topic')}: {e!r}", file=sys.stderr)

    def _response(self, msg):
        fut = self._pending.get(msg.get("id"))
        if fut is not None and not fut.done():
            fut.set_result({"type": "res", "topic": msg.get("topic"), "data": msg.get("data")})


class _DataChannel:
    def __init__(self, conn):
        self.pub_sub = _PubSub(conn)

    def set_decoder(self, *args, **kwargs):
        pass

    async def disableTrafficSaving(self, *args, **kwargs):
        return True


class _Video:
    def __init__(self, conn):
        self._conn = conn
        self._callbacks = []
        self._track = None

    def add_track_callback(self, callback):
        self._callbacks.append(callback)

    def switchVideoChannel(self, on):
        if on and self._track is None:
            self._track = _Track()
            for cb in self._callbacks:
                res = cb(self._track)
                if inspect.isawaitable(res):
                    asyncio.ensure_future(res)
        self._conn._send({"op": "video", "on": bool(on)})


class _Audio:
    def __init__(self):
        self._warned = False

    def add_track_callback(self, callback):
        if not self._warned:
            print("[twin shim] dog microphone is not simulated: audio callbacks will not fire "
                  "(use the laptop microphone).", file=sys.stderr)
            self._warned = True

    def switchAudioChannel(self, on):
        pass


class UnitreeWebRTCConnection:
    def __init__(self, connectionMethod=None, serialNumber=None, ip=None, username=None,
                 password=None, *args, **kwargs):
        self.connectionMethod = connectionMethod
        self.host, self.port = _HOST, _PORT
        if isinstance(ip, str) and ip.count(":") == 1:        # "host:port" = this connection's own twin
            h, p = ip.split(":")
            self.host, self.port = h or _HOST, int(p)
        self.ip = self.host
        self.sn = serialNumber or TWIN_SERIAL
        self.isConnected = False
        if not REAL_INIT_ORDER:
            self._make_channels()
        self._reader = self._writer = self._task = self._loop = None

    def _make_channels(self):
        if getattr(self, "datachannel", None) is None:
            self.datachannel = _DataChannel(self)
            self.video = _Video(self)
            self.audio = _Audio()

    async def connect(self):
        try:
            self._reader, self._writer = await asyncio.wait_for(
                asyncio.open_connection(self.host, self.port, limit=2 ** 24), CONNECT_TIMEOUT)
        except (OSError, asyncio.TimeoutError) as e:
            raise ConnectionError(f"Digital twin not reachable at {self.host}:{self.port}. "
                                  f"Start it first: mjpython go2_twin.py ({e})") from e
        self._make_channels()
        self.isConnected = True
        self._loop = asyncio.get_running_loop()
        self._task = asyncio.ensure_future(self._read_loop())
        print(f"[twin shim] connected to the digital twin at {self.host}:{self.port}", file=sys.stderr)

    async def disconnect(self):
        self.isConnected = False
        if self._task:
            self._task.cancel()
        if self._writer:
            try:
                self._writer.close()
                await self._writer.wait_closed()
            except Exception:
                pass

    async def reconnect(self):
        await self.disconnect()
        await self.connect()

    def _send(self, msg):
        if not self._writer or self._writer.is_closing():
            return
        data = json.dumps(msg).encode() + b"\n"
        try:
            same_loop = asyncio.get_running_loop() is self._loop
        except RuntimeError:                              # called from a plain thread
            same_loop = False
        if same_loop:
            self._writer.write(data)
        else:
            self._loop.call_soon_threadsafe(self._writer.write, data)

    async def _read_loop(self):
        ps = self.datachannel.pub_sub
        try:
            while True:
                line = await self._reader.readline()
                if not line:
                    break
                msg = json.loads(line)
                kind = msg.get("type")
                if kind == "video":
                    jpeg = await self._reader.readexactly(int(msg["len"]))
                    if self.video._track is not None:
                        self.video._track._put(_VideoFrame(jpeg))
                elif kind == "msg":
                    ps._deliver(msg)
                elif kind == "resp":
                    ps._response(msg)
        except (asyncio.CancelledError, ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            if self.isConnected:
                print("[twin shim] connection to the twin closed", file=sys.stderr)
            self.isConnected = False
