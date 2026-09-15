"""IPC event bus — the only channel between the "main process" (native services)
and the "renderer" (Tk UI), mirroring Electron's ipcMain/ipcRenderer split.

Direction 1 — renderer invokes main (request/response):
    bus.register("r1.enable", handler)   # service side
    result = bus.invoke("r1.enable", {}) # renderer side, synchronous

Direction 2 — main emits to renderer (async events):
    bus.emit("hand.op.done", {...})      # service side, from any thread
    bus.on("hand.op.done", callback)     # renderer side; callbacks run inside
                                         # bus.drain(), i.e. on the Tk thread
The renderer pumps bus.drain() from a root.after() timer, so all UI updates
stay on the Tk main thread while services run their own worker threads.
"""

from __future__ import annotations

import logging
import queue
import threading
from typing import Any, Callable

logger = logging.getLogger(__name__)


class IpcBus:
    """Thread-safe channel registry + outbox queue."""

    def __init__(self) -> None:
        self._handlers: dict[str, Callable[[dict], dict]] = {}
        self._listeners: dict[str, list[Callable[[dict], None]]] = {}
        self._outbox: "queue.Queue[tuple[str, dict]]" = queue.Queue()
        self._lock = threading.Lock()

    # ---- main-process side ----

    def register(self, channel: str, handler: Callable[[dict], dict]) -> None:
        with self._lock:
            self._handlers[channel] = handler

    def invoke(self, channel: str, payload: dict | None = None) -> dict:
        """Run the registered handler (renderer → main). Never raises."""
        with self._lock:
            handler = self._handlers.get(channel)
        if handler is None:
            return {"ok": False, "message": f"no handler for channel '{channel}'"}
        try:
            return handler(payload or {})
        except Exception as exc:
            logger.exception("ipc invoke '%s' failed", channel)
            return {"ok": False, "message": f"{type(exc).__name__}: {exc}"}

    def emit(self, channel: str, payload: dict | None = None) -> None:
        """Queue an event for the renderer (main → renderer, thread-safe)."""
        self._outbox.put((channel, payload or {}))

    # ---- renderer side ----

    def on(self, channel: str, fn: Callable[[dict], None]) -> None:
        with self._lock:
            self._listeners.setdefault(channel, []).append(fn)

    def drain(self, max_items: int = 200) -> int:
        """Deliver queued events to listeners. Call from the Tk main thread."""
        items: list[tuple[str, dict]] = []
        for _ in range(max_items):
            try:
                items.append(self._outbox.get_nowait())
            except queue.Empty:
                break
        if not items:
            return 0
        with self._lock:
            listeners = {k: list(v) for k, v in self._listeners.items()}
        for channel, payload in items:
            for fn in listeners.get(channel, ()):
                try:
                    fn(payload)
                except Exception:
                    logger.exception("ipc listener '%s' failed", channel)
        return len(items)
