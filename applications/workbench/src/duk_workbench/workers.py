"""Thread ownership and cooperative cancellation for workbench jobs."""

from queue import Empty, Queue
from threading import Event, Lock
from time import monotonic, sleep

from PySide6.QtCore import QObject, Qt, QThread, Signal

from duk_core.experiments.runner import RunCancelled
from duk_core.simulation.session import SimulationSession

_SIMULATION_SLICE = 0.008
_GUI_HANDOFF = 0.008


class Task(QThread):
    result = Signal(object)
    error = Signal(str)
    stopped = Signal()

    def __init__(self, work):
        super().__init__()
        self.work = work
        self.cancellation = Event()

    def cancel(self):
        self.cancellation.set()

    def run(self):
        try:
            result = self.work(self.cancellation)
            if self.cancellation.is_set():
                self.stopped.emit()
            else:
                self.result.emit(result)
        except RunCancelled:
            self.stopped.emit()
        except Exception as exc:
            self.error.emit(str(exc))


class RunThread(QThread):
    result = Signal(object)
    error = Signal(str)
    schedule_error = Signal(str)
    schedule_accepted = Signal(object)

    def __init__(self, spec, *, prepare, interactive):
        super().__init__()
        self.spec, self.interactive = spec, interactive
        self.session = SimulationSession(prepare=prepare)
        self.commands = Queue()
        self._snapshot_lock = Lock()
        self._snapshot = None

    def publish(self):
        snapshot = self.session.snapshot()
        with self._snapshot_lock:
            self._snapshot = snapshot

    def take_snapshot(self):
        with self._snapshot_lock:
            snapshot, self._snapshot = self._snapshot, None
        return snapshot

    def submit(self, action, *args):
        self.commands.put((action, args))

    def cancel(self):
        self.session.cancel()
        self.submit("cancel")

    def run(self):
        session = self.session
        try:
            session.start(self.spec)
            moving, target, published = not self.interactive, None, 0.0
            if not moving:
                session.pause()
            self.publish()
            slice_deadline = monotonic() + _SIMULATION_SLICE
            while session.status in ("running", "paused"):
                if monotonic() >= slice_deadline:
                    # Small NumPy operations can keep the GIL across many ticks.
                    # Give Qt's Python callbacks time to run between ticks.
                    sleep(_GUI_HANDOFF)
                    slice_deadline = monotonic() + _SIMULATION_SLICE
                try:
                    action, args = self.commands.get(block=not moving)
                except Empty:
                    action, args = None, ()
                if action == "cancel":
                    break
                if action == "schedule":
                    try:
                        session.add_schedule(*args)
                        self.schedule_accepted.emit(args)
                    except (RuntimeError, ValueError) as exc:
                        self.schedule_error.emit(str(exc))
                    continue
                if action in ("pause", "step", "until", "resume"):
                    moving = action in ("until", "resume")
                    target = args[0] if action == "until" else None
                    if action == "step":
                        session.step()
                    if target is not None and session.time >= target:
                        moving = False
                    if moving:
                        published = 0.0
                    else:
                        if session.status == "running":
                            session.pause()
                        self.publish()
                if moving and session.status in ("running", "paused"):
                    session.step()
                    if (
                        target is not None
                        and session.time >= target
                        and session.status == "running"
                    ):
                        session.pause()
                        moving = False
                    if not moving or monotonic() - published >= 0.10:
                        self.publish()
                        published = monotonic()
            bundle = session.finish()
            self.result.emit(bundle)
        except Exception as exc:
            self.error.emit(str(exc))


class TaskHub(QObject):
    """Own all worker lifetimes through window shutdown."""

    drained = Signal()

    def __init__(self, parent):
        super().__init__(parent)
        self.active = set()
        self.closing = False

    def start(self, worker):
        self.active.add(worker)
        worker.finished.connect(self.retire)
        worker.start()
        return worker

    def retire(self):
        worker = self.sender()
        self.active.discard(worker)
        worker.deleteLater()
        if self.closing and not self.active:
            self.drained.emit()

    def task(self, work, *, result, error, stopped=None):
        worker = Task(work)

        def deliver(callback):
            def receive(*args):
                if not self.closing:
                    callback(*args)

            return receive

        connection = Qt.ConnectionType.QueuedConnection
        worker.result.connect(deliver(result), connection)
        worker.error.connect(deliver(error), connection)
        if stopped is not None:
            worker.stopped.connect(deliver(stopped), connection)
        return self.start(worker)

    def shutdown(self):
        self.closing = True
        for worker in tuple(self.active):
            worker.cancel()
