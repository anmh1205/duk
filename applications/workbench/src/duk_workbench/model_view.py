"""Inspect the same multibody model and states that produced a run bundle."""

from dataclasses import dataclass
from itertools import chain
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtGui import QGuiApplication
from PySide6.QtWidgets import (
    QFileDialog,
    QLabel,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from duk_core.experiments.bundle import RunBundle
from duk_core.multibody.algorithms import (
    forward_kinematics,
    frame_jacobian,
    frame_placement,
)
from duk_core.robot.parameters import SIDES

from .i18n import (
    display,
    model_label,
    number,
    parameter_status,
    run_identity,
    show_diagnostic,
    tr,
)
from .widgets import (
    EvidenceTree,
    buttons,
    contact_failure,
    contact_summary,
    plot_widget,
)


@dataclass(frozen=True)
class Inspection:
    bodies: dict
    frames: dict
    contacts: dict
    loop: np.ndarray | None
    mass_condition: float
    segments: np.ndarray
    feasibility: dict | None
    rejected: tuple | None


def inspect_sample(plant, bundle, index):
    model = plant.duk.model
    channels = bundle.trace.channels
    q, v, tau = (channels[key].values[index] for key in ("q", "v", "tau"))
    full_q, full_v = plant.to_full(q, v)
    fk = forward_kinematics(model, full_q, full_v)
    terms = plant.terms(q, v)
    torques = plant.duk.S @ tau
    bodies = {
        body.name: {
            "q": full_q[body.q_slice],
            "v": full_v[body.v_slice],
            "τ": torques[body.v_slice],
            "pose": (fk.world_transforms[i].p, fk.world_transforms[i].R),
        }
        for i, body in enumerate(model.bodies)
    }
    frames = {}
    for name in model.frames:
        jacobian = frame_jacobian(model, fk, name, "local_world_aligned")
        pose = frame_placement(model, fk, name)
        frames[name] = {
            "pose": (pose.p, pose.R),
            "rank": int(np.linalg.matrix_rank(jacobian)),
            "condition": float(np.linalg.cond(jacobian)),
        }
    predicted = None
    if "control" in channels:
        report = channels["control"].values[index] or {}
        predicted = report.get("primary", report).get("contact_forces")
    contacts = {
        model.bodies[wheel.body].name: {
            "gap": channels["gaps"].values[index, side],
            "slip": channels["slip_velocities"].values[index, side],
            "plant_force": channels["contact_forces"].values[index, side],
            "predicted_force": predicted[side] if predicted is not None else None,
        }
        for side, wheel in enumerate(plant.duk.wheels)
    }
    if "contact_geometry_valid" in channels:
        for side, contact in enumerate(contacts.values()):
            contact["contact_geometry_valid"] = bool(
                channels["contact_geometry_valid"].values[index, side]
            )
    segments = [
        (fk.world_transforms[body.parent].p, fk.world_transforms[index].p)
        for index, body in enumerate(model.bodies)
        if body.parent >= 0
    ]
    for loop in plant.duk.loops:
        for name in (loop.first_frame, loop.second_frame):
            segments.append(
                (
                    fk.world_transforms[model.frames[name].body].p,
                    frames[name]["pose"][0],
                )
            )
    residual = (
        channels["loop_residual"].values[index] if "loop_residual" in channels else None
    )
    return Inspection(
        bodies,
        frames,
        contacts,
        residual,
        float(np.linalg.cond(terms.mass)),
        np.array(segments),
        channels["contact_feasibility"].values[index]
        if "contact_feasibility" in channels
        else None,
        contact_failure(bundle.trace.time, channels, index),
    )


def _shown(value):
    if isinstance(value, np.ndarray):
        value = value.tolist()
    if isinstance(value, (tuple, list)):
        return "[" + " / ".join(_shown(item) for item in value) + "]"
    return display(value)


class Skeleton(QTabWidget):
    def __init__(self):
        super().__init__()
        self.gl = self.lines = None
        if QGuiApplication.platformName() not in ("offscreen", "minimal"):
            try:
                import pyqtgraph.opengl as gl

                self.gl = gl
                self.view = gl.GLViewWidget()
                self.addTab(self.view, tr("3d"))
            except (ImportError, RuntimeError):
                self.gl = None
        self.projections = []
        for name, axis in (("sagittal", "x"), ("frontal", "y")):
            plot = plot_widget()
            plot.setAspectLocked()
            plot.setLabel("bottom", axis, units="m")
            plot.setLabel("left", "z", units="m")
            self.addTab(plot, tr(name))
            self.projections.append(plot)

    def draw(self, segments):
        if self.gl is not None:
            if self.lines is not None:
                self.view.removeItem(self.lines)
            points = segments.reshape(-1, 3)
            self.lines = self.gl.GLLinePlotItem(pos=points, mode="lines", width=2)
            self.view.addItem(self.lines)
            self.view.setCameraPosition(
                pos=pg.Vector(*points.mean(axis=0)),
                distance=2 * np.ptp(points, axis=0).max(),
            )
        for axis, plot in enumerate(self.projections):
            plot.clear()
            plot.plot(
                segments[:, :, axis].ravel(),
                segments[:, :, 2].ravel(),
                connect="pairs",
                symbol="o",
                pen=pg.mkPen("#51b6c5", width=2),
            )
            plot.autoRange()


class ModelView(QWidget):
    def __init__(self, root, hub):
        super().__init__()
        self.root, self.hub = root, hub
        self.bundle, self.plant = None, None
        self.request = 0
        self.sample = QSpinBox()
        self.sample.setKeyboardTracking(False)
        self.sample.setPrefix(f"{tr('sample')} ")
        self.sample.setEnabled(False)
        self.sample.valueChanged.connect(self.select)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.identity = QLabel()
        self.identity.setWordWrap(True)
        self.identity.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.contact = QLabel()
        self.contact.setWordWrap(True)
        self.contact.hide()
        self.tree = EvidenceTree()
        self.tree.setHeaderLabels([tr("model"), tr("value")])
        self.skeleton = Skeleton()
        layout = QVBoxLayout(self)
        controls = buttons(("load_bundle", self.load))
        controls.addWidget(self.sample)
        layout.addLayout(controls)
        layout.addWidget(self.identity)
        layout.addWidget(self.status)
        layout.addWidget(self.contact)
        splitter = QSplitter()
        splitter.addWidget(self.tree)
        splitter.addWidget(self.skeleton)
        splitter.setSizes([420, 440])
        layout.addWidget(splitter, 1)

    def load(self):
        folder = QFileDialog.getExistingDirectory(
            self, tr("load_bundle"), str(self.root / "data" / "results")
        )
        if folder:
            self.hub.task(
                lambda _: RunBundle.load(Path(folder)),
                result=lambda bundle: self.open(bundle, 0, run_id=Path(folder).name),
                error=lambda error: show_diagnostic(self.status, error, "load_error"),
            )

    def open(self, bundle, index, *, run_id=None):
        self.sample.setEnabled(False)
        self.status.setText(tr("running"))
        self.request += 1
        request = self.request

        def load_state(_):
            plant = bundle.rebuild_plant()
            return plant, inspect_sample(plant, bundle, index)

        def receive(result):
            if self.request != request:
                return
            self.plant, details = result
            self.bundle = bundle
            identity = bundle.provenance.get("run_id", run_id or tr("missing"))
            self.identity.setText(run_identity(identity, bundle.trace, bundle))
            self.identity.setToolTip(parameter_status(bundle.trace, bundle) or "")
            with QSignalBlocker(self.sample):
                self.sample.setMaximum(len(bundle.trace.time) - 1)
                self.sample.setValue(index)
            self.sample.setEnabled(True)
            self.render(details, index)

        self.hub.task(
            load_state,
            result=receive,
            error=lambda error: self.show_error(error, request),
        )

    def select(self, index):
        self.request += 1
        request = self.request
        plant, bundle = self.plant, self.bundle
        self.hub.task(
            lambda _: inspect_sample(plant, bundle, index),
            result=lambda details: (
                self.render(details, index) if self.request == request else None
            ),
            error=lambda error: self.show_error(error, request),
        )

    def show_error(self, error, request):
        if self.request == request:
            show_diagnostic(self.status, error, "load_error")
            self.sample.setEnabled(self.bundle is not None)

    def render(self, details, index):
        self.tree.clear()
        self.status.setText(f"{tr('time')} · {number(self.bundle.trace.time[index])}")
        warning = contact_summary(details.rejected)
        if not warning and self.bundle.terminal_reason == "contact_infeasible":
            warning = tr("contact_infeasible")
        self.contact.setText(warning)
        self.contact.setVisible(bool(warning))
        body_name = self.plant.duk.model.bodies[0].name
        root = QTreeWidgetItem(self.tree, [model_label(body_name)])
        root.setToolTip(0, body_name)
        summary = QTreeWidgetItem(root, [tr("mass"), number(details.mass_condition)])
        summary.setToolTip(0, self.plant.formulation)
        if details.loop is not None:
            QTreeWidgetItem(root, [tr("loop"), _shown(details.loop)])
        legs = QTreeWidgetItem(root, [tr("legs")])
        side_nodes = {
            side: QTreeWidgetItem(legs, [tr(name)])
            for side, name in zip(SIDES, ("left", "right"), strict=True)
        }

        def item(parent, key, name, values):
            label = " · ".join((tr(key), model_label(name))) if name else tr(key)
            node = QTreeWidgetItem(parent, [label])
            node.setToolTip(0, name or key)
            for field, value in values.items():
                child = QTreeWidgetItem(node, [tr(field), _shown(value)])
                child.setToolTip(0, field)
                child.setToolTip(1, child.text(1))
            return node

        feasibility = details.rejected[1] if details.rejected else details.feasibility
        if feasibility:
            item(root, "contact_feasibility", "", feasibility).setExpanded(True)

        model = self.plant.duk.model
        for body in model.bodies:
            name = body.name
            parent = side_nodes.get(name.rpartition("_")[2], root)
            values = details.bodies[name]
            item(parent, "joint", name, {key: values[key] for key in ("q", "v", "τ")})
            item(parent, "body", name, {"pose": values["pose"]})
        for key, entries in (("frame", details.frames), ("ground", details.contacts)):
            for name, values in entries.items():
                item(side_nodes.get(name.rpartition("_")[2], root), key, name, values)
        for node in chain((root, legs), side_nodes.values()):
            node.setExpanded(True)
        self.skeleton.draw(details.segments)
