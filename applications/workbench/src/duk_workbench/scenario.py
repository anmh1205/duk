"""Form and event editor driven by the core schema's field descriptions."""

import json
import re
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QFileDialog,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from duk_core.experiments.runner import RunCancelled
from duk_core.experiments.schema import (
    ExperimentSpec,
    ScenarioSpec,
    form_schema,
    read_spec_json,
    thaw,
)

from .i18n import literal, number, tr
from .widgets import buttons, diff, json_text

MISSING = object()
CHECKED = Qt.CheckState.Checked
UNCHECKED = Qt.CheckState.Unchecked
GROUPS = {
    "model": {"model", "formulation", "parameter_path", "geometry_path"},
    "terrain": {"terrain"},
    "initial_state": {"initial_state", "initial_command", "seed"},
    "contact": {"contact", "friction", "baumgarte"},
    "integrator": {"integrator", "control_period"},
    "controller": {"controller"},
    "estimator": {"estimator"},
    "sensors": {"sensors"},
    "stop_conditions": {"stop_conditions", "duration"},
}


def value_text(value):
    if value is MISSING:
        return ""
    if type(value) is float:
        return repr(value).replace(".", ",")
    return json.dumps(value, ensure_ascii=False)


class ScheduleTable(QWidget):
    """Edit the schedule array using the columns declared by the core schema."""

    def __init__(self, descriptor, path, entries):
        super().__init__()
        self.path = path
        self.fields = descriptor["item"]["fields"]
        self.table = QTableWidget(0, len(self.fields))
        self.table.setHorizontalHeaderLabels([tr(field) for field in self.fields])
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMinimumHeight(135)
        self.empty = entries is MISSING
        self.invalid = (
            entries
            if entries is not MISSING and not isinstance(entries, list)
            else MISSING
        )
        self.original = {}
        layout = QVBoxLayout(self)
        layout.addLayout(buttons(("add", self.add), ("remove", self.remove)))
        layout.addWidget(self.table)
        for entry in entries if isinstance(entries, list) else ():
            self.add(entry)
        self.empty = entries is MISSING

    def add(self, entry=MISSING):
        self.empty = False
        row = self.table.rowCount()
        self.table.insertRow(row)
        data = entry if isinstance(entry, dict) else {}
        if entry is not MISSING and not isinstance(entry, dict):
            self.original[row] = entry
        for column, (field, descriptor) in enumerate(self.fields.items()):
            value = data.get(field, MISSING)
            if descriptor["kind"] == "enum":
                widget = QComboBox()
                widget.addItem("—", MISSING)
                for choice in descriptor["choices"]:
                    widget.addItem(choice, choice)
                if value is not MISSING and widget.findData(value) == -1:
                    widget.addItem(str(value), value)
                widget.setCurrentIndex(widget.findData(value))
                self.table.setCellWidget(row, column, widget)
            else:
                self.table.setItem(row, column, QTableWidgetItem(value_text(value)))
        self.table.resizeColumnsToContents()
        self.table.setCurrentCell(row, 0)

    def remove(self):
        row = self.table.currentRow()
        if row >= 0:
            self.table.removeRow(row)
            self.original = {
                index - (index > row): entry
                for index, entry in self.original.items()
                if index != row
            }

    def data(self):
        if self.empty:
            return MISSING
        if self.invalid is not MISSING and self.table.rowCount() == 0:
            return self.invalid
        entries = []
        for row in range(self.table.rowCount()):
            if row in self.original:
                entries.append(self.original[row])
                continue
            entry = {}
            for column, field in enumerate(self.fields):
                widget = self.table.cellWidget(row, column)
                if widget is not None:
                    value = widget.currentData()
                else:
                    text = self.table.item(row, column).text()
                    try:
                        value = literal(text) if text.strip() else MISSING
                    except ValueError as exc:
                        raise ValueError(
                            f"{self.path}[{row}].{field}: {tr('invalid_value')}"
                        ) from exc
                if value is not MISSING:
                    entry[field] = value
            entries.append(entry)
        return entries

    def focus_error(self, path):
        match = re.match(r"\[(\d+)\](?:\.([^.]+))?", path.removeprefix(self.path))
        if match:
            row = int(match[1])
            key = match[2]
            column = list(self.fields).index(key) if key in self.fields else 0
            if row >= self.table.rowCount():
                return
            self.table.setCurrentCell(row, column)
            self.table.setFocus()
            widget = self.table.cellWidget(row, column)
            if widget is not None:
                widget.setFocus()


class FormNode:
    def __init__(self, form, parent, path, descriptor, value=MISSING, *, name=None):
        self.form, self.path, self.descriptor = form, path, descriptor
        self.kind = descriptor["kind"]
        self.item = QTreeWidgetItem(parent, [tr(name if name is not None else path)])
        self.item.setToolTip(0, path)
        self.form.nodes[path] = self
        self.children = {}
        self.editor = None
        self.group = None
        self.unrecognized = {}
        if not descriptor.get("required", True):
            self.item.setCheckState(0, CHECKED if value is not MISSING else UNCHECKED)
        if self.kind == "object":
            self.fill(descriptor["fields"], value)
        elif self.kind == "choice":
            self.make_choice(descriptor["key"], descriptor["choices"], value)
        elif self.kind == "array" and (
            descriptor["item"]["kind"] in ("object", "choice")
            or descriptor["item"].get("item", {}).get("kind") in ("object", "choice")
        ):
            for entry in value if isinstance(value, list) else []:
                self.append(entry)
        elif self.kind == "enum":
            self.make_enum(descriptor["choices"], value)
        else:
            self.editor = QLineEdit(
                value
                if self.kind == "text" and isinstance(value, str)
                else value_text(value)
            )
            self.editor.setToolTip(tr("literal_hint") if self.kind != "text" else path)
            self.editor.textEdited.connect(self.include)
            self.form.tree.setItemWidget(self.item, 1, self.editor)
        if self.kind == "array" and self.editor is None:
            self.item.setExpanded(True)

    def include(self):
        if not self.descriptor.get("required", True):
            self.item.setCheckState(0, CHECKED)

    def fill(self, fields, value):
        value = value if isinstance(value, dict) else {}
        self.unrecognized = {
            name: item
            for name, item in value.items()
            if name not in fields and name not in self.children
        }
        for name, descriptor in fields.items():
            self.children[name] = FormNode(
                self.form,
                self.item,
                f"{self.path}.{name}",
                descriptor,
                value.get(name, MISSING),
                name=name,
            )

    def make_enum(self, choices, value):
        combo = QComboBox()
        if len(choices) > 1 or not self.descriptor.get("required", True):
            combo.addItem("—", MISSING)
        for choice in choices:
            combo.addItem(tr(str(choice)), choice)
        if value is not MISSING and combo.findData(value) < 0:
            combo.addItem(str(value), value)
        if value is not MISSING:
            combo.setCurrentIndex(combo.findData(value))
        combo.activated.connect(self.include)
        self.editor = combo
        self.form.tree.setItemWidget(self.item, 1, combo)

    def make_choice(self, key, choices, value):
        value = value if isinstance(value, dict) else {}
        selector = FormNode(
            self.form,
            self.item,
            f"{self.path}.{key}",
            {"kind": "enum", "choices": tuple(choices)},
            value.get(key, MISSING),
            name=key,
        )
        drafts = {}

        def change():
            if self.children:
                try:
                    previous = self.value()
                except ValueError:
                    previous = {}
                if self.group is not None:
                    drafts[self.group] = previous
                for child in tuple(self.children.values()):
                    if child is not selector:
                        child.detach()
            selected = selector.value()
            self.children = {key: selector}
            self.unrecognized = {}
            if isinstance(selected, str) and selected in choices:
                choice_data = drafts.get(
                    selected, value if value.get(key) == selected else {}
                )
                self.fill(choices[selected]["fields"], choice_data)
                self.group = selected
            else:
                self.group = None
            self.item.setExpanded(True)

        change()
        selector.editor.currentIndexChanged.connect(change)

    def detach(self):
        for child in tuple(self.children.values()):
            child.detach()
        self.form.nodes.pop(self.path, None)
        self.item.parent().removeChild(self.item)

    def append(self, value=MISSING):
        index = len(self.children)
        self.children[index] = FormNode(
            self.form,
            self.item,
            f"{self.path}[{index}]",
            self.descriptor["item"],
            value,
            name=str(index + 1),
        )
        self.include()
        self.item.setExpanded(True)

    def remove(self, selected):
        entries = [
            child.value() for child in self.children.values() if child is not selected
        ]
        for child in tuple(self.children.values()):
            child.detach()
        self.children.clear()
        for entry in entries:
            self.append(entry)

    def value(self):
        if (
            not self.descriptor.get("required", True)
            and self.item.checkState(0) != CHECKED
        ):
            return MISSING
        if isinstance(self.editor, QComboBox):
            return self.editor.currentData()
        if isinstance(self.editor, QLineEdit):
            text = self.editor.text()
            if not text.strip():
                return MISSING
            if self.kind == "text":
                return text
            try:
                return literal(text)
            except ValueError as exc:
                raise ValueError(f"{self.path}: {tr('invalid_value')}") from exc
        if self.kind == "array":
            return [child.value() for child in self.children.values()]
        return {
            **self.unrecognized,
            **{
                key: value
                for key, child in self.children.items()
                if (value := child.value()) is not MISSING
            },
        }


class SchemaForm(QWidget):
    def __init__(self, data=None, *, kind="scenario"):
        super().__init__()
        self.tree = QTreeWidget()
        self.tree.setHeaderLabels([tr("field"), tr("value"), tr("error")])
        self.tree.setColumnWidth(0, 275)
        self.tree.setColumnWidth(1, 260)
        layout = QVBoxLayout(self)
        layout.addLayout(buttons(("add", self.add), ("remove", self.remove)))
        layout.addWidget(self.tree)
        self.schedule_layout = QVBoxLayout()
        layout.addLayout(self.schedule_layout)
        self.set_data(data or {}, kind)

    def set_data(self, data, kind):
        self.tree.clear()
        while self.schedule_layout.count():
            self.schedule_layout.takeAt(0).widget().deleteLater()
        self.kind = kind
        self.nodes = {}
        spec = form_schema(kind)
        self.root = FormNode(
            self,
            self.tree.invisibleRootItem(),
            kind,
            {"kind": "object", "fields": {}},
            name=kind,
        )
        if kind == "scenario":
            self.group_scenario(self.root, spec, data)
            schedule_path, scenario_schema, scenario_data = kind, spec, data
        else:
            fields = dict(spec["fields"])
            baseline = fields.pop("baseline")
            self.root.fill(fields, data)
            node = FormNode(
                self,
                self.root.item,
                "experiment.baseline",
                {"kind": "object", "fields": {}},
                name="baseline",
            )
            self.root.children["baseline"] = node
            scenario_schema, scenario_data = baseline, data.get("baseline", {})
            schedule_path = "experiment.baseline"
            self.group_scenario(node, baseline, scenario_data)
            self.root.unrecognized.pop("baseline", None)
            node.item.setExpanded(True)
        self.root.item.setExpanded(True)
        self.schedule_layout.addWidget(QLabel(tr("schedule")))
        self.schedule = ScheduleTable(
            scenario_schema["fields"]["schedule"],
            f"{schedule_path}.schedule",
            scenario_data.get("schedule", MISSING)
            if isinstance(scenario_data, dict)
            else MISSING,
        )
        self.schedule_layout.addWidget(self.schedule)

    def group_scenario(self, node, spec, data):
        data = data if isinstance(data, dict) else {}
        fields = {
            key: field for key, field in spec["fields"].items() if key != "schedule"
        }
        remaining = set(fields)
        for name, names in GROUPS.items():
            group = QTreeWidgetItem(node.item, [tr(name)])
            for field, descriptor in fields.items():
                if field in names:
                    node.children[field] = FormNode(
                        self,
                        group,
                        f"{node.path}.{field}",
                        descriptor,
                        data.get(field, MISSING),
                        name=field,
                    )
                    remaining.remove(field)
        node.fill({key: val for key, val in fields.items() if key in remaining}, data)
        node.unrecognized.pop("schedule", None)

    def selected(self):
        item = self.tree.currentItem()
        return next((node for node in self.nodes.values() if node.item is item), None)

    def add(self):
        node = self.selected()
        if node is not None and node.kind == "array" and node.editor is None:
            node.append()
            self.tree.setCurrentItem(next(reversed(node.children.values())).item)

    def remove(self):
        node = self.selected()
        parent_path = re.sub(r"\[\d+\]$", "", node.path) if node is not None else ""
        parent = self.nodes.get(parent_path)
        if parent is not None and parent is not node and parent.kind == "array":
            try:
                parent.remove(node)
            except ValueError as exc:
                self.route_error(str(exc))

    def data(self):
        data = self.root.value()
        entries = self.schedule.data()
        if entries is not MISSING:
            scenario = data["baseline"] if self.kind == "experiment" else data
            scenario["schedule"] = entries
        return data

    def route_error(self, message):
        for node in self.nodes.values():
            node.item.setText(2, "")
            node.item.setToolTip(2, "")
        self.schedule.setToolTip("")
        if not message:
            return None
        path = message.split(":", 1)[0]
        if path == self.schedule.path or path.startswith(self.schedule.path + "["):
            self.schedule.focus_error(path)
            self.schedule.setToolTip(message)
            return path
        while path:
            if path in self.nodes:
                node = self.nodes[path]
                node.item.setText(2, message)
                node.item.setToolTip(2, message)
                item = node.item
                while item.parent() is not None:
                    item = item.parent()
                    item.setExpanded(True)
                self.tree.setCurrentItem(node.item)
                if node.editor is not None:
                    node.editor.setFocus()
                return node.path
            path = (
                re.sub(r"(?:\.[^.\[]+|\[\d+\])$", "", path)
                if "." in path or "[" in path
                else ""
            )
        return None


def resolved_dict(spec):
    if isinstance(spec, ScenarioSpec):
        return spec.to_dict()
    data = thaw(spec.data)
    data["baseline"] = spec.baseline.to_dict()
    path_fields = {"geometry_path", "parameter_path"}

    def absolute(value):
        return str((spec.base_dir / value).resolve())

    for variant in data.get("variants", ()):
        overrides = variant["overrides"]
        for key in overrides.keys() & path_fields:
            overrides[key] = absolute(overrides[key])
    for sweep in data.get("sweeps", ()):
        if sweep["path"] in path_fields:
            sweep["values"] = [absolute(value) for value in sweep["values"]]
    return data


class ScenarioEditor(QWidget):
    def __init__(self, root, hub):
        super().__init__()
        self.root = Path(root)
        self.hub = hub
        self.base_dir = self.root
        self.template_data = None
        self.revision = 0
        self.form = SchemaForm()
        self.templates = QComboBox()
        self.templates.addItem(tr("template"), None)
        benchmark_dir = self.root / "research" / "benchmarks"
        for path in sorted(benchmark_dir.rglob("*.json")):
            self.templates.addItem(str(path.relative_to(benchmark_dir)), path)
        self.templates.activated.connect(
            lambda: self.open_path(self.templates.currentData(), template=True)
        )
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.preview, self.difference = QPlainTextEdit(), QPlainTextEdit()
        tabs = QTabWidget()
        for key, edit in (
            ("resolved", self.preview),
            ("template_diff", self.difference),
        ):
            edit.setReadOnly(True)
            tabs.addTab(edit, tr(key))
        split = QSplitter()
        split.addWidget(self.form)
        split.addWidget(tabs)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        layout = QVBoxLayout(self)
        layout.addWidget(self.templates)
        layout.addLayout(
            buttons(
                ("new_scenario", lambda: self.blank("scenario")),
                ("new_experiment", lambda: self.blank("experiment")),
                ("open_json", self.open_dialog),
                ("save_json", self.save),
                ("validate", self.validate),
            )
        )
        layout.addWidget(split)
        layout.addWidget(self.status)

    def blank(self, kind):
        self.revision += 1
        self.base_dir = self.root
        self.template_data = None
        self.templates.setCurrentIndex(0)
        self.form.set_data({}, kind)
        self.form.setEnabled(True)
        self.preview.clear()
        self.difference.clear()
        self.status.clear()

    def open_dialog(self):
        path, _ = QFileDialog.getOpenFileName(
            self, tr("open_json"), str(self.root), tr("json_filter")
        )
        if path:
            self.open_path(Path(path))

    def open_path(self, path, *, template=False):
        if path is None:
            return
        self.revision += 1
        revision = self.revision
        self.status.setText(tr("running"))
        self.form.setEnabled(False)

        def read(_):
            data = read_spec_json(path)
            if not isinstance(data, dict):
                raise ValueError(tr("invalid_value"))
            return data

        def receive(data):
            if revision != self.revision:
                return
            kind = (
                "experiment"
                if "baseline" in data or "research_question" in data
                else "scenario"
            )
            self.base_dir = path.parent
            self.form.set_data(data, kind)
            self.form.setEnabled(True)
            self.template_data = None
            self.preview.clear()
            self.difference.clear()
            if not template:
                self.templates.setCurrentIndex(0)
            self.validate_data(data, template=template)

        def show_read_error(error):
            if revision == self.revision:
                self.form.setEnabled(True)
                self.show_error(error, revision)

        self.hub.task(read, result=receive, error=show_read_error)

    def validate(self, callback=None):
        if not self.form.isEnabled():
            return
        try:
            data = self.form.data()
        except ValueError as exc:
            self.revision += 1
            self.show_error(str(exc), self.revision)
            return
        self.validate_data(data, callback=callback)

    def validate_data(self, data, *, template=False, callback=None):
        self.revision += 1
        revision = self.revision
        base_dir, template_data = self.base_dir, self.template_data
        constructor = ExperimentSpec if self.form.kind == "experiment" else ScenarioSpec
        self.status.setText(tr("running"))

        def resolve(cancellation):
            def check_cancelled():
                if cancellation.is_set():
                    raise RunCancelled

            options = (
                {"check_cancelled": check_cancelled}
                if constructor is ExperimentSpec
                else {}
            )
            check_cancelled()
            spec = constructor.from_dict(data, base_dir=base_dir, **options)
            check_cancelled()
            resolved = resolved_dict(spec)
            difference = (
                diff(template_data, resolved, tr("template"), tr("resolved"))
                if template_data is not None
                else ""
            )
            return spec, resolved, json_text(resolved), difference

        def receive(result):
            spec, resolved, preview, difference = result
            if revision == self.revision:
                if template:
                    self.template_data = resolved
                self.form.route_error("")
                self.preview.setPlainText(preview)
                self.difference.setPlainText(difference)
                self.status.setText(tr("valid"))
            if callback is not None:
                callback(spec)

        self.hub.task(
            resolve,
            result=receive,
            error=lambda error: self.show_error(error, revision),
        )

    def show_error(self, message, revision):
        if revision == self.revision:
            self.form.route_error(message)
            self.status.setText(message)

    def save(self):
        self.validate(self.save_spec)

    def save_spec(self, spec):
        path, _ = QFileDialog.getSaveFileName(
            self, tr("save_json"), str(self.root), tr("json_filter")
        )
        if path:

            def write(_):
                Path(path).write_text(
                    json_text(resolved_dict(spec)) + "\n", encoding="utf-8"
                )

            self.hub.task(
                write,
                result=lambda _: self.status.setText(tr("saved", path=path)),
                error=self.status.setText,
            )


class ScheduleEdit(QWidget):
    """One schedule row for a paused session, with field names from the schema."""

    def __init__(self, submit):
        super().__init__()
        self.submit = submit
        self.time, self.value = QLineEdit(), QLineEdit()
        self.field = QComboBox()
        self.time.setPlaceholderText(tr("requested"))
        self.value.setPlaceholderText(tr("value"))
        self.value.setToolTip(tr("literal_hint"))
        for field in form_schema("scenario")["fields"]["schedule"]["item"]["fields"][
            "field"
        ]["choices"]:
            self.field.addItem(field)
        layout = QVBoxLayout(self)
        row = buttons(("edit_schedule", self.apply))
        row.insertWidget(0, self.time)
        row.insertWidget(1, self.field)
        row.insertWidget(2, self.value)
        layout.addLayout(row)
        self.status = QLabel()
        layout.addWidget(self.status)

    def apply(self):
        try:
            self.submit(
                float(literal(self.time.text())),
                self.field.currentText(),
                literal(self.value.text()),
            )
            self.status.clear()
        except (TypeError, ValueError) as exc:
            self.status.setText(str(exc))

    def suggest_time(self, time):
        if not self.time.isModified() or not self.time.text():
            self.time.setText(number(time))
