"""Vietnamese labels and display formatting. Exports use core JSON or CSV."""

import json
import re
from collections.abc import Mapping

from PySide6.QtCore import QLocale

VI = QLocale(QLocale.Language.Vietnamese, QLocale.Country.Vietnam)

TEXT = {
    "title": "DUK · Bàn làm việc",
    "3d": "3D",
    "scenario": "Thí nghiệm",
    "run": "Chạy",
    "compare": "So sánh",
    "verification": "Kiểm chứng",
    "model_view": "Mô hình",
    "general": "Thông tin chung",
    "model": "Mô hình",
    "terrain": "Địa hình",
    "initial_state": "Trạng thái đầu",
    "contact": "Tiếp xúc",
    "integrator": "Tích phân",
    "controller": "Điều khiển",
    "estimator": "Ước lượng",
    "sensors": "Cảm biến",
    "schedule": "Lịch sự kiện",
    "stop_conditions": "Điều kiện dừng",
    "experiment": "Thiết kế thí nghiệm",
    "baseline": "Kịch bản cơ sở",
    "new_scenario": "Kịch bản mới",
    "new_experiment": "Thí nghiệm mới",
    "template": "Mẫu chuẩn",
    "open_json": "Mở JSON",
    "save_json": "Lưu JSON",
    "validate": "Kiểm tra",
    "resolved": "Cấu hình đã phân giải",
    "template_diff": "Khác biệt so với mẫu",
    "valid": "Cấu hình hợp lệ",
    "field": "Trường",
    "value": "Giá trị",
    "time": "Thời gian (s)",
    "requested": "Yêu cầu (s)",
    "effective": "Áp dụng (s)",
    "event": "Sự kiện",
    "add": "Thêm",
    "remove": "Xóa mục đã chọn",
    "batch": "Thêm lượt chạy theo lô",
    "interactive": "Thêm lượt chạy tương tác",
    "step": "Tiến một nhịp",
    "until": "Chạy đến",
    "pause": "Tạm dừng",
    "resume": "Tiếp tục",
    "cancel": "Hủy",
    "save_bundle": "Lưu gói kết quả",
    "load_bundle": "Mở thư mục kết quả",
    "channels": "Kênh dữ liệu",
    "queued": "Đang chờ",
    "running": "Đang chạy",
    "paused": "Đã tạm dừng",
    "finished": "Đã hoàn tất",
    "cancelled": "Đã hủy",
    "t_final": "Đã hết thời lượng",
    "lean": "Góc nghiêng",
    "gap_0": "Chạm đất bánh trái",
    "gap_1": "Chạm đất bánh phải",
    "failed": "Có lỗi",
    "saved": "Đã lưu {path}",
    "no_bundle": "Chọn một lượt chạy đã có kết quả.",
    "no_channel": "{run} thiếu kênh {channel}.",
    "incompatible": "Không thể chồng kênh {channel} của {run}. Đơn vị, hệ quy chiếu, cấu trúc hoặc kiểu lấy mẫu không khớp.",
    "no_event": "{run} thiếu sự kiện {event}.",
    "align_time": "Theo thời gian",
    "align_event": "Theo lần xuất hiện đầu tiên của sự kiện",
    "jump": "Đến mẫu gần nhất",
    "spec_diff": "Khác biệt cấu hình",
    "metric": "Chỉ số",
    "delta": "Δ so với lượt đầu",
    "benchmark": "Chạy ca chuẩn",
    "refinement": "Chạy nghiên cứu hội tụ",
    "steps": "Bước tích phân (s, phân cách bằng khoảng trắng)",
    "steps_axis": "Bước tích phân",
    "error": "Sai số",
    "order": "Bậc hội tụ quan sát",
    "threshold": "Ngưỡng",
    "result": "Kết quả",
    "pass": "Đạt",
    "fail": "Không đạt",
    "export": "Xuất Markdown, CSV và PNG",
    "run_id": "Mã lượt chạy",
    "provenance": "Nguồn gốc kết quả",
    "user": "Người dùng",
    "energy": "Năng lượng",
    "no_report": "Chưa có kết quả kiểm chứng.",
    "choose_steps": "Nhập ít nhất ba bước tích phân giảm một nửa liên tiếp.",
    "sample": "Mẫu",
    "body": "Vật thể",
    "joint": "Khớp",
    "frame": "Hệ quy chiếu",
    "ground": "Điểm tiếp xúc",
    "legs": "Hai chân",
    "left": "Chân trái",
    "right": "Chân phải",
    "mass": "Số điều kiện của ma trận khối lượng",
    "pose": "Tư thế trong hệ thế giới (p, R)",
    "rank": "Hạng Jacobi",
    "condition": "Số điều kiện Jacobi",
    "gap": "Khe hở (m)",
    "slip": "Vận tốc trượt (m/s)",
    "plant_force": "Lực tiếp xúc của mô hình (N)",
    "predicted_force": "Lực tiếp xúc dự đoán (N)",
    "loop": "Sai số khép vòng (m)",
    "sagittal": "Mặt phẳng dọc (x, z)",
    "frontal": "Mặt phẳng trước (y, z)",
    "changed_inputs": "Tệp đầu vào không còn khớp với mã băm trong kết quả.",
    "invalid_value": "Giá trị không hợp lệ.",
    "literal_hint": "Nhập JSON. Mảng dùng cú pháp JSON.",
    "missing": "Chưa có",
    "next_tick": "Thêm thay đổi vào phiên đang tạm dừng",
    "edit_schedule": "Thêm thay đổi",
    "directory_exists": "Chọn thư mục trống.",
    "report_summary": "Kết quả kiểm chứng DUK",
    "no_points": "Chưa có điểm hội tụ dương để hiển thị.",
    "json_filter": "Tệp JSON (*.json)",
}


def tr(key, **values):
    return TEXT[key].format(**values) if key in TEXT else key


def number(value):
    if value is None:
        return "—"
    if isinstance(value, int):
        return str(value)
    options = QLocale(VI)
    options.setNumberOptions(QLocale.NumberOption.OmitGroupSeparator)
    return options.toString(float(value), "g", 12)


def display(value):
    if isinstance(value, bool):
        return str(value).lower()
    if isinstance(value, (int, float)):
        return number(value)
    if isinstance(value, (list, tuple)):
        return "[" + " / ".join(display(item) for item in value) + "]"
    if isinstance(value, Mapping):
        return " / ".join(f"{key} = {display(item)}" for key, item in value.items())
    return "—" if value is None else str(value)


def literal(text):
    text = text.strip()
    if re.fullmatch(r"[+-]?\d+,\d+(?:[Ee][+-]?\d+)?", text):
        text = text.replace(",", ".")
    return json.loads(text)
