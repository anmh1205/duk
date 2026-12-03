"""Vietnamese labels and display formatting. Exports use core JSON or CSV."""

import json
import re
from collections.abc import Mapping
from dataclasses import dataclass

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


TEXT.update(
    {
        "pick_template": "Bắt đầu bằng cách chọn một mẫu kiểm chứng",
        "select_template": "Chọn mẫu…",
        "editor_required": "Chọn mẫu hoặc mở cấu hình trong trang Thí nghiệm để bắt đầu.",
        "go_editor": "Mở trang Thí nghiệm",
        "go_field": "Đến trường cần sửa",
        "stale_preview": "Bản xem trước đã cũ. Kiểm tra lại sau khi sửa cấu hình.",
        "validating": "Đang kiểm tra cấu hình…",
        "loading_config": "Đang mở cấu hình…",
        "parameter_status": "Nguồn tham số",
        "synthetic_research_only": "Tổng hợp, chỉ dùng cho nghiên cứu",
        "identified": "Đã nhận dạng",
        "measured": "Đã đo",
        "cad": "Từ CAD",
        "contact_infeasible": "Tiếp xúc cứng không khả thi",
        "contact_at": "{status} tại {time} s",
        "contact_feasibility": "Tính khả thi của tiếp xúc",
        "feasible": "Khả thi",
        "normal_margin": "Biên lực pháp tuyến (N)",
        "friction_margin": "Biên ma sát (N)",
        "constraint_rank": "Hạng ràng buộc",
        "constraint_rows": "Số hàng ràng buộc",
        "system_rank": "Hạng hệ phương trình",
        "dynamics_residual": "Phần dư động lực học",
        "constraint_residual": "Phần dư ràng buộc",
        "live_bundle": "Có thể lưu và kiểm tra mẫu khi lượt đang hiển thị kết thúc.",
        "move_up": "Chuyển lên",
        "move_down": "Chuyển xuống",
        "pending_edit": "Chờ áp dụng",
        "applied_edit": "Đã áp dụng tại {time} s",
        "unapplied_edit": "Phiên đã kết thúc trước khi áp dụng thay đổi.",
        "closing": "Đang hủy các tác vụ và đóng cửa sổ…",
        "operation_error": "Tác vụ gặp lỗi. Kiểm tra cấu hình và tệp đầu vào.",
        "load_error": "Không thể mở tệp hoặc thư mục kết quả. Kiểm tra nội dung và quyền đọc.",
        "save_error": "Không thể ghi kết quả. Kiểm tra thư mục và quyền ghi.",
        "wrong_bundle_version": "Phiên bản gói kết quả không được hỗ trợ.",
        "invalid_spec": "Cấu hình chưa hợp lệ. Kiểm tra các trường và tệp đầu vào.",
        "invalid_field": "{field} · {error}",
        "unknown_field": "Trường không được hỗ trợ.",
        "required_field": "Cần nhập trường này.",
        "expected_object": "Nhập một đối tượng JSON.",
        "expected_choices": "Chọn một giá trị được hỗ trợ.",
        "expected_real": "Nhập một số hữu hạn.",
        "expected_positive": "Nhập một số hữu hạn lớn hơn 0.",
        "expected_number_min": "Nhập số hữu hạn từ {minimum} trở lên.",
        "expected_integer_min": "Nhập số nguyên từ {minimum} trở lên.",
        "expected_text": "Nhập văn bản khác rỗng.",
        "expected_array": "Kiểm tra số phần tử trong mảng JSON.",
        "expected_increasing": "Nhập các giá trị tăng dần.",
        "expected_fraction": "Nhập số từ 0 đến 1.",
        "expected_quaternion": "Nhập quaternion đơn vị theo thứ tự xyzw.",
        "expected_bounds": "Nhập ít nhất một cận, với cận dưới không vượt cận trên.",
        "expected_safe_name": "Nhập tên duy nhất, chỉ dùng chữ ASCII, số, gạch ngang hoặc gạch dưới.",
        "duplicate_entries": "Xóa các mục trùng lặp.",
        "duplicate_json": "Tệp JSON có trường bị lặp.",
        "no_eligible_tick": "Không còn nhịp điều khiển phù hợp trước khi kết thúc.",
        "unavailable_field": "Thành phần đã chọn không hỗ trợ thay đổi này.",
        "wrong_schedule_state": "Tạm dừng phiên trước khi sửa lịch.",
        "input_file_error": "Kiểm tra đường dẫn và nội dung tệp đầu vào.",
        "duration_division": "Các bước tích phân phải chia hết thời lượng.",
        "control_period_division": "Các bước tích phân phải chia hết chu kỳ điều khiển.",
        "stance_flat": "Tư thế đứng yêu cầu địa hình phẳng.",
        "preload_compliant": "Tải trước yêu cầu tiếp xúc mềm.",
        "needs_synthetic_sensors": "Bộ ước lượng yêu cầu gói cảm biến tổng hợp.",
        "needs_reduced": "Điều khiển phản hồi yêu cầu trạng thái rút gọn.",
        "needs_observer": "Điều khiển phản hồi cần bộ ước lượng hoặc trạng thái thực.",
        "balance_flat": "Điều khiển cân bằng LQR yêu cầu địa hình phẳng.",
        "schema_version": "Phiên bản lược đồ",
        "formulation": "Dạng mô hình",
        "parameter_path": "Tệp tham số",
        "geometry_path": "Tệp hình học",
        "seed": "Hạt giống",
        "seeds": "Các hạt giống",
        "name": "Tên",
        "kind": "Loại",
        "initial_command": "Lệnh ban đầu",
        "control_period": "Chu kỳ điều khiển (s)",
        "duration": "Thời lượng (s)",
        "friction": "Hệ số ma sát",
        "baumgarte": "Ổn định Baumgarte",
        "z0": "Độ cao mặt phẳng (m)",
        "x_s": "Vị trí bậc (m)",
        "z_left": "Độ cao bên trái (m)",
        "z_right": "Độ cao bên phải (m)",
        "hip_angle": "Góc hông (rad)",
        "height_offset": "Độ lệch độ cao (m)",
        "preload": "Tải trước",
        "velocity": "Vận tốc",
        "q": "Tọa độ suy rộng",
        "v": "Vận tốc suy rộng",
        "τ": "Mô-men",
        "tau": "Mô-men lệnh",
        "active_set": "Chế độ tiếp xúc từng bánh",
        "tolerance": "Dung sai",
        "stiffness": "Độ cứng",
        "damping": "Giảm chấn",
        "slip_scale": "Thang vận tốc trượt",
        "normal_law": "Luật lực pháp tuyến",
        "exponent": "Số mũ",
        "substeps": "Số bước con",
        "rtol": "Dung sai tương đối",
        "atol": "Dung sai tuyệt đối",
        "max_step": "Bước lớn nhất (s)",
        "settings": "Thiết lập",
        "torque": "Mô-men",
        "hip_reference": "Góc hông tham chiếu",
        "hip_kp": "Hệ số P của hông",
        "hip_kd": "Hệ số D của hông",
        "torque_limits": "Giới hạn mô-men",
        "state_scales": "Thang trạng thái",
        "effort_scale": "Thang tác động",
        "target_speed": "Tốc độ mục tiêu",
        "hold_position": "Giữ vị trí",
        "schedule_angles": "Các góc điều chỉnh",
        "limits": "Giới hạn",
        "hip_position": "Vị trí hông",
        "hip_speed": "Tốc độ hông",
        "lookahead": "Thời gian dự báo",
        "minimum_normal": "Lực pháp tuyến tối thiểu",
        "facets": "Số mặt nón ma sát",
        "gap_gain": "Hệ số khe hở",
        "normal_speed_gain": "Hệ số vận tốc pháp tuyến",
        "levels": "Các mức ưu tiên",
        "reference": "Tham chiếu",
        "kp": "Hệ số P",
        "kd": "Hệ số D",
        "reference_rate": "Tốc độ tham chiếu",
        "feedforward": "Bù truyền thẳng",
        "weight": "Trọng số",
        "hard": "Ràng buộc cứng",
        "solver": "Bộ giải",
        "lock_tolerance": "Dung sai khóa mức ưu tiên",
        "max_iterations": "Số vòng lặp tối đa",
        "hierarchical": "Phân cấp",
        "primary": "Bộ điều khiển chính",
        "fallback": "Bộ điều khiển dự phòng",
        "fallback_after": "Số nhịp trước khi dự phòng",
        "recover_after": "Số nhịp trước khi khôi phục",
        "pitch": "Góc chúi",
        "roll": "Góc lăn",
        "height": "Độ cao",
        "yaw_rate": "Tốc độ quay hướng",
        "forward_velocity": "Vận tốc tiến",
        "hip_posture": "Tư thế hông",
        "hip_symmetry": "Đối xứng hông",
        "regularization": "Chính quy hóa",
        "initial_orientation": "Hướng ban đầu",
        "initial_velocity": "Vận tốc ban đầu",
        "initial_position": "Vị trí ban đầu",
        "use_height": "Dùng độ cao",
        "tilt_time_constant": "Hằng số thời gian góc nghiêng",
        "acceleration_gate": "Ngưỡng lọc gia tốc",
        "slip_threshold": "Ngưỡng trượt",
        "velocity_correction": "Hiệu chỉnh vận tốc",
        "initial_std": "Độ lệch chuẩn ban đầu",
        "gyro_noise": "Nhiễu con quay",
        "acceleration_noise": "Nhiễu gia tốc",
        "gyro_bias_walk": "Trôi độ lệch con quay",
        "acceleration_bias_walk": "Trôi độ lệch gia tốc",
        "wheel_noise": "Nhiễu bánh xe",
        "dropout_noise_factor": "Hệ số nhiễu khi mất dữ liệu",
        "initial_gyro_bias": "Độ lệch con quay ban đầu",
        "initial_acceleration_bias": "Độ lệch gia tốc ban đầu",
        "contact_gyro_noise": "Nhiễu con quay khi tiếp xúc",
        "imu": "Cảm biến quán tính (IMU)",
        "encoders": "Bộ mã hóa",
        "gyro_bias": "Độ lệch con quay",
        "acceleration_bias": "Độ lệch gia tốc",
        "position_noise": "Nhiễu vị trí",
        "velocity_noise": "Nhiễu vận tốc",
        "position_bias": "Độ lệch vị trí",
        "velocity_bias": "Độ lệch vận tốc",
        "contact_force_threshold": "Ngưỡng lực tiếp xúc",
        "wheel": "Bánh xe",
        "terminal": "Dừng khi xảy ra",
        "research_question": "Câu hỏi nghiên cứu",
        "metrics": "Các chỉ số",
        "acceptance": "Tiêu chí chấp nhận",
        "variants": "Các biến thể",
        "overrides": "Các giá trị thay thế",
        "sweeps": "Các dải khảo sát",
        "path": "Đường dẫn trường",
        "values": "Các giá trị",
        "refinement_steps": "Các bước tinh chỉnh",
        "metric_settings": "Thiết lập chỉ số",
        "lean_threshold": "Ngưỡng nghiêng",
        "tracking_target": "Mục tiêu bám",
        "drive_slip_threshold": "Ngưỡng trượt khi truyền động",
        "refinement_state_error": "Cách đo sai số trạng thái",
        "status": "Trạng thái",
        "min": "Cận dưới",
        "max": "Cận trên",
        "duk": "DUK",
        "reduced": "Rút gọn",
        "cut_joint": "Cắt khớp",
        "flat": "Phẳng",
        "terrain_step": "Bậc địa hình",
        "stance": "Đứng",
        "explicit": "Chỉ định trạng thái",
        "rigid": "Cứng",
        "compliant": "Mềm",
        "linear": "Tuyến tính",
        "hunt_crossley": "Hunt–Crossley",
        "inactive": "Không hoạt động",
        "rolling": "Lăn",
        "sliding": "Trượt",
        "euler": "Euler",
        "rk4": "RK4",
        "dopri45": "Dormand–Prince 5(4)",
        "constant": "Hằng số",
        "balance_lqr": "Cân bằng LQR",
        "whole_body": "Toàn thân",
        "supervisor": "Giám sát điều khiển",
        "none": "Không dùng",
        "truth": "Trạng thái thực",
        "synthetic": "Tổng hợp",
        "complementary": "Bộ lọc bổ sung",
        "ekf": "EKF",
        "touchdown": "Chạm đất",
        "endpoint": "Điểm cuối",
        "trajectory_max": "Cực đại trên quỹ đạo",
        "true": "Có",
        "false": "Không",
        "plant.friction": "Ma sát của mô hình",
        "plant.disturbance": "Ngoại lực tác động",
        "plant.contact": "Chế độ tiếp xúc",
        "controller.fail_requested": "Yêu cầu lỗi điều khiển",
        "controller.target_speed": "Tốc độ mục tiêu",
        "controller.torque": "Mô-men điều khiển",
        "sensors.imu_dropout": "Mất dữ liệu IMU",
        "sensors.encoder_dropout": "Mất dữ liệu bộ mã hóa",
        "sensors.injected_wheel_rate": "Vận tốc bánh xe được chèn",
        "wrench": "Véc-tơ lực và mô-men",
        "contact_forces": "Lực tiếp xúc",
        "gaps": "Khe hở",
        "slip_velocities": "Vận tốc trượt",
        "contact_geometry_valid": "Hình học tiếp xúc khả dụng",
        "loop_residual": "Phần dư khép vòng",
        "events": "Sự kiện",
        "control": "Báo cáo điều khiển",
        "estimate": "Báo cáo ước lượng",
        "energy_drift": "Độ trôi năng lượng",
        "penetration": "Độ xuyên lún",
        "peak_slip": "Đỉnh vận tốc trượt",
        "max_damped_mode_gain": "Hệ số khuếch đại cực đại của mode tắt dần",
        "damped_mode_gains": "Hệ số khuếch đại mode tắt dần",
        "touchdown_time": "Thời điểm chạm đất",
        "peak_lean": "Góc nghiêng cực đại",
        "peak_roll": "Góc lăn cực đại",
        "final_lean": "Góc nghiêng cuối",
        "settling_time": "Thời gian xác lập",
        "tracking_rms": "RMS sai số bám",
        "effort_rms": "RMS mô-men điều khiển",
        "effort_peak": "Mô-men điều khiển cực đại",
        "saturation_time": "Thời gian bão hòa",
        "fallback_time": "Thời gian dự phòng",
        "qp_failures": "Số lỗi giải QP",
        "priority_violation": "Vi phạm mức ưu tiên",
        "orientation_rmse": "RMSE hướng",
        "velocity_rmse": "RMSE vận tốc",
        "mean_nees": "NEES trung bình",
        "peak_nees": "NEES cực đại",
        "drive_onset_rejection_delay": "Độ trễ phát hiện trượt từ lúc truyền động",
        "drive_slip_updates": "Số cập nhật bánh trượt khi truyền động",
        "slip_rejections": "Số lần loại do trượt",
        "dropout_ticks": "Số nhịp mất dữ liệu",
        "normal_min": "Lực pháp tuyến nhỏ nhất",
        "normal_max": "Lực pháp tuyến lớn nhất",
        "tangent_peak": "Lực tiếp tuyến cực đại",
        "event_time": "Thời điểm sự kiện",
        "torso": "Thân",
        "mixed": "Đơn vị hỗn hợp",
        "C_BCO": "Điểm C trên thanh BCO",
        "C_CD": "Điểm C trên thanh CD",
        "no_samples": "Kênh này chưa có mẫu để hiển thị.",
        "auto_range": "Tự động chỉnh miền hiển thị",
        "link": "Thanh {link}",
        "side_name": "{name} · {side}",
        "lateral_left": "Trái",
        "lateral_right": "Phải",
        "drop_touchdown": "Rơi và chạm đất",
        "rolling_refinement": "Hội tụ khi lăn",
        "free_flight_conservation": "Bảo toàn khi bay tự do",
        "formulation_agreement": "Đối chiếu hai dạng mô hình",
        "slip_and_dropout": "Trượt bánh và mất dữ liệu",
        "lean_recovery_lqr_vs_wbc": "Phục hồi góc nghiêng bằng LQR và WBC",
        "whole_body_priority": "Ưu tiên điều khiển toàn thân",
        "verification_bundles": "Các gói kết quả có thể mở lại",
        "verdict": "Kết luận ca chạy",
        "not_evaluated": "Chưa đánh giá theo ngưỡng",
        "live_runs": "Các lượt đã hoàn tất",
        "none_selected": "Chưa chọn",
    }
)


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
        return tr(str(value).lower())
    if isinstance(value, (int, float)):
        return number(value)
    if isinstance(value, (list, tuple)):
        return "[" + " / ".join(display(item) for item in value) + "]"
    if isinstance(value, Mapping):
        return " / ".join(f"{tr(key)} = {display(item)}" for key, item in value.items())
    return "—" if value is None else str(value)


def literal(text):
    text = text.strip()
    if re.fullmatch(r"[+-]?\d+,\d+(?:[Ee][+-]?\d+)?", text):
        text = text.replace(",", ".")
    return json.loads(text)


def quantity_label(key):
    if key.startswith("formulation_") and key.endswith("_error"):
        return f"{tr('formulation')} · {tr('error')} · {tr(key[12:-6])}"
    if key.startswith("max_") and key.endswith("_error"):
        return f"{tr('max')} · {tr('error')} · {tr(key[4:-6])}"
    for suffix, label in (("_errors", "error"), ("_order", "order")):
        if key.endswith(suffix):
            return f"{tr(label)} · {tr(key.removesuffix(suffix))}"
    return tr(key)


def model_label(key):
    part, _, side = key.rpartition("_")
    if side not in ("L", "R"):
        return tr(key)
    name = tr("link", link=part) if part in ("AB", "BCO", "CD") else tr(part)
    return tr(
        "side_name",
        name=name,
        side=tr("lateral_left" if side == "L" else "lateral_right"),
    )


@dataclass(frozen=True)
class Diagnostic:
    summary: str
    path: str = ""

    @property
    def text(self):
        if not self.path:
            return self.summary
        field = re.sub(r"\[\d+\]", "", self.path).rsplit(".", 1)[-1]
        label = quantity_label(field)
        return tr(
            "invalid_field",
            field=label if label != field else tr("field"),
            error=self.summary,
        )


_ERROR_PREFIXES = {
    "required": "required_field",
    "unknown field": "unknown_field",
    "unknown scenario field": "unknown_field",
    "unknown model frame": "unknown_field",
    "unknown name": "expected_choices",
    "expected one of": "expected_choices",
    "expected a finite positive": "expected_positive",
    "expected a finite": "expected_real",
    "expected an array": "expected_array",
    "expected an object": "expected_object",
    "expected a nonempty object": "expected_object",
    "expected nonempty text": "expected_text",
    "expected strictly increasing": "expected_increasing",
    "expected a number between": "expected_fraction",
    "expected a unit": "expected_quaternion",
    "expected at least one ordered": "expected_bounds",
    "expected a unique filename-safe": "expected_safe_name",
    "duplicate or reserved": "duplicate_entries",
    "duplicate entries": "duplicate_entries",
    "reserved experiment": "unavailable_field",
    "expected successive halvings": "choose_steps",
    "Refinement steps must be successive": "choose_steps",
    "Supply at least three": "choose_steps",
    "refinement steps must divide duration": "duration_division",
    "refinement steps must divide the control period": "control_period_division",
    "no eligible control tick": "no_eligible_tick",
    "field unavailable": "unavailable_field",
    "Pause the session": "wrong_schedule_state",
    "stance requires": "stance_flat",
    "preload requires": "preload_compliant",
    "the estimator requires": "needs_synthetic_sensors",
    "feedback controllers require": "needs_reduced",
    "feedback requires": "needs_observer",
    "balance LQR requires": "balance_flat",
    "Run bundle input does not match": "changed_inputs",
    "Input files changed": "changed_inputs",
    "Run bundle destination already": "directory_exists",
    "Unsupported run bundle schema": "wrong_bundle_version",
}


def diagnostic(message, fallback="operation_error"):
    path, separator, reason = message.partition(": ")
    if not separator or not re.fullmatch(r"(?:scenario|experiment)(?:[.\[].*)?", path):
        path, reason = "", message
    if "duplicate JSON field " in reason:
        return Diagnostic(tr("duplicate_json"))
    if reason == tr("invalid_value"):
        return Diagnostic(reason, path)
    minimum = re.match(r"expected a finite >= (\d+) (number|integer)", reason)
    if minimum:
        return Diagnostic(tr(f"expected_{minimum[2]}_min", minimum=minimum[1]), path)
    if path.endswith(("geometry_path", "parameter_path")):
        fallback = "input_file_error"
    key = next(
        (key for prefix, key in _ERROR_PREFIXES.items() if reason.startswith(prefix)),
        fallback,
    )
    return Diagnostic(tr(key), path)


def show_diagnostic(label, message, fallback="operation_error"):
    details = diagnostic(message, fallback)
    label.setText(details.text)
    label.setToolTip(details.path)


def parameter_status(trace, bundle=None):
    return (
        bundle.provenance.get("parameter_status") if bundle is not None else None
    ) or trace.metadata.get("parameter_status")


def run_identity(run_id, trace, bundle=None):
    status = parameter_status(trace, bundle)
    return f"{tr('run_id')} {run_id} · {tr('parameter_status')} · {tr(status or 'missing')}"
