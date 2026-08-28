

import cv2
import cv2.aruco as aruco
import numpy as np
import pyrealsense2 as rs
import os
import datetime
import json
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

# ==================== 配置 ====================
# 注意：这里填写 ArUco 黑色编码区域的实际边长，不是整张纸或白边尺寸。
MARKER_LENGTH = 0.055  # 米
ARUCO_DICT = cv2.aruco.DICT_6X6_1000
BASE_FRAME = 'base_link'
GRIPPER_FRAME = 'left_arm7'
TARGET_MARKER_ID = None  # 如果画面里可能有多个 ArUco，建议改成固定 ID，例如 0
MIN_SAMPLE_TRANSLATION = 0.02  # 米，防止同一姿态重复采样
MIN_SAMPLE_ROTATION_DEG = 3.0  # 度，防止同一姿态重复采样
MAX_REPROJECTION_ERROR_PX = 1.5  # 像素，单帧 ArUco 位姿质量过滤
ROTATION_ERROR_WEIGHT_M = 0.50  # 米，按目标外推距离量级把姿态误差折算到综合评分

# ==================== ROS2 TF监听节点 ====================
class TFListener(Node):
    def __init__(self, source_frame=BASE_FRAME, target_frame=GRIPPER_FRAME):
        super().__init__('tf_listener_node')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.source_frame = source_frame
        self.target_frame = target_frame
        self.current_transform = None

    def get_transform(self):
        try:
            t = self.buffer.lookup_transform(self.source_frame, self.target_frame, rclpy.time.Time())
            self.current_transform = t
            return t
        except Exception:
            return None


# ==================== RealSense D435配置 ====================
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
align_to = rs.stream.color
align = rs.align(align_to)
profile = pipeline.start(config)

color_profile = profile.get_stream(rs.stream.color)
intrinsics = color_profile.as_video_stream_profile().get_intrinsics()

CAMERA_INTRINSICS = np.array([
    [intrinsics.fx, 0, intrinsics.ppx],
    [0, intrinsics.fy, intrinsics.ppy],
    [0, 0, 1]
])
DIST_COEFFS = np.array(intrinsics.coeffs)

# ==================== ArUco配置 ====================
aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
if hasattr(cv2.aruco, "DetectorParameters"):
    parameters = cv2.aruco.DetectorParameters()
else:
    parameters = cv2.aruco.DetectorParameters_create()
if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

detector = None
if hasattr(cv2.aruco, "ArucoDetector"):
    detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

# ==================== 数据存储 ====================
camera_rvecs, camera_tvecs = [], []
reprojection_errors = []
robot_rotations, robot_translations = [], []
base_gripper_poses = []

SAVE_DIR = "calibration_data"
TIMESTAMP = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
os.makedirs(SAVE_DIR, exist_ok=True)

# ==================== 辅助函数 ====================
def save_calibration_data():
    data = {
        "timestamp": TIMESTAMP,
        "camera_params": {
            "intrinsics": CAMERA_INTRINSICS.tolist(),
            "dist_coeffs": DIST_COEFFS.tolist()
        },
        "marker_params": {
            "dictionary": ARUCO_DICT,
            "marker_length": MARKER_LENGTH
        },
        "tf_frames": {
            "base_frame": BASE_FRAME,
            "gripper_frame": GRIPPER_FRAME
        },
        "calibration_mode": "eye_to_hand_static_camera",
        "robot_poses_note": "robot_poses stores gripper_T_base for OpenCV eye-to-hand input",
        "camera_poses": [
            {
                "rvec": rvec.tolist(),
                "tvec": tvec.tolist(),
                "reprojection_error_px": float(reprojection_error)
            }
            for rvec, tvec, reprojection_error in zip(
                camera_rvecs,
                camera_tvecs,
                reprojection_errors
            )
        ],
        "robot_poses": [
            {"rotation": R.tolist(), "translation": t.tolist()}
            for R, t in zip(robot_rotations, robot_translations)
        ],
        "base_to_gripper_poses": [
            {
                "rotation": T[:3, :3].tolist(),
                "translation": T[:3, 3].reshape(3, 1).tolist()
            }
            for T in base_gripper_poses
        ]
    }
    filename = os.path.join(SAVE_DIR, f"calibration_{TIMESTAMP}.json")
    with open(filename, 'w') as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    print(f"\033[92m✅ 数据已保存至：{os.path.abspath(filename)}\033[0m")


def quaternion_to_rotation_matrix(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError("TF 四元数模长接近 0，无法转换为旋转矩阵")
    w, x, y, z = q / norm
    return np.array([
        [1 - 2 * y*y - 2 * z*z, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
        [2*x*y + 2*z*w, 1 - 2*x*x - 2*z*z, 2*y*z - 2*x*w],
        [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x*x - 2*y*y]
    ])


def rotation_matrix_to_euler(R):
    sy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)
    singular = sy < 1e-6
    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0
    return np.degrees([x, y, z])


def make_transform(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t).reshape(3)
    return T


def rotation_angle_degrees(R):
    value = (np.trace(R) - 1) / 2
    value = np.clip(value, -1.0, 1.0)
    return float(np.degrees(np.arccos(value)))


def pose_delta(T_a, T_b):
    T_delta = np.linalg.inv(T_a) @ T_b
    translation_delta = np.linalg.norm(T_delta[:3, 3])
    rotation_delta = rotation_angle_degrees(T_delta[:3, :3])
    return translation_delta, rotation_delta


def marker_object_points():
    half = MARKER_LENGTH / 2
    return np.array([
        [-half, half, 0.0],
        [half, half, 0.0],
        [half, -half, 0.0],
        [-half, -half, 0.0],
    ], dtype=np.float32)


def calculate_reprojection_error(corner, rvec, tvec):
    image_points = np.asarray(corner, dtype=np.float32).reshape(-1, 2)
    projected, _ = cv2.projectPoints(
        marker_object_points(),
        rvec,
        tvec,
        CAMERA_INTRINSICS,
        DIST_COEFFS,
    )
    projected = projected.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((projected - image_points) ** 2, axis=1))))


def draw_pose_info(frame, rvec, tvec):
    cv2.drawFrameAxes(frame, CAMERA_INTRINSICS, DIST_COEFFS, rvec, tvec, 0.05, 2)
    R, _ = cv2.Rodrigues(rvec)
    euler = rotation_matrix_to_euler(R)
    pos_text = f"Position: X:{tvec[0][0]*100:.1f} Y:{tvec[0][1]*100:.1f} Z:{tvec[0][2]*100:.1f} cm"
    cv2.putText(frame, pos_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    rot_text = f"Rotation: X:{euler[0]:.1f}° Y:{euler[1]:.1f}° Z:{euler[2]:.1f}°"
    cv2.putText(frame, rot_text, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)


def detect_aruco_markers(frame):
    if detector is not None:
        return detector.detectMarkers(frame)
    return cv2.aruco.detectMarkers(frame, aruco_dict, parameters=parameters)


def select_marker(corners, ids):
    if ids is None:
        return None
    if TARGET_MARKER_ID is None:
        return 0

    matched = np.where(ids.flatten() == TARGET_MARKER_ID)[0]
    if len(matched) == 0:
        return None
    return int(matched[0])


def calculate_eye_to_hand_residual(R_base_camera, t_base_camera,
                                   robot_R, robot_t, target_R, target_t):
    T_base_camera = make_transform(R_base_camera, t_base_camera)
    gripper_target_poses = []

    for R_robot, t_robot, R_target, t_target in zip(robot_R, robot_t, target_R, target_t):
        T_gripper_base = make_transform(R_robot, t_robot)
        T_camera_target = make_transform(R_target, t_target)
        gripper_target_poses.append(T_gripper_base @ T_base_camera @ T_camera_target)

    translations = np.array([T[:3, 3] for T in gripper_target_poses])
    mean_translation = np.mean(translations, axis=0)
    translation_errors = np.linalg.norm(translations - mean_translation, axis=1)

    reference_rotation = gripper_target_poses[0][:3, :3]
    rotation_errors = np.array([
        rotation_angle_degrees(reference_rotation.T @ T[:3, :3])
        for T in gripper_target_poses
    ])

    return {
        "mean_translation_error": float(np.mean(translation_errors)),
        "max_translation_error": float(np.max(translation_errors)),
        "mean_rotation_error_deg": float(np.mean(rotation_errors)),
        "max_rotation_error_deg": float(np.max(rotation_errors)),
        "per_sample_translation_error": translation_errors.tolist(),
        "per_sample_rotation_error_deg": rotation_errors.tolist(),
        "target_in_gripper_mean": mean_translation.tolist()
    }


def save_calibration_result(method_name, R_base_camera, t_base_camera, metrics):
    T_base_camera = make_transform(R_base_camera, t_base_camera)
    data = {
        "timestamp": TIMESTAMP,
        "calibration_mode": "eye_to_hand_static_camera",
        "method": method_name,
        "extrinsic_matrix": T_base_camera.tolist(),
        "rotation_matrix": R_base_camera.tolist(),
        "translation_vector": t_base_camera.reshape(3).tolist(),
        "metrics": metrics,
        "note": "extrinsic_matrix transforms camera coordinates to robot base coordinates"
    }
    filename = os.path.join(SAVE_DIR, f"calibration_result_{TIMESTAMP}.json")
    with open(filename, 'w') as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    print(f"\033[92m✅ 标定结果已保存至：{os.path.abspath(filename)}\033[0m")

# ==================== 主程序 ====================
print("""
=========== 手眼标定程序（自动获取TF） ===========
操作指南：
1. 确保ArUco码清晰可见，机器人末端姿态稳定
2. ROS2必须在运行TF广播（base_link → right_arm7）
3. 按 [S] 自动采集相机与机器人数据
4. 采集满17组后自动标定
5. 按 [Q] 可提前退出
===============================================
""")

rclpy.init()
tf_node = TFListener()

try:
    while len(camera_rvecs) < 17:
        rclpy.spin_once(tf_node, timeout_sec=0.05)
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        if not color_frame:
            continue
        frame = np.asanyarray(color_frame.get_data())
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        rvec, tvec = None, None
        reprojection_error = None

        corners, ids, rejected = detect_aruco_markers(gray)
        marker_index = select_marker(corners, ids)
        if marker_index is not None:
            rvec, tvec, _ = aruco.estimatePoseSingleMarkers(
                [corners[marker_index]], MARKER_LENGTH, CAMERA_INTRINSICS, DIST_COEFFS
            )
            reprojection_error = calculate_reprojection_error(
                corners[marker_index],
                rvec[0],
                tvec[0],
            )
            aruco.drawDetectedMarkers(frame, [corners[marker_index]], ids[marker_index:marker_index + 1])
            draw_pose_info(frame, rvec[0], tvec[0])
            cv2.putText(
                frame,
                f"Reproj: {reprojection_error:.2f}px",
                (10, 90),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )

        progress = f"已采集: {len(camera_rvecs)}/17  [S]采集  [Q]退出"
        cv2.putText(frame, progress, (10, frame.shape[0] - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.imshow('Hand-Eye Calibration', frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('s'):
            if marker_index is None or rvec is None or tvec is None:
                print("\033[93m⚠️ 未检测到ArUco码\033[0m")
                continue
            if reprojection_error is None or reprojection_error > MAX_REPROJECTION_ERROR_PX:
                reprojection_text = "None" if reprojection_error is None else f"{reprojection_error:.2f}"
                print(
                    f"\033[93m⚠️ ArUco 重投影误差过大，已跳过 "
                    f"({reprojection_text}px > {MAX_REPROJECTION_ERROR_PX:.2f}px)\033[0m"
                )
                continue

            t = tf_node.get_transform()
            if t is None:
                print(f"\033[93m⚠️ 未接收到 TF ({BASE_FRAME} → {GRIPPER_FRAME})，请检查 TF 树！\033[0m")
                continue

            # 读取并转换 TF 数据
            tx = t.transform.translation.x
            ty = t.transform.translation.y
            tz = t.transform.translation.z
            qx = t.transform.rotation.x
            qy = t.transform.rotation.y
            qz = t.transform.rotation.z
            qw = t.transform.rotation.w  # ROS2: x,y,z,w  → 转换为 w,x,y,z

            # 修正顺序
            quat = [qw, qx, qy, qz]

            # 彩色调试输出
            print("\033[96m---------------------------------------------\033[0m")
            print(f"\033[94mTF位姿：\033[0m")
            print(f" 平移: x={tx:.4f}, y={ty:.4f}, z={tz:.4f} (m)")
            print(f" 四元数 (w,x,y,z)=({qw:.4f}, {qx:.4f}, {qy:.4f}, {qz:.4f})")
            print("\033[96m---------------------------------------------\033[0m")

            # 转换为矩阵形式
            T_base_gripper = np.eye(4)
            T_base_gripper[:3, :3] = quaternion_to_rotation_matrix(quat)
            T_base_gripper[:3, 3] = [tx, ty, tz]

            if base_gripper_poses:
                pose_deltas = [pose_delta(old_pose, T_base_gripper) for old_pose in base_gripper_poses]
                too_close_deltas = [
                    (delta_t, delta_r)
                    for delta_t, delta_r in pose_deltas
                    if delta_t < MIN_SAMPLE_TRANSLATION and delta_r < MIN_SAMPLE_ROTATION_DEG
                ]
                if too_close_deltas:
                    delta_t, delta_r = min(too_close_deltas, key=lambda item: item[0])
                    print(
                        f"\033[93m⚠️ 与已有姿态太接近，已跳过 "
                        f"(位移 {delta_t*1000:.1f} mm, 旋转 {delta_r:.2f}°)\033[0m"
                    )
                    continue

            T_gripper_base = np.linalg.inv(T_base_gripper)

            R_robot = T_gripper_base[:3, :3]
            t_robot = T_gripper_base[:3, 3].reshape(3, 1)
            camera_rvecs.append(rvec[0])
            camera_tvecs.append(tvec[0])
            reprojection_errors.append(reprojection_error)
            robot_rotations.append(R_robot)
            robot_translations.append(t_robot)
            base_gripper_poses.append(T_base_gripper)
            save_calibration_data()
            print(f"\033[92m：成功采集第 {len(camera_rvecs)} 组数据\033[0m")

        elif key == ord('q'):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
    tf_node.destroy_node()
    rclpy.shutdown()

# ==================== 标定计算 ====================
if len(camera_rvecs) >= 17:
    print("\n正在计算标定结果...")
    try:
        R_target2cam = [cv2.Rodrigues(rvec)[0] for rvec in camera_rvecs]
        t_target2cam = [tvec.reshape(3, 1) for tvec in camera_tvecs]

        methods = [
            (cv2.CALIB_HAND_EYE_TSAI, "TSAI"),
            (cv2.CALIB_HAND_EYE_PARK, "PARK"),
            (cv2.CALIB_HAND_EYE_HORAUD, "HORAUD"),
            (cv2.CALIB_HAND_EYE_ANDREFF, "ANDREFF"),
            (cv2.CALIB_HAND_EYE_DANIILIDIS, "DANIILIDIS")
        ]

        results = []
        for method, name in methods:
            try:
                R_result, t_result = cv2.calibrateHandEye(
                    R_gripper2base=robot_rotations,
                    t_gripper2base=robot_translations,
                    R_target2cam=R_target2cam,
                    t_target2cam=t_target2cam,
                    method=method
                )
                metrics = calculate_eye_to_hand_residual(
                    R_result, t_result,
                    robot_rotations, robot_translations,
                    R_target2cam, t_target2cam
                )
                combined_score = (
                    metrics["mean_translation_error"]
                    + ROTATION_ERROR_WEIGHT_M * np.radians(metrics["mean_rotation_error_deg"])
                )
                metrics["combined_score"] = float(combined_score)
                metrics["rotation_error_weight_m"] = float(ROTATION_ERROR_WEIGHT_M)
                results.append((combined_score, name, R_result, t_result, metrics))
                print(
                    f"{name}: 平均位置一致性误差 {metrics['mean_translation_error']*1000:.1f} mm, "
                    f"最大 {metrics['max_translation_error']*1000:.1f} mm, "
                    f"平均姿态散布 {metrics['mean_rotation_error_deg']:.2f}°, "
                    f"综合评分 {combined_score*1000:.1f} mm"
                )
            except Exception as method_error:
                print(f"\033[93m{name} 方法失败: {method_error}\033[0m")

        if not results:
            raise RuntimeError("所有手眼标定方法都失败")

        _, method_name, R_handeye, t_handeye, metrics = min(results, key=lambda item: item[0])
        print("\033[92m\n=== 标定结果 ===\033[0m")
        print(f"最佳方法: {method_name}")
        print("矩阵含义: camera坐标 -> base坐标")
        print("旋转矩阵 R:\n", np.round(R_handeye, 4))
        print("\n平移向量 t (米):", np.round(t_handeye, 4))
        print(f"\n行列式: {np.linalg.det(R_handeye):.4f} (应接近±1)")
        print(f"正交性误差: {np.max(np.abs(R_handeye @ R_handeye.T - np.eye(3))):.6f}")
        print("\n每组残差:")
        for index, (translation_error, rotation_error) in enumerate(
            zip(
                metrics["per_sample_translation_error"],
                metrics["per_sample_rotation_error_deg"],
            ),
            start=1,
        ):
            print(
                f"  #{index:02d}: 位置 {translation_error*1000:.1f} mm, "
                f"姿态 {rotation_error:.2f}°"
            )
        save_calibration_result(method_name, R_handeye, t_handeye, metrics)
    except Exception as e:
        print(f"\033[91m标定失败: {e}\033[0m")
else:
    print("数据不足，标定未完成！")

