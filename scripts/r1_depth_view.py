#!/usr/bin/env python3
# V4L2 深度图查看器：移植自宇树提供的示例代码（V4L2DepthReader 优化版）
# 用法: python3 r1_depth_view.py [--device /dev/video-dep]


from __future__ import annotations

import argparse
import os
import re
import subprocess
import time

import cv2
import numpy as np

DEFAULT_WIDTH = 544
DEFAULT_HEIGHT = 448
BYTES_PER_PIXEL = 2
READ_TIMEOUT = 0.1
READ_RETRIES = 5
READ_RETRY_DELAY = 0.001

COLORMAPS = [
    (cv2.COLORMAP_JET, "JET"),
    (cv2.COLORMAP_VIRIDIS, "VIRIDIS"),
    (cv2.COLORMAP_HOT, "HOT"),
    (cv2.COLORMAP_RAINBOW, "RAINBOW"),
    (cv2.COLORMAP_MAGMA, "MAGMA"),
    (cv2.COLORMAP_INFERNO, "INFERNO"),
]


class V4L2DepthReader:

    def __init__(self, device_path: str = "/dev/video-dep"):
        self.device_path = device_path
        self.fd = None
        self.width = DEFAULT_WIDTH
        self.height = DEFAULT_HEIGHT
        self.frame_size = self.width * self.height * BYTES_PER_PIXEL
        self.last_frame = None

    def _get_resolution_from_v4l2ctl(self):
        try:
            result = subprocess.check_output(
                ["v4l2-ctl", "-d", self.device_path, "--list-formats-ext"],
                stderr=subprocess.STDOUT,
                text=True,
            )
        except FileNotFoundError:
            print("未找到 v4l2-ctl，使用默认分辨率 544x448")
            return DEFAULT_WIDTH, DEFAULT_HEIGHT
        except Exception as e:
            print(f"v4l2-ctl 探测失败: {e}，使用默认分辨率 544x448")
            return DEFAULT_WIDTH, DEFAULT_HEIGHT

        matches = re.findall(r"Size:\s+Discrete\s+(\d+)x(\d+)", result)
        if not matches:
            print("未解析到分辨率信息，使用默认 544x448")
            return DEFAULT_WIDTH, DEFAULT_HEIGHT
        width, height = int(matches[0][0]), int(matches[0][1])
        print(f"从 v4l2-ctl 获取到分辨率: {width}x{height}")
        return width, height

    def open_device(self) -> bool:
        self.width, self.height = self._get_resolution_from_v4l2ctl()
        self.frame_size = self.width * self.height * BYTES_PER_PIXEL
        for flags in (os.O_RDWR | os.O_NONBLOCK, os.O_RDONLY | os.O_NONBLOCK):
            try:
                self.fd = os.open(self.device_path, flags)
                print(f"成功打开设备: {self.device_path}")
                return True
            except OSError as e:
                print(f"打开设备失败 ({flags}): {e}")
        return False

    def read_frame(self):
        if self.fd is None:
            return self.last_frame

        start_time = time.time()
        for _ in range(READ_RETRIES):
            if time.time() - start_time > READ_TIMEOUT:
                break
            try:
                data = os.read(self.fd, self.frame_size)
            except BlockingIOError:
                time.sleep(READ_RETRY_DELAY)
                continue
            except Exception as e:
                print(f"读取帧异常: {e}")
                time.sleep(READ_RETRY_DELAY)
                continue
            if len(data) == self.frame_size:
                frame = np.frombuffer(data, dtype=np.uint16).reshape(
                    (self.height, self.width)
                )
                self.last_frame = frame
                return frame
            if len(data) > 0:
                print(f"帧数据不完整: 期望{self.frame_size}字节，实际{len(data)}字节")
            time.sleep(READ_RETRY_DELAY)
        return self.last_frame

    def apply_colormap(self, depth_frame, normalize_range=None,
                       colormap=cv2.COLORMAP_JET):
        if depth_frame is None:
            return np.zeros((self.height, self.width, 3), dtype=np.uint8)

        depth_data = depth_frame.astype(np.float32)
        invalid_mask = (depth_data == 0) | (depth_data == np.iinfo(np.uint16).max)
        valid_data = depth_data[~invalid_mask]
        if len(valid_data) == 0:
            color_frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
            color_frame[invalid_mask] = [20, 20, 20]
            return color_frame

        if normalize_range is None:
            min_val = np.percentile(valid_data, 1)
            max_val = np.percentile(valid_data, 99)
        else:
            min_val, max_val = normalize_range

        depth_normalized = np.zeros_like(depth_data, dtype=np.float32)
        if max_val > min_val:
            depth_normalized[~invalid_mask] = np.clip(
                (depth_data[~invalid_mask] - min_val) / (max_val - min_val),
                0.0, 1.0,
            )

        color_frame = cv2.applyColorMap(
            (depth_normalized * 255).astype(np.uint8), colormap
        )
        color_frame[invalid_mask] = [20, 20, 20]
        return color_frame

    def draw_grid_with_depth(self, color_frame, depth_frame,
                             num_horizontal=5, num_vertical=5):
        if depth_frame is None:
            return color_frame

        h, w = depth_frame.shape
        frame_with_grid = color_frame.copy()
        horizontal_steps = np.linspace(0, h - 1, num_horizontal + 1, dtype=int)[1:-1]
        vertical_steps = np.linspace(0, w - 1, num_vertical + 1, dtype=int)[1:-1]

        line_layer = frame_with_grid.copy()
        for y in horizontal_steps:
            cv2.line(line_layer, (0, y), (w - 1, y), (255, 255, 255), 1)
        for x in vertical_steps:
            cv2.line(line_layer, (x, 0), (x, h - 1), (255, 255, 255), 1)
        cv2.addWeighted(line_layer, 0.7, frame_with_grid, 0.3, 0, frame_with_grid)

        font = cv2.FONT_HERSHEY_SIMPLEX
        max_uint16 = np.iinfo(np.uint16).max
        for y in horizontal_steps:
            for x in vertical_steps:
                depth_value = depth_frame[y, x]
                if depth_value == 0 or depth_value == max_uint16:
                    depth_text = "---"
                else:
                    depth_text = f"{depth_value / 1000.0:.3f}"
                text_size = cv2.getTextSize(depth_text, font, 0.4, 1)[0]
                text_x = max(2, min(w - text_size[0] - 2, x + 8))
                text_y = max(text_size[1] + 2, min(h - 2, y - 8 + text_size[1]))
                cv2.rectangle(
                    frame_with_grid,
                    (text_x - 2, text_y - text_size[1] - 2),
                    (text_x + text_size[0] + 2, text_y + 2),
                    (0, 0, 0), -1,
                )
                cv2.putText(frame_with_grid, depth_text, (text_x, text_y),
                            font, 0.4, (255, 255, 255), 1)
                cv2.circle(frame_with_grid, (x, y), 3, (0, 255, 0), -1)
        return frame_with_grid

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
            print("设备已关闭")


def main() -> int:
    parser = argparse.ArgumentParser(description="V4L2 16位深度图查看器")
    parser.add_argument("--device", default="/dev/video-dep",
                        help="V4L2 深度设备路径（默认 /dev/video-dep）")
    args = parser.parse_args()

    reader = V4L2DepthReader(args.device)
    if not reader.open_device():
        print(f"无法打开深度设备 {args.device}，请先执行 sudo unitree_depth_start")
        return 1

    window_name = "Depth View (Colorized)"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, int(reader.width * 1.5), int(reader.height * 1.5))

    normalize_range = None
    colormap_idx = 0
    save_count = 0

    print("=" * 50)
    print(f"开始读取深度流... 设备分辨率: {reader.width}x{reader.height}")
    print("按键: q 退出 / s 保存当前帧 / c 切换彩色映射 / +、- 调整归一化范围")
    print("深度值已转换为米（除以 1000）显示")
    print("=" * 50)

    try:
        while True:
            depth_frame = reader.read_frame()
            if depth_frame is not None:
                colormap, colormap_name = COLORMAPS[colormap_idx]
                color_frame = reader.apply_colormap(
                    depth_frame, normalize_range, colormap
                )
                grid_h = max(3, min(8, reader.height // 100))
                grid_v = max(3, min(8, reader.width // 100))
                display = reader.draw_grid_with_depth(
                    color_frame, depth_frame,
                    num_horizontal=grid_h, num_vertical=grid_v,
                )
                info_text = (f"Res: {reader.width}x{reader.height} | "
                             f"Colormap: {colormap_name}")
                cv2.putText(display, info_text, (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            else:
                display = np.zeros(
                    (reader.height, reader.width, 3), dtype=np.uint8
                )
                cv2.putText(display, "NO FRAME DATA",
                            (50, reader.height // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2)
            cv2.imshow(window_name, display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("s"):
                if depth_frame is not None:
                    colormap, _ = COLORMAPS[colormap_idx]
                    color_frame = reader.apply_colormap(
                        depth_frame, normalize_range, colormap
                    )
                    display = reader.draw_grid_with_depth(
                        color_frame, depth_frame,
                        num_horizontal=5, num_vertical=5,
                    )
                    res = f"{reader.width}x{reader.height}"
                    cv2.imwrite(f"depth_color_{save_count:04d}_{res}.png", display)
                    np.save(f"depth_raw_{save_count:04d}_{res}.npy", depth_frame)
                    print(f"已保存帧 {save_count:04d} ({res})")
                    save_count += 1
            elif key == ord("c"):
                colormap_idx = (colormap_idx + 1) % len(COLORMAPS)
                print(f"切换到彩色映射: {COLORMAPS[colormap_idx][1]}")
            elif key in (ord("+"), ord("=")):
                if normalize_range is not None:
                    normalize_range = (normalize_range[0],
                                       normalize_range[1] * 1.2)
                    print(f"归一化范围: {normalize_range}")
            elif key == ord("-"):
                if normalize_range is not None:
                    normalize_range = (normalize_range[0],
                                       normalize_range[1] * 0.8)
                    print(f"归一化范围: {normalize_range}")
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    finally:
        reader.close()
        cv2.destroyAllWindows()
        print("程序退出")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
