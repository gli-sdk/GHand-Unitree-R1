#!/usr/bin/env python3
"""采集全局相机（R1 头部全景, img 流 5001）数据集帧 —— 原始鱼眼帧 + K/D 矫正帧成对保存。

复用 GHand-R1-real/hand_eye_calib/common.py 的 StreamReader / load_K_D，保证帧格式
与已标定内参严格一致（标定 K/D 正是基于该管线输出的翻转后帧算出的，勿另写管线）。

用法:  python3 capture_dataset.py [--session 场景名] [--balance 1.0] [--interval 0]

采集前提（缺一不可）:
  1) 关掉 GUI 里的「img全景」视频窗口 —— 同一 UDP 端口两个接收者互抢流。
  2) 保持手机 APP 预览页打开 —— 机器人只在此时推流。
  3) 纯采图不需要机械臂，桥（可选）。

操作: SPACE = 保存当前帧（raw + undistorted 成对），Q/Esc = 退出。
      --interval N: 每 N 秒自动保存（0 = 纯手动）。
保存位置: sessions/<启动时间戳>[_<场景名>]/{raw,undistorted}/NNNN.jpg + manifest.jsonl
"""
import argparse
import hashlib
import json
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
HAND_EYE_DIR = HERE.parent / "GHand-R1-real" / "hand_eye_calib"
sys.path.insert(0, str(HAND_EYE_DIR))

from common import StreamReader, load_K_D  # noqa: E402

CALIB_SRC = HAND_EYE_DIR / "calib"          # 内参源目录（只读）
CALIB_FILES = ("fisheye_K.npy", "fisheye_D.npy", "intrinsics.txt")
CALIB_DST = HERE / "calib"                  # 数据集自带的内参快照
SESSIONS_DIR = HERE / "sessions"
FRAME_W, FRAME_H = 1280, 720
WIN_NAME = "global camera dataset (SPACE=save  Q=quit)"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def sync_intrinsics(src: Path = CALIB_SRC, dst: Path = CALIB_DST) -> dict:
    """把标定内参快照到数据集 calib/ 目录（sha256 一致才跳过），返回 {文件名: sha256}。

    这样每个数据集自带其内参，即使源目录之后变化，历史采集仍可复现。
    """
    dst.mkdir(parents=True, exist_ok=True)
    digests = {}
    for name in CALIB_FILES:
        s, d = src / name, dst / name
        if not s.exists():
            raise FileNotFoundError(
                f"缺少标定文件 {s} —— 请先确认内参标定已完成（hand_eye_calib/calib）")
        if not d.exists() or sha256_file(d) != sha256_file(s):
            shutil.copy2(s, d)
        digests[name] = sha256_file(d)
    return digests


def make_undistort_maps(K, D, size=(FRAME_W, FRAME_H), balance: float = 1.0):
    """鱼眼 K/D -> remap 映射对 (map1, map2)。

    balance=0: 标准针孔裁剪（中央区域）；balance=1.0: 保留全视场（有黑边）。
    """
    new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
        K, D, size, np.eye(3), balance=float(balance))
    map1, map2 = cv2.fisheye.initUndistortRectifyMap(
        K, D, np.eye(3), new_K, size, cv2.CV_32FC1)
    return map1, map2


def new_session_dir(session: str) -> Path:
    """sessions/<时间戳>[_<场景名>] —— 同秒重名时加 _2/_3 后缀。"""
    base = time.strftime("%Y%m%d_%H%M%S") + (f"_{session}" if session else "")
    d = SESSIONS_DIR / base
    i = 2
    while d.exists():
        d = SESSIONS_DIR / f"{base}_{i}"
        i += 1
    return d


def main():
    ap = argparse.ArgumentParser(description="采集 R1 全局相机数据集帧（raw + 鱼眼矫正）")
    ap.add_argument("--port", type=int, default=5001, help="img 流端口")
    ap.add_argument("--session", default="", help="场景名，拼在时间戳后")
    ap.add_argument("--balance", type=float, default=1.0,
                    help="矫正 balance: 0=针孔裁剪, 1=保留全视场(默认)")
    ap.add_argument("--interval", type=float, default=0.0,
                    help="自动采集间隔(秒), 0=纯手动(默认)")
    ap.add_argument("--quality", type=int, default=95, help="JPEG 质量")
    args = ap.parse_args()

    # 1) 内参快照（数据集自描述）
    digests = sync_intrinsics()
    print("内参快照已同步到 calib/（源: %s）" % CALIB_SRC)

    # 2) 会话目录 + manifest 文件头
    session_dir = new_session_dir(args.session)
    raw_dir = session_dir / "raw"
    und_dir = session_dir / "undistorted"
    raw_dir.mkdir(parents=True)
    und_dir.mkdir()
    manifest = session_dir / "manifest.jsonl"
    with open(manifest, "w", encoding="utf-8") as f:
        f.write("# " + json.dumps({
            "session": session_dir.name,
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "calib_source": str(CALIB_SRC),
            "calib_sha256": digests,
            "frame": [FRAME_W, FRAME_H],
            "balance": args.balance,
            "note": "raw 为权威数据; undistorted 为 K/D 矫正副本",
        }, ensure_ascii=False) + "\n")

    # 3) 内参 + 矫正映射（采集时使用标定内参）
    K, D = load_K_D(CALIB_SRC)
    map1, map2 = make_undistort_maps(K, D, balance=args.balance)
    print("内参已加载: K[0,0]=%.3f fx  D=%s  balance=%.2f"
          % (K[0, 0], np.round(D, 5).tolist(), args.balance))

    # 4) 取流循环
    reader = StreamReader(port=args.port, warmup=15, timeout_s=5.0)
    count = 0
    last_auto = 0.0
    hint_shown = False
    try:
        while True:
            try:
                frame = reader.read_frame()
            except RuntimeError as e:
                print("采集中断: %s" % e)
                break
            if frame is None:
                if not hint_shown:
                    print("收不到流: 请检查 ① 手机 APP 预览页是否打开 ② GUI 的 "
                          "img 全景视频窗口是否关闭（同端口两个接收者互抢）")
                    hint_shown = True
                disp = np.zeros((FRAME_H, FRAME_W, 3), np.uint8)
                cv2.putText(disp, "NO STREAM (check phone APP preview / close GUI img window)",
                            (FRAME_W // 2 - 330, FRAME_H // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
                cv2.imshow(WIN_NAME, disp)
                if cv2.waitKey(200) & 0xFF in (ord("q"), 27):
                    break
                continue
            hint_shown = False
            disp = frame.copy()
            cv2.putText(disp, "session: %s" % session_dir.name, (12, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(disp, "saved: %d" % count, (12, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(disp, "SPACE=save  Q/Esc=quit", (12, FRAME_H - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow(WIN_NAME, disp)
            key = cv2.waitKey(1) & 0xFF
            auto_hit = (args.interval > 0
                        and time.monotonic() - last_auto >= args.interval)
            if key == ord(" ") or auto_hit:
                und = cv2.remap(frame, map1, map2,
                                interpolation=cv2.INTER_LINEAR)
                count += 1
                name = "%04d.jpg" % count
                cv2.imwrite(str(raw_dir / name), frame,
                            [int(cv2.IMWRITE_JPEG_QUALITY), int(args.quality)])
                cv2.imwrite(str(und_dir / name), und,
                            [int(cv2.IMWRITE_JPEG_QUALITY), int(args.quality)])
                with open(manifest, "a", encoding="utf-8") as f:
                    f.write(json.dumps({
                        "seq": count,
                        "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
                        "raw": "raw/%s" % name,
                        "undistorted": "undistorted/%s" % name,
                    }) + "\n")
                last_auto = time.monotonic()
                print("[%d] %s 已保存 (raw + undistorted)" % (count, name))
            elif key in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        print("\n用户中断")
    finally:
        reader.close()
        cv2.destroyAllWindows()
    print("会话结束: %s (共 %d 张)" % (session_dir, count))


if __name__ == "__main__":
    main()
