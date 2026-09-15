#!/usr/bin/env python3


from __future__ import annotations

import logging
import math
import sys
import time
from pathlib import Path
from typing import Optional

import pysoem

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
from config import load_config
CONFIG = load_config()

logger = logging.getLogger(__name__)

# 诊断日志文件（与控制台无关）：GUI 以用户看不到输出的方式运行时，
# WKC / 手身份 / UDP 等诊断行都会追加到这里，方便事后直接读文件分析。
DIAG_LOG = Path(__file__).resolve().parents[2] / "ghand_diag.log"


def _diag(msg: str) -> None:
    try:
        with open(DIAG_LOG, "a", encoding="utf-8") as fh:
            fh.write(msg.rstrip("\n") + "\n")
    except OSError:
        pass


_ADAPTIVE_GRASP_SRC = CONFIG.paths.sdk.adaptive_grasp_src
if str(_ADAPTIVE_GRASP_SRC) not in sys.path:
    sys.path.insert(0, str(_ADAPTIVE_GRASP_SRC))

GHAND_TPDO_SIZES = CONFIG.hardware.tpdo_sizes
JOINT_BASE_TO_GHAND_ID: dict[str, int] = CONFIG.hardware.joint_base_to_ghand_id
GHAND_ID_TO_BASE: dict[int, str] = CONFIG.hardware.ghand_id_to_base
JOINT_HW_LIMITS_DEG: dict[str, tuple[float, float]] = CONFIG.hardware.hw_limits_deg

# 数据采集环(record_ipc): 只 import 纯 numpy 模块,不引入 pysoem/ghand SDK,
# 因此采集进程 record_episode.py 不能 import 本文件,只读环即可。
_HERE_DIR = Path(__file__).resolve().parent
if str(_HERE_DIR) not in sys.path:
    sys.path.insert(0, str(_HERE_DIR))
from record_ipc import CMD_MODE_POS, CMD_MODE_TORQUE, open_writer, close_writer  # noqa: E402

JOINT_SLOT_NAMES = [None] * 18   # 供探针/记录 attrs 的默认关节名;见 probe_feedback_fields
for _base, _jid in sorted(JOINT_BASE_TO_GHAND_ID.items(), key=lambda kv: kv[1]):
    _i = int(_jid) - 1
    if 0 <= _i < 18 and JOINT_SLOT_NAMES[_i] is None:
        JOINT_SLOT_NAMES[_i] = _base   # 别名只取首个;实机顺序以探针输出为准


_ghand_imports: Optional[dict] = None


def _get_ghand():

    global _ghand_imports
    if _ghand_imports is None:
        from ghand import CtrlMode, JointCommand, ProductType
        from ghand.ghand import CommType, GHand
        _ghand_imports = {
            "GHand": GHand,
            "JointCommand": JointCommand,
            "CommType": CommType,
            "ProductType": ProductType,
            "CtrlMode": CtrlMode,
        }
    return _ghand_imports


def has_ghand_sdk() -> bool:

    try:
        _get_ghand()
        return True
    except ImportError:
        return False


class HandHardwareManager:


    def __init__(self, adapter: str = CONFIG.hardware.adapter, slave_offset: int = CONFIG.hardware.slave_offset):

        if not has_ghand_sdk():
            raise ImportError(
                "GHand SDK not available.  Install ghand package or set PYTHONPATH."
            )

        self._adapter = adapter
        self._slave_offset = slave_offset
        self._hands: dict[str, object] = {"left": None, "right": None}
        self._enabled: dict[str, bool] = {"left": False, "right": False}
        self._tactile_open: dict[str, bool] = {"left": False, "right": False}
        self._ag_graspers: dict[str, object] = {}
        self._ka_threads: dict[str, object] = {}
        self._ka_stop: dict[str, object] = {}
        self._joint_feedback: dict[str, dict[int, float]] = {}
        self._hand_feedback: dict[str, dict] = {}   # 错误分析用：手级状态/错误/温度 + 关节级状态
        self._sub_ids: dict[str, object] = {}
        self._detected_hand_indices: Optional[list[int]] = None
        self._ring_warned: dict[str, bool] = {"left": False, "right": False}


    @property
    def adapter(self) -> str:
        return self._adapter

    def is_connected(self, side: str) -> bool:

        hand = self._hands.get(side)
        if hand is None:
            return False
        try:
            return hand.is_connected()
        except Exception:
            return False


    @staticmethod
    def scan_bus(adapter: str) -> dict:

        result: dict = {
            "ok": False, "slaves": [], "hand_indices": [],
            "suggested_offset": 0, "error": None,
        }
        master = pysoem.Master()
        master.in_op = False
        master.do_check_state = False
        try:
            master.open(adapter)
            if master.config_init() <= 0:
                result["error"] = "no slaves found"
                return result
            master.config_map()
            slaves: list[dict] = []
            hand_indices: list[int] = []
            for i, s in enumerate(master.slaves):
                try:
                    in_sz = len(s.input)
                except Exception:
                    in_sz = 0
                try:
                    out_sz = len(s.output)
                except Exception:
                    out_sz = 0
                slaves.append({
                    "index": i,
                    "name": getattr(s, "name", "") or "",
                    "man": int(getattr(s, "man", 0) or 0),
                    "product": int(getattr(s, "id", 0) or 0),
                    "input_size": in_sz,
                    "output_size": out_sz,
                    "state": int(getattr(s, "state", 0) or 0),
                })
                if in_sz in GHAND_TPDO_SIZES:
                    hand_indices.append(i)
            result["slaves"] = slaves
            result["hand_indices"] = hand_indices
            result["suggested_offset"] = hand_indices[0] if hand_indices else 0
            result["ok"] = True
            return result
        except Exception as exc:
            result["error"] = str(exc)
            return result
        finally:
            try:
                master.close()
            except Exception:
                pass

    def _auto_detect_hand_indices(self) -> Optional[list[int]]:

        try:
            scan = self.scan_bus(self._adapter)
        except Exception as exc:
            logger.warning("[HW] 从站自动检测异常: %s", exc)
            return None
        if not scan.get("ok"):
            logger.warning("[HW] 从站扫描失败: %s（将用 slave_offset=%d 固定索引）",
                           scan.get("error"), self._slave_offset)
            return None
        indices = scan.get("hand_indices") or []
        if not indices:
            states = " ".join(
                f"[{s['index']}]{s['name'] or '?'}(state={s['state']},in={s['input_size']})"
                for s in scan.get("slaves", [])
            )
            hint = ""
            if states:
                hint = f" 总线从站: {states}。"
                if any(s["input_size"] == 0 for s in scan.get("slaves", [])):
                    hint += (
                        "有从站输入为 0 字节，说明手卡在 INIT 或分支器报错，"
                        "请断手部 24V 供电 10 秒后重新上电、重插网线再试。"
                    )
            logger.warning(
                "[HW] 总线上未发现 GHand5 手（input 应为 %s 字节）。"
                "检查网卡、供电、分支器接线。%s",
                "/".join(map(str, GHAND_TPDO_SIZES)), hint,
            )
            return None
        names = " ".join(
            (f"[{s['index']}]{s['name'] or '?'}" for s in scan["slaves"])
        )
        logger.info("[HW] 从站扫描: %s → 手=%s (suggested_offset=%d)",
                    names, indices, scan.get("suggested_offset"))
        return indices

    def set_detected_hand_indices(self, indices: list[int]) -> None:

        # GUI 的「扫描」按钮拿到最新总线结果后回填，避免旧缓存（例如第二只
        # 手刚上电时没扫到）一直误导侧别判定。
        self._detected_hand_indices = list(indices)

    def _resolve_slave_index(self, side: str, shared_master) -> Optional[int]:

        fallback = (1 if side == "left" else 2) + self._slave_offset - 1


        if shared_master is None and self._detected_hand_indices is None:
            self._detected_hand_indices = self._auto_detect_hand_indices()

        indices = self._detected_hand_indices
        if indices:
            pos = 0 if side == "left" else 1
            if pos < len(indices):
                return indices[pos]
            if len(indices) == 1:
                # 总线上只有一只手：按用户勾选的一侧使用它（用户知道自己接的是哪只手）。
                # 若勾错了侧，连接后的 [IDENT] 身份核对（固件 hand_type 1=左手/2=右手）
                # 会给出告警，届时取消勾选改勾正确的一侧即可。
                logger.warning(
                    "[%s] 总线上只检测到 1 只手 (从站 %s)，按 %s 侧使用它。"
                    "若接的其实是另一侧，请改勾对应的一侧。",
                    side, indices[0], side,
                )
                return indices[0]
        return fallback


    def connect(self, side: str) -> bool:

        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")

        if self._hands[side] is not None and self.is_connected(side):
            logger.info("[%s] Already connected", side)
            return True

        other_side = "right" if side == "left" else "left"
        other = self._hands.get(other_side)

        api = _get_ghand()


        shared_master = None
        if other is not None:
            try:
                if other.is_connected():
                    shared_master = other._comm._client._master
            except Exception:
                pass


        slave_index = self._resolve_slave_index(side, shared_master)
        if slave_index is None:
            logger.error(
                "[%s] 无法确定从站索引：总线上未找到 GHand5 手。"
                "检查网卡选择、供电、分支器接线。", side)
            return False

        if shared_master is not None:

            other_idx = getattr(other._comm._client, "slave_index", None)
            if other_idx is not None and slave_index == other_idx:
                logger.error(
                    "[%s] 从站 %d 已被 %s 侧占用（总线上只有一只手）。"
                    "若只接单只手，只勾选对应的一侧。",
                    side, slave_index, other_side,
                )
                return False


            try:
                hand = api["GHand"](
                    product_type=api["ProductType"].G5,
                    comm_type=api["CommType"].ETHERCAT,
                )
                client = hand._comm._client


                if slave_index >= len(shared_master.slaves):
                    logger.error(
                        "[%s] Slave %d out of range (bus has %d slaves). "
                        "Try slave_offset=%d?",
                        side, slave_index, len(shared_master.slaves),
                        self._slave_offset,
                    )
                    return False

                target_slave = shared_master.slaves[slave_index]


                if len(target_slave.input) not in GHAND_TPDO_SIZES:
                    logger.error(
                        "[%s] 从站 %d 不是 GHand5 手 (input=%d 字节，应为 %s)。"
                        "分支器/集线器会占用一个从站索引，请检查接线或分支偏移。",
                        side, slave_index, len(target_slave.input),
                        "/".join(map(str, GHAND_TPDO_SIZES)),
                    )
                    return False


                client._master = shared_master
                client._connected = True
                client._slave = target_slave
                client.slave_index = slave_index
                client._slave.is_lost = False


                client._process_data_valid = True

                # 发送线程是左手客户端的 proc_thread,它持左手客户端的 _data_lock
                # 做 send_processdata()(拷贝两只手的缓冲区)。这里把手锁共享过去,
                # 避免右手 send_data/recv_data 与发送线程并发读写同一缓冲区
                # (pysoem 发送时会释放 GIL,两把锁互不相关会产生撕裂帧)。
                client._data_lock = other._comm._client._data_lock

                hand._opened = True


                import threading as _threading
                ka_stop = _threading.Event()
                self._ka_stop[side] = ka_stop

                def _ka_loop(c=client, stop=ka_stop):
                    import time as _time
                    while not stop.is_set():
                        c._last_valid_process_data_time = _time.monotonic()
                        _time.sleep(0.05)

                ka_thread = _threading.Thread(
                    target=_ka_loop, daemon=True,
                    name=f"ghand-keepalive-{side}",
                )
                ka_thread.start()
                self._ka_threads[side] = ka_thread

                # 监控总线工作计数器：两个从站时健康帧 WKC 应为 2（或含
                # 输入/输出分帧时为 4）。低于基线说明有从站掉了这一帧——
                # SDK 只校验 >=1，所以右手链路掉帧会静默通过、只表现为右手卡。
                def _wkc_loop(c=other._comm._client, stop=ka_stop):
                    import time as _time
                    baseline = 0
                    wkc_hist = {}
                    samples = 0
                    last_report = _time.monotonic()
                    while not stop.is_set():
                        try:
                            wkc = getattr(c, "_actual_wkc", 0)
                        except Exception:
                            _time.sleep(0.01)
                            continue
                        samples += 1
                        wkc_hist[wkc] = wkc_hist.get(wkc, 0) + 1
                        if wkc > baseline:
                            baseline = wkc
                        if _time.monotonic() - last_report >= 10.0:
                            if samples:
                                drops = samples - wkc_hist.get(baseline, 0)
                                hint = ""
                                if baseline == 0:
                                    hint = " (未采到有效 WKC，发送线程可能没在跑)"
                                line = (
                                    f"[WKC] {side}: 采样={samples} 基线={baseline} "
                                    f"掉帧={drops} ({100.0 * drops / samples:.2f}%) "
                                    f"分布={dict(sorted(wkc_hist.items()))}{hint}"
                                )
                                print(line, flush=True)
                                _diag(line)
                            samples = 0
                            wkc_hist = {}
                            last_report = _time.monotonic()
                        _time.sleep(0.008)

                wkc_thread = _threading.Thread(
                    target=_wkc_loop, daemon=True,
                    name=f"ghand-wkc-{side}",
                )
                wkc_thread.start()

                self._hands[side] = hand
                self._enabled[side] = True
                try:
                    hand.fault_clearance()
                except Exception:
                    pass
                self._log_hand_identity(side, hand)
                logger.info("[%s] Connected (slave %d on %s, shared master)",
                            side, slave_index, self._adapter)
                self._start_feedback_sub(side)
                return True

            except Exception as exc:
                logger.error("[%s] Connection failed: %s", side, exc)
                return False


        try:
            hand = api["GHand"](
                product_type=api["ProductType"].G5,
                comm_type=api["CommType"].ETHERCAT,
            )
            client = hand._comm._client
            client.slave_index = slave_index

            if not hand.open(self._adapter):
                logger.error(
                    "[%s] open() failed：从站未能进入 SAFEOP（手卡 INIT/分支器报错）。"
                    "请断手部 24V 供电 10 秒后重新上电、重插网线再试。",
                    side,
                )
                return False


            if client.input_size not in GHAND_TPDO_SIZES:
                logger.error(
                    "[%s] 从站 %d 不是 GHand5 手 (input=%d 字节，应为 %s)。"
                    "若手接在分支器上，检查分支偏移/自动识别结果。",
                    side, getattr(client, "slave_index", slave_index),
                    client.input_size,
                    "/".join(map(str, GHAND_TPDO_SIZES)),
                )
                try:
                    hand.close()
                except Exception:
                    pass
                return False

            self._hands[side] = hand
            self._enabled[side] = True
            try:
                hand.fault_clearance()
            except Exception:
                pass
            self._log_hand_identity(side, hand)
            logger.info("[%s] Connected (slave %d on %s)",
                        side, slave_index, self._adapter)
            self._start_feedback_sub(side)
            return True

        except Exception as exc:
            logger.error("[%s] Connection failed: %s", side, exc)
            return False

    def disconnect(self, side: str) -> None:

        hand = self._hands.get(side)
        if hand is None:
            return

        other_side = "right" if side == "left" else "left"
        other = self._hands.get(other_side)


        sharing = False
        try:
            if other is not None and other.is_connected():
                if (hand._comm._client._master is not None and
                        hand._comm._client._master is other._comm._client._master):
                    sharing = True
        except Exception:
            pass

        try:

            ka_stop = self._ka_stop.pop(side, None)
            if ka_stop is not None:
                ka_stop.set()
            self._ka_threads.pop(side, None)


            sub_id = self._sub_ids.pop(side, None)
            if sub_id is not None:
                try:
                    hand.unsubscribe(sub_id)
                except Exception:
                    pass
            self._joint_feedback.pop(side, None)
            self._hand_feedback.pop(side, None)
            self._ring_warned.pop(side, None)
            try:
                close_writer(side)   # 断开后采集端会看到写端已死
            except Exception:
                pass

            if sharing:

                client = hand._comm._client
                client._slave = None
                client._connected = False
                client._process_data_valid = False
                logger.info("[%s] Disconnected (shared master)", side)
            else:

                hand.close()
                logger.info("[%s] Disconnected", side)
        except Exception as exc:
            logger.warning("[%s] Error during disconnect: %s", side, exc)
        finally:
            self._hands[side] = None
            self._enabled[side] = False
            self._tactile_open[side] = False

    def close_all(self) -> None:

        for side in ("right", "left"):
            if self._hands.get(side) is not None:
                self.disconnect(side)


    @staticmethod
    def rad_to_joint_commands(
        side: str,
        targets_rad: dict[str, float],
        speed: int = 100,
        torque: int = 100,
    ) -> list:

        api = _get_ghand()
        JointCommand = api["JointCommand"]

        joints = []
        for base_name, joint_id in JOINT_BASE_TO_GHAND_ID.items():
            rad = targets_rad.get(base_name)
            if rad is None:
                continue
            deg = math.degrees(rad)

            limits = JOINT_HW_LIMITS_DEG.get(base_name)
            if limits:
                deg = max(limits[0], min(limits[1], deg))
            joints.append(JointCommand(id=joint_id, angle=deg, speed=speed, torque=torque))
        return joints

    def send_joint_targets(
        self,
        side: str,
        targets_rad: dict[str, float],
        speed: int = 100,
        torque: int = 100,
    ) -> bool:

        hand = self._hands.get(side)
        if hand is None or not self._enabled.get(side, False):
            return False

        joints = self.rad_to_joint_commands(side, targets_rad, speed=speed, torque=torque)
        if not joints:
            return False

        try:
            result = hand.move_joints(joints)
        except RuntimeError as exc:
            logger.error("[%s] move_joints failed: %s", side, exc)
            self._enabled[side] = False
            return False
        if result:
            self._publish_cmd(
                side,
                {JOINT_BASE_TO_GHAND_ID[k]: v for k, v in targets_rad.items()},
                speed=speed, torque=torque, mode=CMD_MODE_POS)
        return result

    def send_joint_torque(self, side: str, targets_torque: dict[str, int]) -> bool:

        hand = self._hands.get(side)
        if hand is None or not self._enabled.get(side, False):
            return False

        api = _get_ghand()
        JointCommand = api["JointCommand"]
        CtrlMode = api["CtrlMode"]

        cmds = []
        for base_name, tq in targets_torque.items():
            joint_id = JOINT_BASE_TO_GHAND_ID.get(base_name)
            if joint_id is None:
                continue
            cmds.append(JointCommand(id=joint_id, angle=0.0, speed=0, torque=int(tq)))
        if not cmds:
            return False

        try:
            result = hand.move_joints(cmds, mode=CtrlMode.TORQUE)
        except RuntimeError as exc:
            logger.error("[%s] move_joints(torque) failed: %s", side, exc)
            self._enabled[side] = False
            return False
        if result:
            self._publish_cmd(
                side,
                {JOINT_BASE_TO_GHAND_ID[k]: float(v) for k, v in targets_torque.items()},
                speed=0, torque=0, mode=CMD_MODE_TORQUE)
        return result

    def _publish_cmd(self, side: str, id_to_val: dict[int, float],
                     speed, torque, mode: float) -> None:
        """把一帧已成功下发的指令发布到采集环(部分指令关节以外的槽位填 NaN)。"""
        if not id_to_val:
            return
        cmd = [float("nan")] * 18
        for jid, val in id_to_val.items():
            idx = int(jid) - 1
            if 0 <= idx < 18:
                cmd[idx] = val
        try:
            writer = open_writer(side)
        except Exception as exc:
            if not self._ring_warned.get(side):
                self._ring_warned[side] = True
                logger.warning("[%s] 采集环打开失败: %s", side, exc)
            return
        try:
            writer.write_command(cmd, speed=speed, torque=torque, mode=mode)
        except Exception as exc:
            if not self._ring_warned.get(side):
                self._ring_warned[side] = True
                logger.warning("[%s] 采集环指令写入失败: %s", side, exc)

    def stop(self, side: str) -> bool:

        hand = self._hands.get(side)
        if hand is None:
            return False
        try:
            return hand.stop()
        except Exception as exc:
            logger.error("[%s] stop failed: %s", side, exc)
            return False


    def tactile_open(self, side: str) -> bool:

        hand = self._hands.get(side)
        if hand is None:
            logger.warning("[%s] Not connected — cannot open tactile", side)
            return False
        try:
            ok = hand.tactile_open()
            if ok:
                self._tactile_open[side] = True
                logger.info("[%s] Tactile sensors opened", side)
            return ok
        except Exception as exc:
            logger.error("[%s] tactile_open failed: %s", side, exc)
            return False

    def tactile_close(self, side: str) -> None:

        hand = self._hands.get(side)
        if hand is None:
            return
        try:
            hand.tactile_close()
        except Exception as exc:
            logger.warning("[%s] tactile_close error: %s", side, exc)
        self._tactile_open[side] = False

    def get_tactile_data(self, side: str) -> dict | None:

        hand = self._hands.get(side)
        if hand is None or not self._tactile_open.get(side, False):
            return None
        try:
            return hand.get_tactile_data()
        except Exception as exc:
            logger.warning("[%s] get_tactile_data failed: %s", side, exc)
            return None


    def get_device_info(self, side: str) -> dict[str, str]:

        hand = self._hands.get(side)
        if hand is None:
            return {"error": "not connected"}
        try:
            return {
                "name": hand.get_device_name(),
                "firmware": hand.get_firmware_version(),
                "hardware": hand.get_hardware_version(),
                "serial": str(hand.get_serial_number()),
                "hand_type": hand.get_hand_type().name,
            }
        except Exception as exc:
            return {"error": str(exc)}

    def _log_hand_identity(self, side: str, hand) -> None:
        """连接后读取手固件的 SDO 身份信息并记录（控制台 + 诊断文件）。

        SDK 的 run()/config_map() 完全不校验设备名或固件版本，两只手是否
        一致从这里才第一次可见。hand_type（0x2001: 1=左手固件, 2=右手固件）
        与安装位置不符时给出明确告警——手装反/固件刷反会导致这只手的校准
        与关节参数左右颠倒，表现为行为怪异。
        """
        try:
            hand_type_raw = hand.get_hand_type()
            hand_type = getattr(hand_type_raw, "name", None) or str(hand_type_raw)
            serial = hand.get_serial_number()
            name = hand.get_device_name()
            firmware = hand.get_firmware_version()
            hardware = hand.get_hardware_version()
        except Exception as exc:
            line = f"[IDENT] {side}: 读取失败 ({exc})"
            logger.warning(line)
            _diag(line)
            return

        expected_raw = 1 if side == "left" else 2
        raw_num = getattr(hand_type_raw, "value", hand_type_raw)
        warn = ""
        if isinstance(raw_num, int) and raw_num in (1, 2) and raw_num != expected_raw:
            warn = (f" !! 告警: 从站固件报告 hand_type={hand_type}，与 {side} 侧"
                    f"位置不符——可能是手装反、固件刷反或从站索引解析错")
        line = (f"[IDENT] {side}: name={name!r} firmware={firmware!r} "
                f"hardware={hardware!r} serial={serial} hand_type={hand_type}{warn}")
        logger.info(line)
        _diag(line)

    def get_joints(self, side: str) -> list | None:

        hand = self._hands.get(side)
        if hand is None:
            return None
        try:
            return hand.get_joints()
        except Exception as exc:
            logger.warning("[%s] get_joints failed: %s", side, exc)
            return None

    def get_hand_status(self, side: str) -> dict | None:
        """反馈回调缓存的手级状态快照（错误分析用）；未连接/未订阅时返回 None。

        返回 dict: state/error/temperature（手级 int）+ joints（base 名 -> (state, error)）+ ts。
        """
        return self._hand_feedback.get(side)

    def clear_hand_faults(self, side: str) -> bool:
        """清除手部故障（EtherCAT SDO 0x2002:01=0x01）。"""
        hand = self._hands.get(side)
        if hand is None:
            return False
        try:
            return bool(hand.fault_clearance())
        except Exception as exc:
            logger.error("[%s] fault_clearance failed: %s", side, exc)
            return False


    def _make_feedback_cb(self, side: str):

        def _on_data(data) -> None:
            cache: dict[int, float] = {}
            # 环槽位: idx = id - 1(0..17)。整帧填 NaN,只覆盖本次上报的关节,
            # 避免“未出现即沿用旧值”的误导;探针会复核 SDK 实际上报的 id 集合。
            pos = [float("nan")] * 18
            vel = [float("nan")] * 18
            torque = [float("nan")] * 18
            n_slot = 0
            jcache: dict[str, tuple[int, int]] = {}   # base 关节名 -> (state, error)
            for jd in getattr(data, "joints", ()) or ():
                try:
                    ang_rad = math.radians(float(jd.angle))
                    sp = float(jd.speed)
                    tq = float(jd.torque)
                except (TypeError, ValueError):
                    continue
                cache[jd.id] = ang_rad
                idx = int(jd.id) - 1
                if 0 <= idx < 18:
                    pos[idx] = ang_rad
                    vel[idx] = sp
                    torque[idx] = tq
                    n_slot += 1
                base = GHAND_ID_TO_BASE.get(int(jd.id))
                if base is not None:
                    try:
                        jcache[base] = (int(getattr(jd, "state", 0) or 0),
                                        int(getattr(jd, "error", 0) or 0))
                    except Exception:
                        pass
            if cache:
                self._joint_feedback[side] = cache
            if n_slot:
                self._write_ring_feedback(side, pos, vel, torque)
            # 错误分析用快照（老固件可能缺 hand 字段，按 0 兜底）
            hs = getattr(data, "hand", None)
            self._hand_feedback[side] = {
                "state": int(getattr(hs, "state", 0) or 0) if hs is not None else 0,
                "error": int(getattr(hs, "error", 0) or 0) if hs is not None else 0,
                "temperature": int(getattr(hs, "temperature", 0) or 0)
                               if hs is not None else 0,
                "joints": jcache,
                "ts": time.monotonic(),
            }
        return _on_data

    def _write_ring_feedback(self, side: str, pos, vel, torque) -> None:
        """把一帧反馈写入采集环。环不可用时只告警一次,不影响主流程。"""
        try:
            writer = open_writer(side)
        except Exception as exc:
            if not self._ring_warned.get(side):
                self._ring_warned[side] = True
                logger.warning("[%s] 采集环打开失败,采集进程将收不到手数据: %s",
                               side, exc)
            return
        try:
            writer.write_feedback(pos, vel, torque)
        except Exception as exc:
            if not self._ring_warned.get(side):
                self._ring_warned[side] = True
                logger.warning("[%s] 采集环写入失败: %s", side, exc)

    def _start_feedback_sub(self, side: str) -> None:

        hand = self._hands.get(side)
        if hand is None:
            return
        try:
            self._sub_ids[side] = hand.subscribe(self._make_feedback_cb(side))
            logger.info("[%s] Joint feedback subscription active", side)
        except Exception as exc:
            logger.warning("[%s] subscribe failed: %s", side, exc)
        try:
            open_writer(side)   # 预开环;失败留到回调里再告警一次
        except Exception as exc:
            logger.warning("[%s] 采集环预开失败: %s", side, exc)

    def get_joint_angles_rad(self, side: str) -> dict[str, float] | None:

        cache = self._joint_feedback.get(side)
        if not cache:
            return None
        return {
            base: cache[jid]
            for jid, base in GHAND_ID_TO_BASE.items()
            if jid in cache
        }

    def get_joint_angles_deg(self, side: str) -> dict[str, float] | None:

        joints = self.get_joints(side)
        if not joints:
            return None
        out: dict[str, float] = {}
        for jd in joints:
            base = GHAND_ID_TO_BASE.get(int(jd.id))
            if base is not None:
                out[base] = float(jd.angle)
        return out


    def adaptive_grasp(
        self,
        side: str,
        object_name: str = "cyclinder_piece",
        hold_time_s: float = 60.0,
        *,
        keep_holding: bool = False,
        skip_thumb: bool = False,
        thumb_pose: dict[str, float] | None = None,
        pre_grasp_overrides: dict[str, float] | None = None,
    ) -> dict:

        hand = self._hands.get(side)
        if hand is None:
            return {"ok": False, "state": "error", "error": "hand not connected"}

        try:

            ag_src = str(_ADAPTIVE_GRASP_SRC)
            if ag_src not in sys.path:
                sys.path.insert(0, ag_src)
            from adaptive_grasp import AdaptiveGrasper
            from adaptive_grasp.demo_config import build_demo_runtime_config
        except ImportError as exc:
            return {"ok": False, "state": "error",
                    "error": f"adaptive_grasp module not found: {exc}"}


        if not self._tactile_open.get(side, False):
            if not self.tactile_open(side):
                return {"ok": False, "state": "error",
                        "error": "failed to open tactile sensors"}

        try:
            runtime = build_demo_runtime_config(
                grasp_object=object_name,
                hold_time_s=hold_time_s,
                enable_visualization=False,
            )
            config = runtime.adaptive_config
            config.empty_grasp_angle_threshold = math.radians(50)
            from ghand import TactileSensorId as _TID
            if skip_thumb:
                config.active_fingers.discard(_TID.THUMB)

                from ghand import JointId as _JId2
                for jid in (_JId2.THUMB_MCP, _JId2.THUMB_TMC_FE,
                            _JId2.THUMB_TMC_AA, _JId2.THUMB_TMC_PS):
                    config.pre_grasp_pose.pop(jid, None)
            if thumb_pose is not None:
                from ghand import JointId as _JId
                _thumb_map = {
                    "thumb_mcp": _JId.THUMB_MCP,
                    "thumb_tmc_fe": _JId.THUMB_TMC_FE,
                    "thumb_tmc_aa": _JId.THUMB_TMC_AA,
                    "thumb_tmc_ps": _JId.THUMB_TMC_PS,
                }
                for base, jid in _thumb_map.items():
                    if base in thumb_pose:
                        config.pre_grasp_pose[jid] = float(thumb_pose[base])
                        logger.info("[%s] 拇指预抓取覆盖 %s → %.3f rad (%.1f°)",
                                    side, base, thumb_pose[base],
                                    math.degrees(thumb_pose[base]))
            if pre_grasp_overrides is not None:
                from ghand import JointId as _JId
                _pg_map = {
                    "index_pip": _JId.FF_PIP, "index_mcp": _JId.FF_MCP,
                    "middle_pip": _JId.MF_PIP, "middle_mcp": _JId.MF_MCP,
                    "ring_pip": _JId.RF_PIP, "ring_mcp": _JId.RF_MCP,
                    "little_pip": _JId.LF_PIP, "little_mcp": _JId.LF_MCP,
                    "thumb_mcp": _JId.THUMB_MCP, "thumb_tmc_fe": _JId.THUMB_TMC_FE,
                    "thumb_tmc_aa": _JId.THUMB_TMC_AA, "thumb_tmc_ps": _JId.THUMB_TMC_PS,
                    "ff_mcp_aa": _JId.FF_MCP_AA,
                }
                for base, jid in _pg_map.items():
                    if base in pre_grasp_overrides:
                        config.pre_grasp_pose[jid] = float(pre_grasp_overrides[base])
                logger.info("[%s] pre_grasp_overrides 已应用 (%d joints)",
                            side, len(pre_grasp_overrides))
            if keep_holding:


                config.drop_detect_force_per_finger_n = 0.0
            grasper = AdaptiveGrasper(hand=hand, config=config)

            logger.info("[%s] Starting adaptive grasp: object=%s hold=%.1fs",
                        side, object_name, hold_time_s)
            ok = grasper.grasp_core()
            final_state = grasper.get_state().value if grasper.get_state() else "unknown"


            fb = grasper._sensor.joint_feedback
            td = grasper._sensor.tactile_data
            cs = grasper._runtime.last_contact_snapshot
            print(f"\n[ADAPTIVE] {side} result: ok={ok} state={final_state}")
            if cs:
                print(f"[ADAPTIVE] contact: reason={cs.reason} fz={cs.total_fz:.2f}N torque={cs.torque}")
            if fb:
                print(f"[ADAPTIVE] joints: " + " ".join(f"{j.id}:{j.angle:.0f}°" for j in fb))
            if td:
                from ghand import TactileSensorId as _TD
                touch_flags = grasper._sensor.active_finger_touch_flag()
                parts = []
                for t in _TD:
                    info = td.get(t)
                    fz = sum(abs(x) for x in info.resultant_force) if (info and info.resultant_force) else 0.0
                    flag = "✓" if touch_flags.get(t) else "✗"
                    parts.append(f"{t.name}={fz:.1f}N{flag}")
                print(f"[ADAPTIVE] tactile: " + " ".join(parts))


            EMPTY_FZ_THRESHOLD = 0.2
            if ok and cs and cs.total_fz < EMPTY_FZ_THRESHOLD:
                logger.warning("[%s] ⚠ 空抓! 力=%.2fN < %.1fN → 释放", side, cs.total_fz, EMPTY_FZ_THRESHOLD)
                try:
                    grasper._hold_runner.stop()
                except Exception:
                    pass
                try:
                    grasper.emergency_release(wait_s=0.5)
                except Exception:
                    pass
                ok = False
                final_state = "empty_grasp"
                print(f"[ADAPTIVE] {side} ⚠ 空抓释放!")

            if ok:
                if keep_holding:


                    self._ag_graspers[side] = grasper
                    logger.info("[%s] 持续自适应保持中 (grasper 已存储)", side)
                else:

                    try:
                        grasper._hold_runner.stop()
                        grasper._stop_sensor_subscription()
                        snapshot = grasper.last_contact_snapshot
                        if snapshot is not None and snapshot.joint_angles:
                            hold = {}
                            for jid, rad in snapshot.joint_angles.items():
                                from ghand import JointId as _JId
                                if not isinstance(jid, _JId):
                                    jid = _JId(int(jid))
                                base = jid.name.lower()
                                limits = JOINT_HW_LIMITS_DEG.get(base)
                                if limits:
                                    rad = max(math.radians(limits[0]),
                                          min(math.radians(limits[1]), rad))
                                hold[base] = rad
                            self.send_joint_targets(side, hold, speed=50, torque=80)
                            logger.info("[%s] hold已停，手已锁定 (%d joints)",
                                        side, len(hold))
                    except Exception as exc:
                        logger.warning("[%s] 手锁定失败: %s", side, exc)

            return {"ok": ok, "state": final_state, "error": None}
        except Exception as exc:
            logger.error("[%s] Adaptive grasp error: %s", side, exc)
            return {"ok": False, "state": "error", "error": str(exc)}

    def stop_adaptive_hold(self, side: str) -> bool:

        grasper = self._ag_graspers.pop(side, None)
        if grasper is None:
            logger.warning("[%s] stop_adaptive_hold: no active grasper", side)
            return False

        try:
            grasper._hold_runner.stop()
            grasper._stop_sensor_subscription()
            snapshot = grasper.last_contact_snapshot
            if snapshot is not None and snapshot.joint_angles:
                hold = {}
                for jid, rad in snapshot.joint_angles.items():
                    from ghand import JointId as _JId
                    if not isinstance(jid, _JId):
                        jid = _JId(int(jid))
                    base = jid.name.lower()
                    limits = JOINT_HW_LIMITS_DEG.get(base)
                    if limits:
                        rad = max(math.radians(limits[0]),
                              min(math.radians(limits[1]), rad))
                    hold[base] = rad
                self.send_joint_targets(side, hold, speed=50, torque=80)
                logger.info("[%s] 自适应保持已停止，手已锁定 (%d joints)",
                            side, len(hold))
            return True
        except Exception as exc:
            logger.warning("[%s] stop_adaptive_hold 失败: %s", side, exc)
            return False

    def adaptive_grasp_async(
        self,
        side: str,
        object_name: str = "cyclinder_piece",
        hold_time_s: float = 60.0,
        on_done=None,
    ):

        import threading

        def _run():
            result = self.adaptive_grasp(side, object_name, hold_time_s)
            if on_done:
                on_done(result)

        t = threading.Thread(target=_run, daemon=True,
                            name=f"adaptive-grasp-{side}")
        t.start()
        return t

    def get_raw_hand(self, side: str) -> object | None:

        return self._hands.get(side)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")

    if not has_ghand_sdk():
        print("GHand SDK not available.  Set PYTHONPATH and try again.")
        raise SystemExit(1)

    mgr = HandHardwareManager(adapter=CONFIG.hardware.adapter)


    print("Connecting left hand...")
    ok = mgr.connect("left")
    if not ok:
        print("Left hand connection failed")
        raise SystemExit(1)

    info = mgr.get_device_info("left")
    print(f"  Device: {info}")


    print("Sending open-hand command...")
    open_pose = {k: 0.0 for k in JOINT_BASE_TO_GHAND_ID}
    open_pose["thumb_tmc_aa"] = math.radians(20.0)
    mgr.send_joint_targets("left", open_pose)

    import time
    print("Holding 2 seconds...")
    time.sleep(2.0)


    print("Sending partial-close command...")
    grasp_pose = dict(open_pose)
    for k in JOINT_BASE_TO_GHAND_ID:
        if k in ("thumb_tmc_aa", "thumb_tmc_ps", "ff_mcp_aa"):
            continue
        grasp_pose[k] = math.radians(40.0)
    mgr.send_joint_targets("left", grasp_pose)

    time.sleep(2.0)


    mgr.close_all()
    print("Done.")

