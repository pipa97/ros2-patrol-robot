"""Pure-Python V0.0.2 serial protocol codec, phrase whitelist, and safety-gated core."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Tuple

FRAME_HEADER = b"\xaa\x55"
FRAME_TAIL = 0xFB
FRAME_LENGTH = 5

# 2 system RX status frames (flag, id) -> (event_name, speech_text)
RX_SYSTEM_ENTRIES: Dict[Tuple[int, int], Tuple[str, str]] = {
    (0x03, 0x00): ("wakeup", "我在"),
    (0x02, 0x6F): ("sleep", "我去休息了"),
}

# 100 verified TX entries from 语音模块词条总表.xlsx (72 x 0x00 + 28 x 0xFF)
VERIFIED_TX_ENTRIES: Dict[Tuple[int, int], str] = {
    (0x00, 1): "好的，已停止",
    (0x00, 2): "停止运动（实测变体）",
    (0x00, 3): "已休眠",
    (0x00, 4): "好的，正在前进",
    (0x00, 5): "好的，正在后退",
    (0x00, 6): "好的，正在向左转",
    (0x00, 7): "好的，正在向右转",
    (0x00, 8): "好的，正在向左旋转",
    (0x00, 9): "好的，正在向右旋转",
    (0x00, 10): "好的，已关灯",
    (0x00, 11): "好的，已亮红灯",
    (0x00, 12): "好的，已亮绿灯",
    (0x00, 13): "好的，已亮蓝灯",
    (0x00, 14): "好的，已亮黄灯",
    (0x00, 15): "好的，已打开流水灯",
    (0x00, 16): "好的，已打开渐变灯",
    (0x00, 17): "好的，已打开呼吸灯",
    (0x00, 18): "好的，已显示电量",
    (0x00, 19): "好的，正在去一号位",
    (0x00, 20): "好的，正在去二号位",
    (0x00, 21): "好的，正在去三号位",
    (0x00, 22): "好的，已关闭巡线功能",
    (0x00, 23): "好的，已开启巡红线功能",
    (0x00, 24): "好的，已开启巡绿线功能",
    (0x00, 25): "好的，已开启巡蓝线功能",
    (0x00, 26): "好的，已开启巡黄线功能",
    (0x00, 27): "好的，开启跟随功能",
    (0x00, 28): "好的，已关闭跟随功能",
    (0x00, 32): "好的，正在去四号位",
    (0x00, 33): "好的，正在回到原点",
    (0x00, 38): "好的，已开启报警",
    (0x00, 39): "好的，已控制向上",
    (0x00, 40): "好的，已控制向下",
    (0x00, 41): "好的，已控制向左",
    (0x00, 42): "好的，已控制向右",
    (0x00, 43): "好的，已夹取",
    (0x00, 44): "好的，已控制松开",
    (0x00, 45): "好的",
    (0x00, 46): "好的",
    (0x00, 47): "好的",
    (0x00, 48): "好的",
    (0x00, 49): "好的",
    (0x00, 50): "好的",
    (0x00, 51): "好的，开始叠罗汉",
    (0x00, 52): "好的，开始跳舞",
    (0x00, 53): "好的，开始夹方块",
    (0x00, 54): "好的，开始搬运",
    (0x00, 55): "好的，请输入一组动作",
    (0x00, 56): "好的，已结束",
    (0x00, 57): "好的，开始运行动作",
    (0x00, 58): "好的，动作已清除",
    (0x00, 60): "好的",
    (0x00, 61): "开始颜色分拣",
    (0x00, 70): "开始颜色抓取",
    (0x00, 71): "好的，开始追踪人脸",
    (0x00, 72): "好的，开始追踪黄色",
    (0x00, 73): "好的，开始追踪红色",
    (0x00, 74): "好的，开始追踪绿色",
    (0x00, 75): "好的，开始追踪蓝色",
    (0x00, 76): "好的，取消追踪",
    (0x00, 77): "好的，开始夹取",
    (0x00, 78): "好的，开始夹取",
    (0x00, 79): "好的，开始夹取",
    (0x00, 80): "好的，开始夹取",
    (0x00, 82): "好的",
    (0x00, 87): "好的",
    (0x00, 88): "好的",
    (0x00, 89): "好的",
    (0x00, 90): "好的",
    (0x00, 91): "好的",
    (0x00, 92): "好的",
    (0x00, 94): "好的",
    (0xFF, 29): "我可以开始动作输入",
    (0xFF, 34): "我刚夹取了",
    (0xFF, 61): "这是红色",
    (0xFF, 62): "这是蓝色",
    (0xFF, 63): "这是绿色",
    (0xFF, 64): "这是黄色",
    (0xFF, 65): "放置完成",
    (0xFF, 66): "识别到黄色",
    (0xFF, 67): "识别到绿色",
    (0xFF, 68): "识别到蓝色",
    (0xFF, 73): "识别到红色",
    (0xFF, 88): "初始化完成",
    (0xFF, 93): "这是卫生纸，属于干垃圾",
    (0xFF, 94): "这是易拉罐，属于可回收垃圾",
    (0xFF, 95): "这是书包，属于可回收垃圾",
    (0xFF, 96): "这是报纸，属于可回收垃圾",
    (0xFF, 97): "这是书本，属于可回收垃圾",
    (0xFF, 98): "这是注射器，属于有毒垃圾",
    (0xFF, 99): "这是废旧电池，属于有毒垃圾",
    (0xFF, 100): "这是过期化妆品，属于有毒垃圾",
    (0xFF, 101): "这是过期药品，属于有毒垃圾",
    (0xFF, 102): "这是鱼骨，属于湿垃圾",
    (0xFF, 103): "这是西瓜皮，属于湿垃圾",
    (0xFF, 104): "这是苹果核，属于湿垃圾",
    (0xFF, 105): "这是鸡蛋壳，属于湿垃圾",
    (0xFF, 106): "这是一次性筷子，属于干垃圾",
    (0xFF, 107): "这是烟蒂，属于干垃圾",
    (0xFF, 108): "这是桃核，属于干垃圾",
}

# Semantic business keys published to /voice/speak
SEMANTIC_SPEAK_KEYS: Dict[str, Tuple[int, int]] = {
    # Core patrol & safety cues
    "startup_ready": (0xFF, 0x58),
    "go_p1": (0x00, 0x13),
    "go_p2": (0x00, 0x14),
    "go_p3": (0x00, 0x15),
    "go_p4": (0x00, 0x20),
    "go_home": (0x00, 0x21),
    "alarm": (0x00, 0x26),
    "completed": (0x00, 0x38),
    "light_off": (0x00, 0x0A),
    "stop": (0x00, 0x01),
    # Reserved Week 3 vision cues (flag=0xFF)
    "color_red": (0xFF, 0x3D),
    "color_blue": (0xFF, 0x3E),
    "color_green": (0xFF, 0x3F),
    "color_yellow": (0xFF, 0x40),
    "detected_yellow": (0xFF, 0x42),
    "detected_green": (0xFF, 0x43),
    "detected_blue": (0xFF, 0x44),
    "detected_red": (0xFF, 0x49),
    "trash_tissue": (0xFF, 0x5D),
    "trash_can": (0xFF, 0x5E),
    "trash_bag": (0xFF, 0x5F),
    "trash_newspaper": (0xFF, 0x60),
    "trash_book": (0xFF, 0x61),
    "trash_syringe": (0xFF, 0x62),
    "trash_battery": (0xFF, 0x63),
    "trash_cosmetics": (0xFF, 0x64),
    "trash_medicine": (0xFF, 0x65),
    "trash_fishbone": (0xFF, 0x66),
    "trash_watermelon": (0xFF, 0x67),
    "trash_apple_core": (0xFF, 0x68),
    "trash_eggshell": (0xFF, 0x69),
    "trash_chopsticks": (0xFF, 0x6A),
    "trash_cigarette": (0xFF, 0x6B),
    "trash_peach_pit": (0xFF, 0x6C),
}

# Non-motion read-only RX query commands (allowed without waiting for /safety/state NORMAL)
RX_QUERY_EVENTS: Dict[int, str] = {
    0x3C: "cmd:query_color",
}

# Semantic names for bidirectional 0x00 RX voice commands
RX_COMMAND_EVENTS: Dict[int, str] = {
    1: "cmd:stop",
    2: "cmd:stop",
    4: "cmd:forward",
    5: "cmd:backward",
    6: "cmd:turn_left",
    7: "cmd:turn_right",
    8: "cmd:spin_left",
    9: "cmd:spin_right",
    10: "cmd:light_off",
    19: "cmd:go_p1",
    20: "cmd:go_p2",
    21: "cmd:go_p3",
    32: "cmd:go_p4",
    33: "cmd:go_home",
}


def pack_frame(flag: int, cmd_id: int) -> bytes:
    """Pack a 5-byte V0.0.2 frame (AA 55 <flag> <id> FB)."""
    if not (0 <= flag <= 0xFF):
        raise ValueError(f"flag out of range [0, 255]: {flag}")
    if not (0 <= cmd_id <= 0xFF):
        raise ValueError(f"cmd_id out of range [0, 255]: {cmd_id}")
    return bytes([0xAA, 0x55, flag, cmd_id, FRAME_TAIL])


def format_frame_hex(frame: bytes) -> str:
    """Format bytes as uppercase space-separated hex string."""
    return " ".join(f"{b:02X}" for b in frame)


def resolve_speak_key(raw_key: str) -> Tuple[int, int, str]:
    """Resolve a semantic key or validated raw:<flag_hex>:<id_hex> into (flag, id, speech).

    Strictly rejects any (flag, id) pair not present in VERIFIED_TX_ENTRIES.
    """
    key = raw_key.strip()
    if not key:
        raise ValueError("Empty speak key")

    if key in SEMANTIC_SPEAK_KEYS:
        flag, cmd_id = SEMANTIC_SPEAK_KEYS[key]
        return flag, cmd_id, VERIFIED_TX_ENTRIES[(flag, cmd_id)]

    if key.startswith("raw:"):
        parts = key.split(":")
        if len(parts) != 3:
            raise ValueError(f"Invalid raw speak syntax '{raw_key}', expected raw:<flag_hex>:<id_hex>")
        try:
            flag = int(parts[1], 16)
            cmd_id = int(parts[2], 16)
        except ValueError as exc:
            raise ValueError(f"Invalid hex values in '{raw_key}'") from exc
        if (flag, cmd_id) not in VERIFIED_TX_ENTRIES:
            raise ValueError(
                f"Unverified voice frame flag=0x{flag:02X}, id=0x{cmd_id:02X} rejected by whitelist"
            )
        return flag, cmd_id, VERIFIED_TX_ENTRIES[(flag, cmd_id)]

    raise ValueError(f"Unknown speak key '{raw_key}'")


@dataclass(frozen=True)
class ParsedFrame:
    """Decoded 5-byte V0.0.2 UART frame."""

    flag: int
    cmd_id: int
    raw: bytes


class FrameParser:
    """Incremental stream parser for 5-byte V0.0.2 frames (AA 55 <flag> <id> FB)."""

    def __init__(self, max_buffer_bytes: int = 256) -> None:
        self._buf = bytearray()
        self._max_buffer_bytes = max(FRAME_LENGTH, max_buffer_bytes)

    def feed(self, data: bytes) -> List[ParsedFrame]:
        """Feed raw serial bytes and extract all valid complete frames."""
        if data:
            self._buf.extend(data)
            if len(self._buf) > self._max_buffer_bytes:
                del self._buf[: len(self._buf) - self._max_buffer_bytes]

        frames: List[ParsedFrame] = []
        while True:
            idx = self._buf.find(FRAME_HEADER)
            if idx < 0:
                # Retain trailing 0xAA in case the 2-byte header spans two reads
                if self._buf.endswith(b"\xaa"):
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break

            if idx > 0:
                del self._buf[:idx]

            if len(self._buf) < FRAME_LENGTH:
                break

            if self._buf[4] == FRAME_TAIL:
                raw = bytes(self._buf[:FRAME_LENGTH])
                frames.append(ParsedFrame(flag=raw[2], cmd_id=raw[3], raw=raw))
                del self._buf[:FRAME_LENGTH]
            else:
                # Resynchronize past false 0xAA header without skipping an embedded 0xAA 0x55
                del self._buf[:1]

        return frames

    def reset(self) -> None:
        self._buf.clear()


@dataclass
class VoiceAnnouncerConfig:
    """Configuration for pure-logic TX/RX gating and pacing."""

    tx_cooldown_sec: float = 1.2
    rx_mute_after_tx_sec: float = 0.0
    max_queue_size: int = 6
    edge_dedup: bool = True
    enable_voice_control: bool = True


@dataclass(frozen=True)
class TxFrame:
    """Ready-to-write TX frame with metadata."""

    key: str
    flag: int
    cmd_id: int
    speech: str
    payload: bytes


@dataclass(frozen=True)
class SpeakDecision:
    """Outcome of submitting a speak key."""

    accepted: bool
    reason: str
    immediate_tx: Optional[TxFrame] = None


@dataclass(frozen=True)
class RxDecision:
    """Outcome of processing a single received UART frame."""

    flag: int
    cmd_id: int
    allowed: bool
    reason: str
    event_name: Optional[str] = None
    speech: str = ""
    raw: bytes = b""


class VoiceAnnouncerCore:
    """Pure-Python state machine managing TX dedup/pacing, RX safety whitelist, and shutdown silence."""

    def __init__(self, config: Optional[VoiceAnnouncerConfig] = None) -> None:
        self.config = config or VoiceAnnouncerConfig()
        self._parser = FrameParser()
        # Never default to NORMAL: require explicit TRANSIENT_LOCAL safety confirmation
        self._safety_state: str = "WAITING_STARTUP"
        self._fault_locked: bool = False
        self._shutting_down: bool = False
        self._last_accepted_key: Optional[str] = None
        self._last_tx_time_sec: Optional[float] = None
        self._tx_queue: Deque[TxFrame] = deque()

    @property
    def safety_state(self) -> str:
        return self._safety_state

    @property
    def fault_locked(self) -> bool:
        return self._fault_locked

    @property
    def shutting_down(self) -> bool:
        return self._shutting_down

    @property
    def pending_tx_count(self) -> int:
        return len(self._tx_queue)

    def is_motion_allowed(self) -> bool:
        """Return True only when safety_state is NORMAL and patrol is not FAULT_LOCKED."""
        return self._safety_state == "NORMAL" and not self._fault_locked

    def on_safety_state(self, state: str) -> None:
        """Update safety state from /safety/state (TRANSIENT_LOCAL)."""
        normalized = state.strip()
        if normalized:
            self._safety_state = normalized

    def on_patrol_status(self, status_text: str) -> None:
        """Read-only observation of /patrol/status strictly to track FAULT_LOCKED."""
        for token in status_text.split():
            if token.startswith("state="):
                state_val = token[len("state="):]
                self._fault_locked = state_val == "FAULT_LOCKED"
                return

    def begin_shutdown(self) -> None:
        """Enter strict silent shutdown: drop all queued TX and reject new TX."""
        self._shutting_down = True
        self._tx_queue.clear()

    def request_speak(self, raw_key: str, now_sec: float) -> SpeakDecision:
        """Validate, edge-deduplicate, and schedule or emit a TX frame."""
        if self._shutting_down:
            return SpeakDecision(accepted=False, reason="shutting_down")

        key = raw_key.strip()
        try:
            flag, cmd_id, speech = resolve_speak_key(key)
        except ValueError as exc:
            return SpeakDecision(accepted=False, reason=f"invalid_key:{exc}")

        if self.config.edge_dedup and key == self._last_accepted_key:
            return SpeakDecision(accepted=False, reason="duplicate_edge")

        self._last_accepted_key = key
        tx = TxFrame(
            key=key,
            flag=flag,
            cmd_id=cmd_id,
            speech=speech,
            payload=pack_frame(flag, cmd_id),
        )

        if self._can_transmit_now(now_sec) and not self._tx_queue:
            self._last_tx_time_sec = now_sec
            return SpeakDecision(accepted=True, reason="immediate", immediate_tx=tx)

        max_q = max(1, self.config.max_queue_size)
        if len(self._tx_queue) >= max_q:
            self._tx_queue.popleft()
        self._tx_queue.append(tx)
        return SpeakDecision(accepted=True, reason="queued")

    def tick(self, now_sec: float) -> List[TxFrame]:
        """Flush at most one queued TX frame when cooldown has elapsed."""
        if self._shutting_down:
            self._tx_queue.clear()
            return []
        if not self._tx_queue or not self._can_transmit_now(now_sec):
            return []
        tx = self._tx_queue.popleft()
        self._last_tx_time_sec = now_sec
        return [tx]

    def on_rx_bytes(self, data: bytes, now_sec: float) -> List[RxDecision]:
        """Parse incoming serial bytes and enforce safety whitelist and optional mute window."""
        frames = self._parser.feed(data)
        if self._shutting_down:
            return []

        decisions: List[RxDecision] = []
        in_mute_window = (
            self.config.rx_mute_after_tx_sec > 0.0
            and self._last_tx_time_sec is not None
            and (now_sec - self._last_tx_time_sec) < self.config.rx_mute_after_tx_sec
        )

        for frame in frames:
            if in_mute_window:
                decisions.append(
                    RxDecision(
                        flag=frame.flag,
                        cmd_id=frame.cmd_id,
                        allowed=False,
                        reason="muted_self_echo",
                        raw=frame.raw,
                    )
                )
                continue

            sys_entry = RX_SYSTEM_ENTRIES.get((frame.flag, frame.cmd_id))
            if sys_entry is not None:
                event_name, speech = sys_entry
                decisions.append(
                    RxDecision(
                        flag=frame.flag,
                        cmd_id=frame.cmd_id,
                        allowed=True,
                        reason="system_status",
                        event_name=event_name,
                        speech=speech,
                        raw=frame.raw,
                    )
                )
                continue

            if frame.flag == 0x00 and (0x00, frame.cmd_id) in VERIFIED_TX_ENTRIES:
                speech = VERIFIED_TX_ENTRIES[(0x00, frame.cmd_id)]
                if not self.config.enable_voice_control:
                    decisions.append(
                        RxDecision(
                            flag=frame.flag,
                            cmd_id=frame.cmd_id,
                            allowed=False,
                            reason="voice_control_disabled",
                            speech=speech,
                            raw=frame.raw,
                        )
                    )
                    continue

                if frame.cmd_id in RX_QUERY_EVENTS:
                    decisions.append(
                        RxDecision(
                            flag=frame.flag,
                            cmd_id=frame.cmd_id,
                            allowed=True,
                            reason="query_ok",
                            event_name=RX_QUERY_EVENTS[frame.cmd_id],
                            speech=speech,
                            raw=frame.raw,
                        )
                    )
                    continue

                if not self.is_motion_allowed():
                    decisions.append(
                        RxDecision(
                            flag=frame.flag,
                            cmd_id=frame.cmd_id,
                            allowed=False,
                            reason=(
                                f"blocked_by_safety(safety_state={self._safety_state},"
                                f"fault_locked={self._fault_locked})"
                            ),
                            speech=speech,
                            raw=frame.raw,
                        )
                    )
                    continue

                event_name = RX_COMMAND_EVENTS.get(
                    frame.cmd_id, f"cmd:0x00:0x{frame.cmd_id:02X}"
                )
                decisions.append(
                    RxDecision(
                        flag=frame.flag,
                        cmd_id=frame.cmd_id,
                        allowed=True,
                        reason="safety_ok",
                        event_name=event_name,
                        speech=speech,
                        raw=frame.raw,
                    )
                )
                continue

            decisions.append(
                RxDecision(
                    flag=frame.flag,
                    cmd_id=frame.cmd_id,
                    allowed=False,
                    reason="unverified_or_unknown_frame",
                    raw=frame.raw,
                )
            )

        return decisions

    def _can_transmit_now(self, now_sec: float) -> bool:
        if self._last_tx_time_sec is None:
            return True
        return (now_sec - self._last_tx_time_sec) >= max(0.0, self.config.tx_cooldown_sec)
