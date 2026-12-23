"""Unit tests for voice_announcer protocol codec, dedup, safety whitelist, and shutdown silence."""

import pytest

from voice_announcer.protocol import (
    RX_SYSTEM_ENTRIES,
    SEMANTIC_SPEAK_KEYS,
    VERIFIED_TX_ENTRIES,
    FrameParser,
    VoiceAnnouncerConfig,
    VoiceAnnouncerCore,
    format_frame_hex,
    pack_frame,
    resolve_speak_key,
)


def test_verified_table_counts_and_dual_namespace():
    count_00 = sum(1 for flg, _ in VERIFIED_TX_ENTRIES if flg == 0x00)
    count_ff = sum(1 for flg, _ in VERIFIED_TX_ENTRIES if flg == 0xFF)
    assert count_00 == 72
    assert count_ff == 28
    assert len(RX_SYSTEM_ENTRIES) == 2

    # Same ID 0x3D has independent semantics across 0x00 and 0xFF
    assert VERIFIED_TX_ENTRIES[(0x00, 0x3D)] == "开始颜色分拣"
    assert VERIFIED_TX_ENTRIES[(0xFF, 0x3D)] == "这是红色"


def test_pack_and_resolve_core_keys():
    expected = {
        "startup_ready": "AA 55 FF 58 FB",
        "go_p1": "AA 55 00 13 FB",
        "go_p2": "AA 55 00 14 FB",
        "go_p3": "AA 55 00 15 FB",
        "go_p4": "AA 55 00 20 FB",
        "go_home": "AA 55 00 21 FB",
        "alarm": "AA 55 00 26 FB",
        "completed": "AA 55 00 38 FB",
        "light_off": "AA 55 00 0A FB",
        "stop": "AA 55 00 01 FB",
    }
    for key, hex_str in expected.items():
        flag, cmd_id, _ = resolve_speak_key(key)
        assert format_frame_hex(pack_frame(flag, cmd_id)) == hex_str

    assert set(SEMANTIC_SPEAK_KEYS.keys()).issuperset(expected.keys())

    with pytest.raises(ValueError):
        pack_frame(-1, 0)
    with pytest.raises(ValueError):
        pack_frame(0, 256)
    with pytest.raises(ValueError):
        resolve_speak_key("nonexistent_key")
    # Unverified raw frame must be rejected by whitelist
    with pytest.raises(ValueError):
        resolve_speak_key("raw:ff:01")
    with pytest.raises(ValueError):
        resolve_speak_key("raw:00:fe")


def test_frame_parser_split_garbage_and_concatenation():
    parser = FrameParser()

    # Partial header + garbage + bad tail embedding a valid frame
    f1 = pack_frame(0x03, 0x00)
    f2 = pack_frame(0x00, 0x13)
    f3 = pack_frame(0x02, 0x6F)

    assert parser.feed(b"\x12\xaa") == []
    assert parser.feed(b"\x55\x03\x00") == []
    out = parser.feed(b"\xfb")
    assert len(out) == 1 and out[0].raw == f1

    # False frame with bad tail followed immediately by concatenated valid frames
    stream = b"\x00\xaa\x55\x00\x01\x99" + f2 + f3
    # Note: bytes after AA 55 00 01 99 do not contain AA 55 until f2
    out2 = parser.feed(stream)
    assert [fr.raw for fr in out2] == [f2, f3]

    # False AA 55 whose payload itself starts another AA 55 frame
    nested = b"\xaa\x55\xaa\x55\x00\x13\xfb"
    out3 = parser.feed(nested)
    assert len(out3) == 1 and out3[0].raw == f2


def test_tx_edge_dedup_and_cooldown_queue():
    core = VoiceAnnouncerCore(VoiceAnnouncerConfig(tx_cooldown_sec=1.5, edge_dedup=True))

    # First alarm fires immediately
    d1 = core.request_speak("alarm", now_sec=10.0)
    assert d1.accepted and d1.immediate_tx is not None
    assert d1.immediate_tx.payload == pack_frame(0x00, 0x26)

    # Repeated alarm is edge-deduplicated (even after cooldown)
    d2 = core.request_speak("alarm", now_sec=10.2)
    assert not d2.accepted and d2.reason == "duplicate_edge"
    d3 = core.request_speak("alarm", now_sec=20.0)
    assert not d3.accepted and d3.reason == "duplicate_edge"

    # Unlocking with light_off clears the edge, and respects cooldown
    d4 = core.request_speak("light_off", now_sec=20.1)
    assert d4.accepted and d4.immediate_tx is not None

    # Another alarm within cooldown is queued, then flushed at +1.5s
    d5 = core.request_speak("alarm", now_sec=20.5)
    assert d5.accepted and d5.immediate_tx is None and core.pending_tx_count == 1

    assert core.tick(now_sec=21.0) == []
    flushed = core.tick(now_sec=21.6)
    assert len(flushed) == 1 and flushed[0].key == "alarm"
    assert core.pending_tx_count == 0


def test_rx_safety_whitelist_blocks_all_five_unsafe_states():
    core = VoiceAnnouncerCore(VoiceAnnouncerConfig(enable_voice_control=True))
    go_p1_rx = pack_frame(0x00, 0x13)
    stop_rx = pack_frame(0x00, 0x01)
    wakeup_rx = pack_frame(0x03, 0x00)
    sleep_rx = pack_frame(0x02, 0x6F)

    # 1. Initial state before receiving /safety/state must be WAITING_STARTUP (never NORMAL)
    assert core.safety_state == "WAITING_STARTUP"
    assert not core.is_motion_allowed()

    # 2. Check all 4 non-NORMAL /safety/state values
    for unsafe_state in ("WAITING_STARTUP", "FAULT", "RECOVERING", "DRIFT_HOLD"):
        core.on_safety_state(unsafe_state)
        res = core.on_rx_bytes(go_p1_rx + stop_rx, now_sec=1.0)
        assert len(res) == 2
        assert all((not r.allowed and r.event_name is None) for r in res)

    # 3. Check 5th state: NORMAL safety_state but patrol is FAULT_LOCKED
    core.on_safety_state("NORMAL")
    core.on_patrol_status("state=FAULT_LOCKED wp=[2/4:wp_2_down] fault=stuck_timeout")
    assert not core.is_motion_allowed()
    res_locked = core.on_rx_bytes(go_p1_rx, now_sec=2.0)
    assert len(res_locked) == 1
    assert not res_locked[0].allowed and res_locked[0].event_name is None

    # System wakeup/sleep still pass through even when locked
    sys_res = core.on_rx_bytes(wakeup_rx + sleep_rx, now_sec=2.5)
    assert [r.event_name for r in sys_res] == ["wakeup", "sleep"]

    # 4. Unlocked (NORMAL + NAVIGATING) -> motion command allowed
    core.on_patrol_status("state=NAVIGATING wp=[2/4:wp_2_down] fault=none")
    assert core.is_motion_allowed()
    ok_res = core.on_rx_bytes(go_p1_rx, now_sec=3.0)
    assert len(ok_res) == 1
    assert ok_res[0].allowed and ok_res[0].event_name == "cmd:go_p1"


def test_rx_mute_after_tx_window():
    go_p1_rx = pack_frame(0x00, 0x13)

    # Default mute=0.0 allows immediate RX
    core_no_mute = VoiceAnnouncerCore(VoiceAnnouncerConfig(rx_mute_after_tx_sec=0.0))
    core_no_mute.on_safety_state("NORMAL")
    core_no_mute.request_speak("startup_ready", now_sec=10.0)
    r0 = core_no_mute.on_rx_bytes(go_p1_rx, now_sec=10.2)
    assert len(r0) == 1 and r0[0].allowed

    # With mute=2.0s, RX inside window is suppressed, outside window passes
    core_mute = VoiceAnnouncerCore(VoiceAnnouncerConfig(rx_mute_after_tx_sec=2.0))
    core_mute.on_safety_state("NORMAL")
    core_mute.request_speak("startup_ready", now_sec=10.0)
    r1 = core_mute.on_rx_bytes(go_p1_rx, now_sec=11.0)
    assert len(r1) == 1 and not r1[0].allowed and r1[0].reason == "muted_self_echo"
    r2 = core_mute.on_rx_bytes(go_p1_rx, now_sec=12.1)
    assert len(r2) == 1 and r2[0].allowed and r2[0].event_name == "cmd:go_p1"


def test_shutdown_strictly_zero_tx():
    core = VoiceAnnouncerCore(VoiceAnnouncerConfig(tx_cooldown_sec=2.0))
    d1 = core.request_speak("startup_ready", now_sec=1.0)
    assert d1.immediate_tx is not None
    # Queue light_off during cooldown
    d2 = core.request_speak("light_off", now_sec=1.2)
    assert d2.accepted and core.pending_tx_count == 1

    # OnShutdown must discard queued TX and forbid any subsequent TX (including light_off)
    core.begin_shutdown()
    assert core.shutting_down
    assert core.pending_tx_count == 0
    assert core.tick(now_sec=10.0) == []

    d3 = core.request_speak("light_off", now_sec=10.5)
    assert not d3.accepted and d3.reason == "shutting_down" and d3.immediate_tx is None


def test_rx_query_color_bypasses_motion_safety_gate():
    core = VoiceAnnouncerCore(VoiceAnnouncerConfig(enable_voice_control=True))
    # Default safety_state is WAITING_STARTUP: motion commands blocked, read-only color query allowed
    blocked_motion = core.on_rx_bytes(pack_frame(0x00, 0x13), now_sec=1.0)
    assert len(blocked_motion) == 1 and not blocked_motion[0].allowed

    query_res = core.on_rx_bytes(pack_frame(0x00, 0x3C), now_sec=1.5)
    assert len(query_res) == 1
    assert query_res[0].allowed is True
    assert query_res[0].event_name == "cmd:query_color"
    assert query_res[0].reason == "query_ok"

    # Still respects enable_voice_control=False
    disabled_core = VoiceAnnouncerCore(VoiceAnnouncerConfig(enable_voice_control=False))
    disabled_res = disabled_core.on_rx_bytes(pack_frame(0x00, 0x3C), now_sec=1.5)
    assert len(disabled_res) == 1 and not disabled_res[0].allowed

