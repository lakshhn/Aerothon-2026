"""
manual_rpi/tests/test_empirical_challenger_m1.py
=================================================
Empirical verification and adversarial stress-testing harness for Milestone 1:
Core Protocol & Configuration (manual_rpi/config.py).

Covers:
1. RateLimiter: 10,000+ rapid timestamps, held key debounce, inter-key guard,
   emergency stop instantaneous override, multithreaded stress, jitter tolerance.
2. SequenceCounter & SequenceDeduplicator: 16-bit circular rollover, extreme
   packet reordering, burst duplicates, sequence wraparounds (65534->65535->0->1),
   radio link timeout reset, concurrent threads.
3. 3-Tier Key Resolver: Comprehensive coverage of Tier 1 (NumLock ON/OFF keysyms & VKs),
   Tier 2 (named function keys, navigation), Tier 3 (ASCII chars), Shift+F11 handling,
   and aviation vs vertical layout mode toggles.
"""

import math
import random
import threading
import time
from typing import List, Optional

import manual_rpi.config as cfg


# Mock key helper class for simulating various keyboard listener event shapes
class MockKey:
    def __init__(
        self,
        vk: Optional[int] = None,
        name: Optional[str] = None,
        char: Optional[str] = None,
    ) -> None:
        self.vk = vk
        self.name = name
        self.char = char

    def __repr__(self) -> str:
        return f"MockKey(vk={self.vk}, name={self.name!r}, char={self.char!r})"


# ==============================================================================
# PART 1: RATELIMITER EMPIRICAL STRESS TESTS (10,000+ TIMESTAMPS)
# ==============================================================================

class TestRateLimiterEmpiricalStress:
    """Stress tests and verifies RateLimiter timing drift, lockout, and rate violations."""

    def test_held_key_10000_rapid_timestamps(self):
        """Simulate 10,000 rapid timestamps on held identical key at 1000 Hz.
        Verifies:
        - Exactly 5 Hz max throughput (0.20s interval).
        - No timing drift over 10 seconds.
        - Zero rate violations (no interval < 0.20s - 1e-5).
        - No lockouts.
        """
        limiter = cfg.RateLimiter(debounce_interval_s=0.20, guard_interval_s=0.05)
        cmd = cfg.CMD_FORWARD

        dt_step = 0.001  # 1ms step = 1000 Hz repeat rate
        num_steps = 10000
        start_time = 100.0

        allowed_timestamps: List[float] = []
        rejected_count = 0

        for i in range(num_steps):
            now = start_time + i * dt_step
            if limiter.allow(cmd, now=now):
                allowed_timestamps.append(now)
            else:
                rejected_count += 1

        # Total duration = 9.999 seconds
        # At 5 Hz, expected accepts = 1 + floor(9.999 / 0.20) = 1 + 49 = 50 or 51
        expected_accepts = 1 + int(math.floor((num_steps - 1) * dt_step / 0.20))
        assert len(allowed_timestamps) == expected_accepts, (
            f"Expected {expected_accepts} allowed packets, got {len(allowed_timestamps)}"
        )
        assert rejected_count == num_steps - expected_accepts

        # Verify zero rate violations
        for i in range(1, len(allowed_timestamps)):
            interval = allowed_timestamps[i] - allowed_timestamps[i - 1]
            assert interval >= (0.20 - 1e-5), (
                f"Rate violation at index {i}: interval {interval:.6f}s < 0.20s"
            )
            # Check maximum jitter is within single step (1ms)
            assert interval <= 0.201, f"Unexpected drift at index {i}: interval {interval:.6f}s"

    def test_random_jitter_10000_timestamps(self):
        """Simulate 10,000 timestamps with Poisson/random jitter intervals (0.1ms to 50ms).
        Verifies no rate violation occurs under irregular typematic auto-repeat.
        """
        random.seed(42)
        limiter = cfg.RateLimiter(debounce_interval_s=0.20, guard_interval_s=0.05)
        cmd = cfg.CMD_CLIMB

        now = 50.0
        allowed_timestamps: List[float] = []

        for _ in range(10000):
            # Random delta between 0.1ms and 50ms
            delta = random.uniform(0.0001, 0.05)
            now += delta
            if limiter.allow(cmd, now=now):
                allowed_timestamps.append(now)

        assert len(allowed_timestamps) > 0
        for i in range(1, len(allowed_timestamps)):
            interval = allowed_timestamps[i] - allowed_timestamps[i - 1]
            assert interval >= (0.20 - 1e-5), (
                f"Jitter rate violation: interval {interval:.6f}s < 0.20s"
            )

    def test_alternating_keys_10000_timestamps(self):
        """Simulate 10,000 rapid alternating key events (A, B, A, B) at 100 Hz.
        Verifies:
        - 50ms guard gap is strictly enforced between alternating keys.
        - Zero rate violations (no interval < 0.05s - 1e-5).
        """
        limiter = cfg.RateLimiter(debounce_interval_s=0.20, guard_interval_s=0.05)
        cmd_a = cfg.CMD_LEFT
        cmd_b = cfg.CMD_RIGHT

        dt_step = 0.01  # 10ms
        num_steps = 10000
        now = 1000.0

        allowed_events: List[tuple[int, float]] = []

        for i in range(num_steps):
            cmd = cmd_a if (i % 2 == 0) else cmd_b
            now += dt_step
            if limiter.allow(cmd, now=now):
                allowed_events.append((cmd, now))

        assert len(allowed_events) > 0
        for i in range(1, len(allowed_events)):
            prev_cmd, prev_t = allowed_events[i - 1]
            curr_cmd, curr_t = allowed_events[i]
            interval = curr_t - prev_t

            if curr_cmd != prev_cmd:
                assert interval >= (0.05 - 1e-5), (
                    f"Inter-key guard violation: interval {interval:.6f}s < 0.05s"
                )
            else:
                assert interval >= (0.20 - 1e-5), (
                    f"Same-key debounce violation: interval {interval:.6f}s < 0.20s"
                )

    def test_emergency_stop_instant_override_burst(self):
        """Simulate 1,000 emergency stop commands injected 0.1ms after directional commands.
        Verifies:
        - CMD_STOP_HOVER is never delayed or throttled by prior directional commands.
        - Zero lockout probability for emergency stop.
        """
        limiter = cfg.RateLimiter()

        now = 200.0
        for _ in range(1000):
            # Fire directional command
            assert limiter.allow(cfg.CMD_FORWARD, now=now) is True

            # Fire CMD_STOP_HOVER 0.1ms later
            now += 0.0001
            assert limiter.allow(cfg.CMD_STOP_HOVER, now=now) is True, (
                "Emergency stop was blocked by rate limiter!"
            )

            # Advance time past debounce to repeat
            now += 0.25

    def test_multithreaded_concurrent_rate_limiting(self):
        """Simulate 10 concurrent threads hammering RateLimiter for 10,000 total calls.
        Verifies thread safety, no deadlock, and lock integrity.
        """
        limiter = cfg.RateLimiter(debounce_interval_s=0.05, guard_interval_s=0.02)
        total_calls_per_thread = 1000
        num_threads = 10

        allowed_count = [0]
        lock = threading.Lock()

        def worker_task(thread_id: int):
            cmd = cfg.CMD_FORWARD if (thread_id % 2 == 0) else cfg.CMD_BACKWARD
            local_allowed = 0
            for _ in range(total_calls_per_thread):
                # Use current monotonic time
                if limiter.allow(cmd):
                    local_allowed += 1
                time.sleep(0.0001)  # 0.1ms yield
            with lock:
                allowed_count[0] += local_allowed

        threads = [threading.Thread(target=worker_task, args=(i,)) for i in range(num_threads)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=10.0)

        assert allowed_count[0] > 0
        assert limiter.last_cmd in (cfg.CMD_FORWARD, cfg.CMD_BACKWARD)

    def test_clock_anomaly_and_recovery(self):
        """Test non-monotonic timestamps (clock jumps backward) and recovery."""
        limiter = cfg.RateLimiter(debounce_interval_s=0.20)

        # Normal call at t=100.0
        assert limiter.allow(cfg.CMD_FORWARD, now=100.0) is True

        # Timestamp jumps backwards to t=95.0
        assert limiter.allow(cfg.CMD_FORWARD, now=95.0) is False

        # Timestamp advances forward past previous last_send (t=100.21)
        assert limiter.allow(cfg.CMD_FORWARD, now=100.21) is True


# ==============================================================================
# PART 2: SEQUENCECOUNTER & SEQUENCEDEDUPLICATOR EMPIRICAL STRESS TESTS
# ==============================================================================

class TestSequenceEmpiricalStress:
    """Stress tests 16-bit sequence counter rollover, deduplication, and link timeouts."""

    def test_sequence_counter_rollover_boundaries(self):
        """Verify SequenceCounter rolls over cleanly: 65534 -> 65535 -> 0 -> 1 -> 2."""
        sc = cfg.SequenceCounter(start=65534)
        assert sc.current == 65534

        assert sc.next_seq() == 65535
        assert sc.current == 65535

        assert sc.next_seq() == 0
        assert sc.current == 0

        assert sc.next_seq() == 1
        assert sc.current == 1

        assert sc.next_seq() == 2
        assert sc.current == 2

    def test_sequence_counter_100k_thread_safety(self):
        """Run 100,000 increments across 10 threads to verify modulo and atomic increments."""
        sc = cfg.SequenceCounter(start=0)
        num_threads = 10
        increments_per_thread = 10000

        def increment_worker():
            for _ in range(increments_per_thread):
                val = sc.next_seq()
                assert 0 <= val <= 65535

        threads = [threading.Thread(target=increment_worker) for _ in range(num_threads)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=10.0)

        expected = (num_threads * increments_per_thread) & 65535
        assert sc.current == expected

    def test_deduplicator_sequence_wraparound(self):
        """Verify SequenceDeduplicator accepts rollover across 65534 -> 65535 -> 0 -> 1 -> 2."""
        dedup = cfg.SequenceDeduplicator(reset_timeout_s=2.0)
        t = 10.0

        assert dedup.is_new_packet(65534, now=t) is True
        assert dedup.is_new_packet(65535, now=t + 0.1) is True
        assert dedup.is_new_packet(0, now=t + 0.2) is True
        assert dedup.is_new_packet(1, now=t + 0.3) is True
        assert dedup.is_new_packet(2, now=t + 0.4) is True

        # Now test that old/stale packets from before wrap are rejected
        assert dedup.is_new_packet(65535, now=t + 0.5) is False
        assert dedup.is_new_packet(0, now=t + 0.5) is False
        assert dedup.is_new_packet(1, now=t + 0.5) is False
        assert dedup.is_new_packet(2, now=t + 0.5) is False  # Duplicate

    def test_deduplicator_burst_duplicates(self):
        """Simulate 10,000 packets where each sequence number is repeated 10 times in bursts.
        Verifies exactly 1 in 10 is accepted and 9 in 10 are dropped.
        """
        dedup = cfg.SequenceDeduplicator()
        now = 100.0

        accepted_count = 0
        duplicate_count = 0

        for seq in range(1000):
            norm_seq = seq & 65535
            for _ in range(10):
                now += 0.001
                if dedup.is_new_packet(norm_seq, now=now):
                    accepted_count += 1
                else:
                    duplicate_count += 1

        assert accepted_count == 1000
        assert duplicate_count == 9000

    def test_deduplicator_extreme_reordering_and_window_boundaries(self):
        """Test extreme packet reordering and exact window boundary:
        - diff == 0 -> duplicate
        - diff in [1, 32767] -> accepted forward
        - diff in [32768, 65535] -> rejected stale
        """
        dedup = cfg.SequenceDeduplicator(reset_timeout_s=10.0)
        t = 1.0

        # Baseline packet seq=1000
        assert dedup.is_new_packet(1000, now=t) is True

        # Immediate duplicate -> False
        assert dedup.is_new_packet(1000, now=t + 0.01) is False

        # Older packet seq=999 (diff = 65535) -> False
        assert dedup.is_new_packet(999, now=t + 0.02) is False

        # Older packet seq=100 (diff = 64636) -> False
        assert dedup.is_new_packet(100, now=t + 0.03) is False

        # Forward jump within window (+32767) -> True
        # Target = (1000 + 32767) = 33767
        assert dedup.is_new_packet(33767, now=t + 0.04) is True

        # Now target=33767. Jump +32768 (half window exactly) -> diff = 32768 -> False
        ambiguous_seq = (33767 + 32768) & 65535
        assert dedup.is_new_packet(ambiguous_seq, now=t + 0.05) is False

        # Jump +1 forward from 33767 -> 33768 -> True
        assert dedup.is_new_packet(33768, now=t + 0.06) is True

    def test_deduplicator_link_timeout_reset(self):
        """Verify that link silence exceeding reset_timeout_s resets tracking state."""
        dedup = cfg.SequenceDeduplicator(reset_timeout_s=2.0)
        t = 100.0

        assert dedup.is_new_packet(5000, now=t) is True

        # Stale packet 1 second later -> False
        assert dedup.is_new_packet(4000, now=t + 1.0) is False

        # Gap of 2.5 seconds (> 2.0s reset timeout) -> should accept even lower seq
        assert dedup.is_new_packet(4000, now=t + 3.5) is True
        assert dedup.last_seq == 4000

    def test_deduplicator_float_and_edge_inputs(self):
        """Verify MAVLink float representation for sequence number (COMMAND_LONG param7)."""
        dedup = cfg.SequenceDeduplicator()
        t = 1.0

        assert dedup.is_new_packet(65535.0, now=t) is True
        assert dedup.is_new_packet(0.0, now=t + 0.1) is True
        assert dedup.is_new_packet(1.0, now=t + 0.2) is True


# ==============================================================================
# PART 3: 3-TIER KEY RESOLUTION COMPREHENSIVE MATRIX
# ==============================================================================

class TestKeyResolutionEmpiricalMatrix:
    """Verifies resolve_key_event across all key combinations, modifiers, and layouts."""

    def test_tier1_all_virtual_keys_numlock_on(self):
        """Verify all X11 keysyms with NumLock ON (0xFFB0-0xFFB9, add, subtract, etc.)."""
        # Num 8 -> Forward
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_8)) == cfg.CMD_FORWARD
        # Num 2 -> Backward
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_2)) == cfg.CMD_BACKWARD
        # Num 4 -> Left
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_4)) == cfg.CMD_LEFT
        # Num 6 -> Right
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_6)) == cfg.CMD_RIGHT
        # Num 9, Add (+) -> Climb
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_9)) == cfg.CMD_CLIMB
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_ADD)) == cfg.CMD_CLIMB
        # Num 7, Subtract (-) -> Descend
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_7)) == cfg.CMD_DESCEND
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_SUBTRACT)) == cfg.CMD_DESCEND
        # Num 1 -> Yaw Left
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_1)) == cfg.CMD_YAW_LEFT
        # Num 3 -> Yaw Right (default aviation)
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_3)) == cfg.CMD_YAW_RIGHT
        # Num 5, Enter -> Stop Hover
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_5)) == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_ENTER)) == cfg.CMD_STOP_HOVER
        # Divide (/) -> Toggle Stealth
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_DIVIDE)) == cfg.CMD_TOGGLE_STEALTH
        # Decimal (.) -> QR Lock
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_DECIMAL)) == cfg.CMD_QR_LOCK
        # Num 0 -> Payload Drop
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_0)) == cfg.CMD_PAYLOAD_DROP
        # Multiply (*) -> Land
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_MULTIPLY)) == cfg.CMD_LAND

    def test_tier1_all_virtual_keys_numlock_off(self):
        """Verify all X11 keypad keysyms with NumLock OFF (0xFF95-0xFF9F)."""
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_UP)) == cfg.CMD_FORWARD
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_DOWN)) == cfg.CMD_BACKWARD
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_LEFT)) == cfg.CMD_LEFT
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_RIGHT)) == cfg.CMD_RIGHT
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_PRIOR)) == cfg.CMD_CLIMB
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_HOME)) == cfg.CMD_DESCEND
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_END)) == cfg.CMD_YAW_LEFT
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_NEXT)) == cfg.CMD_YAW_RIGHT
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_BEGIN)) == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_INSERT)) == cfg.CMD_PAYLOAD_DROP
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_DELETE)) == cfg.CMD_QR_LOCK

    def test_tier1_windows_evdev_vk_codes(self):
        """Verify Windows / Evdev Virtual Keycodes (96 - 111)."""
        vk_expected = {
            cfg.VK_NUMPAD8: cfg.CMD_FORWARD,
            cfg.VK_NUMPAD2: cfg.CMD_BACKWARD,
            cfg.VK_NUMPAD4: cfg.CMD_LEFT,
            cfg.VK_NUMPAD6: cfg.CMD_RIGHT,
            cfg.VK_NUMPAD9: cfg.CMD_CLIMB,
            cfg.VK_ADD: cfg.CMD_CLIMB,
            cfg.VK_NUMPAD7: cfg.CMD_DESCEND,
            cfg.VK_SUBTRACT: cfg.CMD_DESCEND,
            cfg.VK_NUMPAD1: cfg.CMD_YAW_LEFT,
            cfg.VK_NUMPAD3: cfg.CMD_YAW_RIGHT,
            cfg.VK_NUMPAD5: cfg.CMD_STOP_HOVER,
            cfg.VK_DIVIDE: cfg.CMD_TOGGLE_STEALTH,
            cfg.VK_DECIMAL: cfg.CMD_QR_LOCK,
            cfg.VK_NUMPAD0: cfg.CMD_PAYLOAD_DROP,
            cfg.VK_MULTIPLY: cfg.CMD_LAND,
        }
        for vk_code, expected_cmd in vk_expected.items():
            assert cfg.resolve_key_event(MockKey(vk=vk_code)) == expected_cmd

    def test_tier2_all_named_keys(self):
        """Verify all laptop named keys in KEY_MAP_TIER2_NAMED."""
        named_expected = {
            "f1": cfg.CMD_YAW_LEFT,
            "f2": cfg.CMD_YAW_RIGHT,
            "f3": cfg.CMD_CLIMB,
            "f4": cfg.CMD_DESCEND,
            "page_up": cfg.CMD_CLIMB,
            "pageup": cfg.CMD_CLIMB,
            "page_down": cfg.CMD_DESCEND,
            "pagedown": cfg.CMD_DESCEND,
            "f5": cfg.CMD_TOGGLE_STEALTH,
            "kp_divide": cfg.CMD_TOGGLE_STEALTH,
            "f9": cfg.CMD_FORWARD,
            "f10": cfg.CMD_BACKWARD,
            "f11": cfg.CMD_LEFT,
            "f6": cfg.CMD_LAND,
            "f7": cfg.CMD_QR_LOCK,
            "f8": cfg.CMD_SKIP_PHASE,
            "f12": cfg.CMD_PAYLOAD_DROP,
            "space": cfg.CMD_STOP_HOVER,
            "pause": cfg.CMD_STOP_HOVER,
            "enter": cfg.CMD_STOP_HOVER,
            "return": cfg.CMD_STOP_HOVER,
            "begin": cfg.CMD_STOP_HOVER,
        }
        for key_name, expected_cmd in named_expected.items():
            assert cfg.resolve_key_event(MockKey(name=key_name)) == expected_cmd
            # Also test string inputs
            assert cfg.resolve_key_event(key_name) == expected_cmd
            assert cfg.resolve_key_event(f"Key.{key_name}") == expected_cmd

    def test_tier3_all_ascii_characters_via_key_objects(self):
        """Verify all 20 ASCII characters in KEY_MAP_TIER3_CHAR when presented via key.char attribute."""
        char_expected = {
            "8": cfg.CMD_FORWARD,
            "2": cfg.CMD_BACKWARD,
            "4": cfg.CMD_LEFT,
            "6": cfg.CMD_RIGHT,
            "9": cfg.CMD_CLIMB,
            "7": cfg.CMD_DESCEND,
            "1": cfg.CMD_YAW_LEFT,
            "3": cfg.CMD_YAW_RIGHT,
            "5": cfg.CMD_STOP_HOVER,
            " ": cfg.CMD_STOP_HOVER,
            "\r": cfg.CMD_STOP_HOVER,
            "\n": cfg.CMD_STOP_HOVER,
            "/": cfg.CMD_TOGGLE_STEALTH,
            "`": cfg.CMD_TOGGLE_STEALTH,
            "~": cfg.CMD_TOGGLE_STEALTH,
            "+": cfg.CMD_CLIMB,
            "-": cfg.CMD_DESCEND,
            "0": cfg.CMD_PAYLOAD_DROP,
            ".": cfg.CMD_QR_LOCK,
            "*": cfg.CMD_LAND,
        }
        for char, expected_cmd in char_expected.items():
            assert cfg.resolve_key_event(MockKey(char=char)) == expected_cmd

    def test_tier3_non_whitespace_direct_strings(self):
        """Verify direct non-whitespace string characters resolve correctly."""
        non_whitespace_expected = {
            "8": cfg.CMD_FORWARD,
            "2": cfg.CMD_BACKWARD,
            "4": cfg.CMD_LEFT,
            "6": cfg.CMD_RIGHT,
            "9": cfg.CMD_CLIMB,
            "7": cfg.CMD_DESCEND,
            "1": cfg.CMD_YAW_LEFT,
            "3": cfg.CMD_YAW_RIGHT,
            "5": cfg.CMD_STOP_HOVER,
            "/": cfg.CMD_TOGGLE_STEALTH,
            "`": cfg.CMD_TOGGLE_STEALTH,
            "~": cfg.CMD_TOGGLE_STEALTH,
            "+": cfg.CMD_CLIMB,
            "-": cfg.CMD_DESCEND,
            "0": cfg.CMD_PAYLOAD_DROP,
            ".": cfg.CMD_QR_LOCK,
            "*": cfg.CMD_LAND,
        }
        for char, expected_cmd in non_whitespace_expected.items():
            assert cfg.resolve_key_event(char) == expected_cmd

    def test_tier3_whitespace_string_stripping_vulnerability(self):
        """Empirical Challenge finding:
        Direct raw string literal ' ' (space) returns None because config.py line 621 calls key.strip(),
        which strips ' ' to '' (length 0).
        However, named 'space' string, 'Key.space', ord(' ') (32), and MockKey(char=' ') all resolve to CMD_STOP_HOVER.
        """
        # Working paths for space:
        assert cfg.resolve_key_event("space") == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event("Key.space") == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event(MockKey(char=" ")) == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event(MockKey(name="space")) == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event(32) == cfg.CMD_STOP_HOVER

        # Patched path: raw string " " resolves to CMD_STOP_HOVER
        raw_space_result = cfg.resolve_key_event(" ")
        assert raw_space_result == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event("\r") == cfg.CMD_STOP_HOVER
        assert cfg.resolve_key_event("\n") == cfg.CMD_STOP_HOVER

    def test_shift_f11_resolution(self):
        """Verify Shift+F11 resolves to CMD_RIGHT and unshifted F11 resolves to CMD_LEFT."""
        # Unshifted F11 -> CMD_LEFT
        assert cfg.resolve_key_event(MockKey(name="f11"), shift_pressed=False) == cfg.CMD_LEFT
        assert cfg.resolve_key_event("f11", shift_pressed=False) == cfg.CMD_LEFT
        assert cfg.resolve_key_event("Key.f11", shift_pressed=False) == cfg.CMD_LEFT

        # Shift+F11 -> CMD_RIGHT
        assert cfg.resolve_key_event(MockKey(name="f11"), shift_pressed=True) == cfg.CMD_RIGHT
        assert cfg.resolve_key_event("f11", shift_pressed=True) == cfg.CMD_RIGHT
        assert cfg.resolve_key_event("Key.f11", shift_pressed=True) == cfg.CMD_RIGHT

        # Shift with other keys should NOT change their mapping unexpectedly
        assert cfg.resolve_key_event(MockKey(name="f9"), shift_pressed=True) == cfg.CMD_FORWARD
        assert cfg.resolve_key_event(MockKey(name="f10"), shift_pressed=True) == cfg.CMD_BACKWARD
        assert cfg.resolve_key_event(MockKey(name="space"), shift_pressed=True) == cfg.CMD_STOP_HOVER

    def test_dual_layout_modes(self):
        """Verify aviation vs vertical layout mode toggles for Num 3."""
        # In aviation mode (default): Num 3 is Yaw Right
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_3), layout_mode="aviation") == cfg.CMD_YAW_RIGHT
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_NEXT), layout_mode="aviation") == cfg.CMD_YAW_RIGHT
        assert cfg.resolve_key_event(MockKey(vk=cfg.VK_NUMPAD3), layout_mode="aviation") == cfg.CMD_YAW_RIGHT
        assert cfg.resolve_key_event(MockKey(char="3"), layout_mode="aviation") == cfg.CMD_YAW_RIGHT
        assert cfg.resolve_key_event("3", layout_mode="aviation") == cfg.CMD_YAW_RIGHT

        # In vertical mode: Num 3 is Descend
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_3), layout_mode="vertical") == cfg.CMD_DESCEND
        assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_NEXT), layout_mode="vertical") == cfg.CMD_DESCEND
        assert cfg.resolve_key_event(MockKey(vk=cfg.VK_NUMPAD3), layout_mode="vertical") == cfg.CMD_DESCEND
        assert cfg.resolve_key_event(MockKey(char="3"), layout_mode="vertical") == cfg.CMD_DESCEND
        assert cfg.resolve_key_event("3", layout_mode="vertical") == cfg.CMD_DESCEND

        # Other keys remain invariant between modes
        for mode in ("aviation", "vertical"):
            assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_7), layout_mode=mode) == cfg.CMD_DESCEND
            assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_9), layout_mode=mode) == cfg.CMD_CLIMB
            assert cfg.resolve_key_event(MockKey(vk=cfg.XK_KP_1), layout_mode=mode) == cfg.CMD_YAW_LEFT

    def test_unmapped_and_invalid_inputs(self):
        """Verify unmapped keys and edge-case inputs return None without throwing exceptions."""
        assert cfg.resolve_key_event(None) is None
        assert cfg.resolve_key_event(MockKey()) is None
        assert cfg.resolve_key_event(MockKey(name="unknown_key")) is None
        assert cfg.resolve_key_event(MockKey(vk=99999)) is None
        assert cfg.resolve_key_event(MockKey(char="q")) is None
        assert cfg.resolve_key_event("Key.caps_lock") is None
        assert cfg.resolve_key_event("escape") is None
        assert cfg.resolve_key_event(12345) is None
