#!/usr/bin/env python3
"""Ground Failsafe Hotkey Daemon – Discrete Mission Override for QGroundControl.

Runs in the background on the operator laptop.
Listens for global keyboard shortcuts even when QGroundControl (QGC) has full window
focus, and injects discrete MAVLink override commands into QGC's MAVLink Forwarding
link (UDP 127.0.0.1:14550) to the drone.

When the --pi5 flag is supplied, a SECOND MAVLink connection is opened directly to the
Pi5 companion computer's GroundCmdReceiver (default port 14551).  The same
COMMAND_LONG + NAMED_VALUE_INT packets are sent on BOTH channels simultaneously.
No STATUSTEXT or QGC-visible messages are ever sent on the Pi5 channel.

Keys are mapped to dual layouts (Function keys F7-F12 and NumPad keys):
  - F8  / NumPad 5 : Force Next Phase (skip stuck scan/corridor)
  - F9  / NumPad 8 : Nudge Forward (+1.0m)
  - F10 / NumPad 2 : Nudge Backward (-1.0m)
  - F11 / NumPad 4 : Nudge Left (-0.5m)
  - Shift+F11 / NumPad 6 : Nudge Right (+0.5m)
  - PageUp / NumPad 9 : Nudge Altitude Up (+0.5m)
  - PageDown / NumPad 3 : Nudge Altitude Down (-0.5m)
  - Pause / NumPad 0 : Smooth Hold / Resume Autonomy
  - F12 / NumPad 7 : Force Payload Delivery
  - F7  / NumPad . : Force QR Lock / Verification

Modes:
  1. Default Background: Runs quietly in background terminal.
  2. Kernel Hook (sudo): Reads direct from /dev/input for 100% Wayland capture.
  3. Mini Floating HUD (--gui): Spawns a tiny, stealth, always-on-top click bar over QGC.
"""

import sys
import time
import os
import argparse
import subprocess
import threading

# If launched under sudo, ensure invoking user's local site-packages (pymavlink, etc.) are accessible
if os.environ.get("SUDO_USER"):
    import pwd
    try:
        user_home = pwd.getpwnam(os.environ["SUDO_USER"]).pw_dir
        py_ver = f"python{sys.version_info.major}.{sys.version_info.minor}"
        user_site = os.path.join(user_home, ".local", "lib", py_ver, "site-packages")
        if os.path.isdir(user_site) and user_site not in sys.path:
            sys.path.insert(0, user_site)
    except Exception:
        pass

# Enforce MAVLink 2.0 protocol for modern autopilots and QGC
os.environ["MAVLINK20"] = "1"

# Action Codes
ACTION_SKIP_PHASE     = 1
ACTION_NUDGE_FWD      = 2
ACTION_NUDGE_BACK     = 3
ACTION_NUDGE_LEFT     = 4
ACTION_NUDGE_RIGHT    = 5
ACTION_NUDGE_UP       = 6
ACTION_NUDGE_DOWN     = 7
ACTION_HOLD_RESUME    = 8
ACTION_FORCE_DELIVERY = 9
ACTION_FORCE_QR_LOCK  = 10

ACTION_DESCRIPTIONS = {
    ACTION_SKIP_PHASE:     ("SKIP_PHASE",     "Force next autonomous mission phase", 0.0),
    ACTION_NUDGE_FWD:      ("NUDGE_FWD",      "Nudge forward +1.0m", 1.0),
    ACTION_NUDGE_BACK:     ("NUDGE_BACK",     "Nudge backward -1.0m", 1.0),
    ACTION_NUDGE_LEFT:     ("NUDGE_LEFT",     "Nudge left -0.5m", 0.5),
    ACTION_NUDGE_RIGHT:    ("NUDGE_RIGHT",    "Nudge right +0.5m", 0.5),
    ACTION_NUDGE_UP:       ("NUDGE_UP",       "Nudge altitude +0.5m", 0.5),
    ACTION_NUDGE_DOWN:     ("NUDGE_DOWN",     "Nudge altitude -0.5m", 0.5),
    ACTION_HOLD_RESUME:    ("HOLD_RESUME",    "Toggle autonomous hold/resume", 0.0),
    ACTION_FORCE_DELIVERY: ("FORCE_DELIVERY", "Trigger precision payload delivery", 0.0),
    ACTION_FORCE_QR_LOCK:  ("FORCE_QR_LOCK",  "Force QR pattern lock/match", 0.0),
}


class MavlinkSender:
    """Sends MAVLink override commands to QGC and optionally to the Pi5 companion computer.

    When pi5_url is provided, every action is sent on TWO independent MAVLink
    connections:
        1. target_url  — QGC / telemetry radio (existing pipeline)
        2. pi5_url     — Pi5 GroundCmdReceiver direct channel (silent, no QGC logs)
    """

    def __init__(self, target_url="udpout:127.0.0.1:14550", sysid=1, compid=190,
                 pi5_url=None):
        """
        Args:
            target_url: Primary MAVLink destination (QGC forwarding port).
            sysid:      MAVLink source system ID.
            compid:     MAVLink source component ID.
            pi5_url:    Optional direct URL for Pi5 companion computer
                        (e.g. 'udpout:192.168.1.100:14551').  When set, override
                        packets are sent here in addition to target_url.
                        NO STATUSTEXT is ever sent on this channel.
        """
        self.target_url = target_url
        self.sysid = sysid
        self.compid = compid
        self.pi5_url = pi5_url
        self.master = None
        self.pi5_master = None  # Second connection to Pi5 GroundCmdReceiver
        self._running = False
        self._hb_thread = None
        self.cmd_count = 0
        self.last_cmd = "None"
        self.last_cmd_time = "Never"
        self._init_connection()
        if pi5_url:
            self._init_pi5_connection()

    def _init_connection(self):
        try:
            from pymavlink import mavutil
            self.master = mavutil.mavlink_connection(
                self.target_url,
                source_system=self.sysid,
                source_component=self.compid,
            )
            print(f"[MAVLINK] Connected to {self.target_url} (sysid={self.sysid}, compid={self.compid})", flush=True)
            self._start_heartbeat_loop()
        except Exception as e:
            print(f"[MAVLINK] ERROR: Failed to connect to {self.target_url}: {e}", flush=True)
            self.master = None

    def _init_pi5_connection(self):
        """Open a second MAVLink UDP-out connection directly to the Pi5 GroundCmdReceiver.

        This channel is used exclusively for sending override COMMAND_LONG +
        NAMED_VALUE_INT packets.  STATUSTEXT is NEVER sent on this channel —
        doing so would bypass QGC and print garbage to the Pi5 terminal.
        """
        if not self.pi5_url:
            return
        try:
            from pymavlink import mavutil
            url = self.pi5_url
            # Normalise: accept bare "IP:PORT" shorthand → full pymavlink URL
            if not any(url.startswith(p) for p in ("udp", "tcp", "/dev", "serial")):
                url = f"udpout:{url}"
            self.pi5_master = mavutil.mavlink_connection(
                url,
                source_system=self.sysid,
                source_component=self.compid,
            )
            print(
                f"[MAVLINK PI5] Direct channel open → {url} "
                f"(sysid={self.sysid}, compid={self.compid})",
                flush=True,
            )
        except Exception as exc:
            print(
                f"[MAVLINK PI5] WARNING: Failed to open Pi5 channel {self.pi5_url}: {exc}",
                flush=True,
            )
            self.pi5_master = None

    def _start_heartbeat_loop(self):
        """Start a steady 1Hz heartbeat in the background."""
        if self._running:
            return
        self._running = True

        def _hb_worker():
            from pymavlink import mavutil
            while self._running:
                if self.master:
                    try:
                        self.master.mav.heartbeat_send(
                            mavutil.mavlink.MAV_TYPE_GCS,  # Type GCS (6) - does not trigger "mission computer lost"
                            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                            0, 0, 0
                        )
                    except Exception:
                        pass
                time.sleep(1.0)

        self._hb_thread = threading.Thread(target=_hb_worker, daemon=True, name="HotkeyHeartbeat")
        self._hb_thread.start()

    def send_heartbeat(self):
        """Send an immediate heartbeat."""
        if self.master is None:
            return
        try:
            from pymavlink import mavutil
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
        except Exception:
            pass

    def send_action(self, action_code: int):
        """Dispatches COMMAND_LONG and NAMED_VALUE_INT override packets to drone.

        Sends on TWO channels when pi5_url is configured:
            1. Primary (QGC / telemetry radio) — existing pipeline
            2. Pi5 direct channel              — reaches GroundCmdReceiver silently

        Zero STATUSTEXT / logs sent to QGC — feedback is printed to laptop terminal only.
        """
        if action_code not in ACTION_DESCRIPTIONS:
            return

        name, desc, param_val = ACTION_DESCRIPTIONS[action_code]
        timestamp_str = time.strftime("%H:%M:%S")
        self.cmd_count += 1
        self.last_cmd = f"{name} ({desc})"
        self.last_cmd_time = timestamp_str

        # Show in laptop terminal only — never forwarded to QGC
        pi5_indicator = f"  + Pi5 direct ({self.pi5_url})" if self.pi5_master else ""
        print("\n" + "=" * 64, flush=True)
        print(f"  [LAST CMD SENT] >>> {name} <<<  ({desc})", flush=True)
        print(f"  Time: {timestamp_str}  |  Total Sent: {self.cmd_count}", flush=True)
        print(f"  Status: Dispatched via MAVLink (0 logs sent to QGC){pi5_indicator}", flush=True)
        print("=" * 64 + "\n", flush=True)

        # Ensure primary connection is alive
        if self.master is None:
            self._init_connection()
            if self.master is None:
                print(f"[MAVLINK] Cannot send action {name}: primary connection offline.", flush=True)
                # Fall through — still try Pi5 channel if available

        # Helper: send the two override packets on a given mavlink connection
        def _send_override_packets(mav_conn, channel_label: str):
            try:
                # 1. COMMAND_LONG (command=31010 / MAV_CMD_USER_1)
                mav_conn.mav.command_long_send(
                    1,      # target_system (aircraft / Pi5 sees this)
                    191,    # target_component (MAV_COMP_ID_ONBOARD_COMPUTER)
                    31010,  # MAV_CMD_USER_1
                    0,      # confirmation
                    float(action_code),
                    float(param_val),
                    0.0, 0.0, 0.0, 0.0, 0.0
                )
                # 2. NAMED_VALUE_INT ("OVERRIDE" = action_code) — secondary confirmation
                time_boot_ms = int(time.time() * 1000) & 0xFFFFFFFF
                mav_conn.mav.named_value_int_send(
                    time_boot_ms,
                    b"OVERRIDE\x00\x00",
                    int(action_code)
                )
            except Exception as exc:
                print(f"[MAVLINK {channel_label}] Transmission error: {exc}", flush=True)
                return False
            return True

        # ---- Primary channel (QGC / telemetry radio) ----
        if self.master is not None:
            self.send_heartbeat()
            ok = _send_override_packets(self.master, "PRIMARY")
            if not ok:
                self.master = None

        # ---- Pi5 direct channel (silent — GroundCmdReceiver on companion computer) ----
        if self.pi5_master is not None:
            ok = _send_override_packets(self.pi5_master, "PI5")
            if not ok:
                # Attempt reconnect on next action
                try:
                    self.pi5_master.close()
                except Exception:
                    pass
                self.pi5_master = None
                print("[MAVLINK PI5] Channel dropped — will attempt reconnect on next action.", flush=True)
        elif self.pi5_url:
            # Retry connection if URL was specified but connection failed earlier
            self._init_pi5_connection()
            if self.pi5_master is not None:
                _send_override_packets(self.pi5_master, "PI5")

    def close(self):
        """Stop background heartbeat loop and close all MAVLink sockets."""
        self._running = False
        if self._hb_thread and self._hb_thread.is_alive():
            self._hb_thread.join(timeout=0.5)
        if self.master:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = None
        # Close Pi5 direct channel if open
        if self.pi5_master:
            try:
                self.pi5_master.close()
            except Exception:
                pass
            self.pi5_master = None


def notify_user(title: str, message: str):
    """Silent stub - all command feedback is printed strictly to laptop terminal only."""
    pass


def run_pynput_listener(sender: MavlinkSender):
    """Global hotkey listener using pynput."""
    from pynput import keyboard

    key_actions = {
        keyboard.Key.f8:        ACTION_SKIP_PHASE,
        keyboard.Key.f9:        ACTION_NUDGE_FWD,
        keyboard.Key.f10:       ACTION_NUDGE_BACK,
        keyboard.Key.f11:       ACTION_NUDGE_LEFT,
        keyboard.Key.page_up:   ACTION_NUDGE_UP,
        keyboard.Key.page_down: ACTION_NUDGE_DOWN,
        keyboard.Key.pause:     ACTION_HOLD_RESUME,
        keyboard.Key.f12:       ACTION_FORCE_DELIVERY,
        keyboard.Key.f7:        ACTION_FORCE_QR_LOCK,
    }

    char_actions = {
        '5': ACTION_SKIP_PHASE,
        '8': ACTION_NUDGE_FWD,
        '2': ACTION_NUDGE_BACK,
        '4': ACTION_NUDGE_LEFT,
        '6': ACTION_NUDGE_RIGHT,
        '9': ACTION_NUDGE_UP,
        '3': ACTION_NUDGE_DOWN,
        '0': ACTION_HOLD_RESUME,
        '7': ACTION_FORCE_DELIVERY,
        '.': ACTION_FORCE_QR_LOCK,
    }

    shift_pressed = False

    def on_press(key):
        nonlocal shift_pressed
        if key in (keyboard.Key.shift, keyboard.Key.shift_r):
            shift_pressed = True
            return

        action = None
        if key in key_actions:
            if key == keyboard.Key.f11 and shift_pressed:
                action = ACTION_NUDGE_RIGHT
            else:
                action = key_actions[key]
        elif hasattr(key, 'char') and key.char in char_actions:
            action = char_actions[key.char]
        elif hasattr(key, 'vk') and 96 <= key.vk <= 110:
            numpad_vk_map = {
                101: ACTION_SKIP_PHASE,     # NumPad 5
                104: ACTION_NUDGE_FWD,      # NumPad 8
                98:  ACTION_NUDGE_BACK,     # NumPad 2
                100: ACTION_NUDGE_LEFT,     # NumPad 4
                102: ACTION_NUDGE_RIGHT,    # NumPad 6
                105: ACTION_NUDGE_UP,       # NumPad 9
                99:  ACTION_NUDGE_DOWN,     # NumPad 3
                96:  ACTION_HOLD_RESUME,    # NumPad 0
                103: ACTION_FORCE_DELIVERY, # NumPad 7
                110: ACTION_FORCE_QR_LOCK,  # NumPad .
            }
            action = numpad_vk_map.get(key.vk)

        if action:
            sender.send_action(action)
            name, desc, _ = ACTION_DESCRIPTIONS[action]
            notify_user("Failsafe Triggered", f"{name}: {desc}")

    def on_release(key):
        nonlocal shift_pressed
        if key in (keyboard.Key.shift, keyboard.Key.shift_r):
            shift_pressed = False

    print("\n[READY] Global Hotkey Listener ACTIVE (pynput engine).")
    print("  Focus on QGroundControl. Hotkeys will trigger anywhere on this system.\n", flush=True)

    with keyboard.Listener(on_press=on_press, on_release=on_release) as listener:
        listener.join()


def run_evdev_listener(sender: MavlinkSender):
    """Direct Linux kernel input listener via evdev (100% immune to Wayland isolation)."""
    import evdev
    from evdev import ecodes

    devices = [evdev.InputDevice(path) for path in evdev.list_devices()]
    kb_devs = [d for d in devices if any(k in d.name.lower() for k in ("keyboard", "kbd", "at translated"))]

    if not kb_devs:
        print("[EVDEV] No hardware keyboard accessible. Falling back to pynput...", flush=True)
        return run_pynput_listener(sender)

    print(f"[EVDEV] Hooked {len(kb_devs)} hardware keyboard device(s):", flush=True)
    for d in kb_devs:
        print(f"  - {d.name} ({d.path})", flush=True)

    ev_map = {
        ecodes.KEY_F8:        ACTION_SKIP_PHASE,
        ecodes.KEY_F9:        ACTION_NUDGE_FWD,
        ecodes.KEY_F10:       ACTION_NUDGE_BACK,
        ecodes.KEY_F11:       ACTION_NUDGE_LEFT,
        ecodes.KEY_F12:       ACTION_FORCE_DELIVERY,
        ecodes.KEY_F7:        ACTION_FORCE_QR_LOCK,
        ecodes.KEY_PAGEUP:    ACTION_NUDGE_UP,
        ecodes.KEY_PAGEDOWN:  ACTION_NUDGE_DOWN,
        ecodes.KEY_PAUSE:     ACTION_HOLD_RESUME,
        ecodes.KEY_KP5:       ACTION_SKIP_PHASE,
        ecodes.KEY_KP8:       ACTION_NUDGE_FWD,
        ecodes.KEY_KP2:       ACTION_NUDGE_BACK,
        ecodes.KEY_KP4:       ACTION_NUDGE_LEFT,
        ecodes.KEY_KP6:       ACTION_NUDGE_RIGHT,
        ecodes.KEY_KP9:       ACTION_NUDGE_UP,
        ecodes.KEY_KP3:       ACTION_NUDGE_DOWN,
        ecodes.KEY_KP0:       ACTION_HOLD_RESUME,
        ecodes.KEY_KP7:       ACTION_FORCE_DELIVERY,
        ecodes.KEY_KPDOT:     ACTION_FORCE_QR_LOCK,
    }

    import select
    dev_map = {d.fd: d for d in kb_devs}
    shift_down = False

    print("\n[READY] Kernel Hardware Keyboard Hook ACTIVE (evdev).")
    print("  Focus on QGroundControl. Hotkeys will trigger in ALL apps & Wayland.\n", flush=True)

    while True:
        r, _, _ = select.select(dev_map.keys(), [], [])
        for fd in r:
            dev = dev_map[fd]
            for ev in dev.read():
                if ev.type == ecodes.EV_KEY:
                    if ev.code in (ecodes.KEY_LEFTSHIFT, ecodes.KEY_RIGHTSHIFT):
                        shift_down = (ev.value != 0)
                    elif ev.value == 1:  # Key down
                        if ev.code in ev_map:
                            action = ev_map[ev.code]
                            if ev.code == ecodes.KEY_F11 and shift_down:
                                action = ACTION_NUDGE_RIGHT
                            sender.send_action(action)
                            name, desc, _ = ACTION_DESCRIPTIONS[action]
                            notify_user("Failsafe Triggered", f"{name}: {desc}")


def run_gui_hud(sender: MavlinkSender):
    """Sleek, transparent, always-on-top floating HUD bar that sits directly over QGC."""
    import tkinter as tk

    root = tk.Tk()
    root.title("Failsafe HUD")
    root.attributes('-topmost', True)
    root.resizable(False, False)
    root.configure(bg="#1a1a1a")

    # Position at top right
    root.geometry("+300+10")

    lbl = tk.Label(root, text=" FAILSAFE: ", fg="#aaaaaa", bg="#1a1a1a", font=("Sans", 9, "bold"))
    lbl.pack(side=tk.LEFT, padx=4)

    buttons = [
        ("F8: Skip Phase", ACTION_SKIP_PHASE, "#2b5797"),
        ("F9: +1m Fwd",    ACTION_NUDGE_FWD,  "#1e7145"),
        ("F10: -1m Back",  ACTION_NUDGE_BACK, "#3e3e42"),
        ("F11: Left",      ACTION_NUDGE_LEFT, "#3e3e42"),
        ("PgUp: +0.5m",    ACTION_NUDGE_UP,   "#3e3e42"),
        ("Pause: Hold",    ACTION_HOLD_RESUME,"#b91d47"),
        ("F12: Deliver",   ACTION_FORCE_DELIVERY, "#d18c00"),
    ]

    for text, action_code, color in buttons:
        btn = tk.Button(
            root, text=text, font=("Sans", 8, "bold"),
            bg=color, fg="white", activebackground="#ffffff", activeforeground="#000000",
            relief=tk.FLAT, padx=6, pady=2,
            command=lambda a=action_code: (sender.send_action(a), notify_user("Failsafe", ACTION_DESCRIPTIONS[a][0]))
        )
        btn.pack(side=tk.LEFT, padx=2, pady=3)

    # Also bind keyboard keys to this root
    def on_key(event):
        key_map = {
            'F8': ACTION_SKIP_PHASE,
            'F9': ACTION_NUDGE_FWD,
            'F10': ACTION_NUDGE_BACK,
            'F11': ACTION_NUDGE_LEFT,
            'F12': ACTION_FORCE_DELIVERY,
            'Prior': ACTION_NUDGE_UP,
            'Next': ACTION_NUDGE_DOWN,
            'Pause': ACTION_HOLD_RESUME,
        }
        if event.keysym in key_map:
            act = key_map[event.keysym]
            sender.send_action(act)
            notify_user("Failsafe", ACTION_DESCRIPTIONS[act][0])

    root.bind("<Key>", on_key)

    # Start pynput in background thread alongside GUI
    threading.Thread(target=lambda: run_pynput_listener(sender), daemon=True).start()

    print("[HUD] Floating Always-On-Top Mini Bar launched.", flush=True)
    root.mainloop()


def print_cheatsheet():
    """Prints the key binding cheat sheet."""
    print("=" * 68)
    print("      QGC GROUND FAILSAFE HOTKEY REFERENCE CHEAT SHEET")
    print("=" * 68)
    print(f" {'KEY SHORTCUT':<16} | {'NUMPAD':<8} | {'ACTION':<14} | {'DESCRIPTION'}")
    print("-" * 68)
    print(f" {'F8':<16} | {'Num 5':<8} | {'SKIP_PHASE':<14} | Force next autonomous phase")
    print(f" {'F9':<16} | {'Num 8':<8} | {'NUDGE_FWD':<14} | Nudge forward +1.0m")
    print(f" {'F10':<16} | {'Num 2':<8} | {'NUDGE_BACK':<14} | Nudge backward -1.0m")
    print(f" {'F11':<16} | {'Num 4':<8} | {'NUDGE_LEFT':<14} | Nudge left -0.5m")
    print(f" {'Shift+F11':<16} | {'Num 6':<8} | {'NUDGE_RIGHT':<14} | Nudge right +0.5m")
    print(f" {'PageUp':<16} | {'Num 9':<8} | {'NUDGE_UP':<14} | Nudge altitude +0.5m")
    print(f" {'PageDown':<16} | {'Num 3':<8} | {'NUDGE_DOWN':<14} | Nudge altitude -0.5m")
    print(f" {'Pause/Break':<16} | {'Num 0':<8} | {'HOLD_RESUME':<14} | Smooth hold / resume position")
    print(f" {'F12':<16} | {'Num 7':<8} | {'DELIVER':<14} | Trigger precision delivery")
    print(f" {'F7':<16} | {'Num .':<8} | {'QR_LOCK':<14} | Force QR reference lock/match")
    print("=" * 68)
    print(" * Note: Drone stays strictly in OFFBOARD mode — zero manual mode hints.")
    print("=" * 68)


def main():
    parser = argparse.ArgumentParser(description="Ground Failsafe Hotkey Daemon for QGroundControl")
    parser.add_argument("--target", type=str, default="udpout:127.0.0.1:14550",
                        help="Target MAVLink URL (default: udpout:127.0.0.1:14550 for QGC Forwarding)")
    parser.add_argument("--sysid", type=int, default=1, help="MAVLink system ID (default: 1 to match vehicle)")
    parser.add_argument("--compid", type=int, default=190, help="MAVLink component ID (default: 190)")
    parser.add_argument("--gui", action="store_true", help="Launch sleek, floating always-on-top HUD mini bar over QGC")
    parser.add_argument("--cheatsheet", action="store_true", help="Print key cheat sheet and exit")
    parser.add_argument(
        "--pi5", type=str, default=None, metavar="IP:PORT",
        help=(
            "IP:Port of Pi5 companion computer's GroundCmdReceiver "
            "(e.g. 192.168.1.100:14551).  When set, override commands are sent "
            "DIRECTLY to the Pi5 in addition to the primary QGC channel.  "
            "No STATUSTEXT or QGC-visible messages are produced on this channel.  "
            "Omit the 'udpout:' prefix — it is added automatically."
        ),
    )
    args = parser.parse_args()

    print_cheatsheet()
    if args.cheatsheet:
        return

    # Build Pi5 URL if provided
    pi5_url = None
    if args.pi5:
        raw = args.pi5.strip()
        pi5_url = raw if raw.startswith("udpout:") else f"udpout:{raw}"
        print(f"[CONFIG] Pi5 direct channel enabled → {pi5_url}", flush=True)

    sender = MavlinkSender(
        target_url=args.target,
        sysid=args.sysid,
        compid=args.compid,
        pi5_url=pi5_url,
    )

    try:
        if args.gui:
            run_gui_hud(sender)
        elif os.geteuid() == 0:
            # If running as root / sudo, use direct kernel evdev hook (100% Wayland capture)
            run_evdev_listener(sender)
        else:
            # Regular user background daemon
            run_pynput_listener(sender)
    except KeyboardInterrupt:
        print("\n[STOP] Hotkey daemon stopped by operator.", flush=True)
    finally:
        sender.close()


if __name__ == "__main__":
    main()
