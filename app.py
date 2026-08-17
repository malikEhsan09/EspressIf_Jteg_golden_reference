#!/usr/bin/env python3
"""
Simple Tkinter GUI to inspect an Espressif USB JTAG/Serial device.

This app focuses on:
1) Which metadata fields we can read from the USB/serial device.
2) Live serial lines coming from the wire (USB serial interface).
"""

import glob
import math
import queue
import re
import threading
from datetime import datetime
import tkinter as tk
from tkinter import filedialog, ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


COMMON_READABLE_FIELDS = [
    "USB bus number",
    "USB device address",
    "USB Vendor ID (VID)",
    "USB Product ID (PID)",
    "USB manufacturer string",
    "USB product string",
    "USB serial number string",
    "OS device path (example: /dev/ttyACM0)",
    "Serial baud rate",
    "Raw serial line bytes (hex)",
    "Decoded serial text lines",
    "Timestamp for each received line",
    "Boot logs (reset reason, boot mode)",
    "Firmware log messages (tag, level, message)",
]

LOCATION_RE = re.compile(
    r"Location:\s*([\-0-9.]+),([\-0-9.]+)\s+Altitude:\s*([\-0-9.]+)\s+"
    r"Speed:\s*([\-0-9.]+).*?Satellite\(s\):\s*(\d+)",
    re.IGNORECASE,
)
HDOP_RE = re.compile(r"HDOP[:=]\s*([0-9.]+)", re.IGNORECASE)
BITMASK_RE = re.compile(r"^[01]{8,64}$")

# Pocket SDR / NMEA conventions
MS_PER_KNOT = 0.514444  # m/s = knots * MS_PER_KNOT ; knots = m/s / MS_PER_KNOT
CSV_HEADER = "lat,lng,alt,speed_mps,hdop,satellites"


class EspDeviceGui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Espressif USB JTAG/Serial Inspector")
        self.geometry("980x620")

        self.serial_conn = None
        self.reader_thread = None
        self.stop_event = threading.Event()
        self.rx_queue = queue.Queue()
        self.packet_count = 0
        self.gnss_vars = {}
        self.csv_header = None
        self.fix_status_var = tk.StringVar(value="No fix yet")
        self.last_synth_nmea = ""
        self.has_valid_lock = False
        self.nmea_save_path = None
        self.csv_save_path = None
        self._last_fix_sample = None  # (utc_dt, lat, lng, speed_mps)
        self._csv_header_written = False
        self._last_hdop = None
        # Pocket-style 1 Hz NMEA: hold latest fix for the current emit second,
        # flush when the second rolls (avoids duplicate timestamps that
        # NMEAMotionAnalyzer collapses to the first sample only).
        self._pending_nmea = None  # dict ready for _emit_nmea_pair
        self._pending_nmea_wall_sec = None  # wall-clock "HHMMSS" for 1 Hz cadence
        # Monotonic session clock for NMEA time/date fields (NOT wall clock).
        # Wall-clock PC time concatenates overnight runs into ~60k second gaps
        # that destroy speed/accel/jerk plots. Pocket uses continuous GNSS time.
        self._nmea_epoch_index = 0  # seconds since Save/session start
        self._nmea_session_date0 = None  # datetime.date of session origin
        self._nmea_last_wall = None
        self._nmea_fp = None  # kept open while Save NMEA is active
        self._csv_fp = None  # kept open while Save CSV is active
        self._nmea_await_fresh_fix = False

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.refresh_ports()
        self.after(100, self._drain_rx_queue)

    def _build_ui(self):
        root = ttk.Frame(self, padding=12)
        root.pack(fill="both", expand=True)

        top = ttk.LabelFrame(root, text="Connection", padding=10)
        top.pack(fill="x")

        ttk.Label(top, text="Port:").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=45, state="readonly")
        self.port_combo.grid(row=0, column=1, sticky="we", padx=8)

        ttk.Button(top, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=4)

        ttk.Label(top, text="Baud:").grid(row=0, column=3, sticky="e")
        self.baud_var = tk.StringVar(value="115200")
        ttk.Entry(top, textvariable=self.baud_var, width=12).grid(row=0, column=4, padx=8)

        ttk.Button(top, text="Connect", command=self.connect).grid(row=0, column=5, padx=4)
        ttk.Button(top, text="Disconnect", command=self.disconnect).grid(row=0, column=6, padx=4)

        top.columnconfigure(1, weight=1)

        middle = ttk.Panedwindow(root, orient="horizontal")
        middle.pack(fill="both", expand=True, pady=(10, 0))

        left = ttk.LabelFrame(middle, text="What Data We Can Read", padding=10)
        middle.add(left, weight=1)

        fields_text = tk.Text(left, wrap="word", height=18)
        fields_text.pack(fill="both", expand=True)
        fields_text.insert("1.0", "\n".join(f"- {item}" for item in COMMON_READABLE_FIELDS))
        fields_text.config(state="disabled")

        right = ttk.LabelFrame(middle, text="Live Data From Wire", padding=10)
        middle.add(right, weight=2)

        info_frame = ttk.Frame(right)
        info_frame.pack(fill="x")

        self.device_info_var = tk.StringVar(value="Device: not selected")
        ttk.Label(info_frame, textvariable=self.device_info_var).pack(side="left")

        self.counter_var = tk.StringVar(value="Packets: 0")
        ttk.Label(info_frame, textvariable=self.counter_var).pack(side="right")

        gnss_frame = ttk.LabelFrame(right, text="GNSS Dashboard", padding=10)
        gnss_frame.pack(fill="x", pady=(8, 6))
        self._build_gnss_dashboard(gnss_frame)
        ttk.Label(
            right,
            textvariable=self.fix_status_var,
            foreground="#b45309",
        ).pack(anchor="w", pady=(0, 4))

        streams = ttk.Panedwindow(right, orient="horizontal")
        streams.pack(fill="both", expand=True, pady=(8, 0))

        nmea_frame = ttk.LabelFrame(streams, text="Valid NMEA Stream", padding=6)
        streams.add(nmea_frame, weight=1)
        self.nmea_text = tk.Text(nmea_frame, wrap="none", height=12)
        self.nmea_text.pack(fill="both", expand=True)

        csv_frame = ttk.LabelFrame(streams, text="Valid CSV Stream", padding=6)
        streams.add(csv_frame, weight=1)
        self.csv_text = tk.Text(csv_frame, wrap="none", height=12)
        self.csv_text.pack(fill="both", expand=True)

        save_frame = ttk.Frame(right)
        save_frame.pack(fill="x", pady=(6, 0))
        self.save_nmea_btn = ttk.Button(save_frame, text="Save NMEA", command=self.toggle_save_nmea)
        self.save_nmea_btn.pack(side="left", padx=(0, 8))
        self.save_csv_btn = ttk.Button(save_frame, text="Save CSV", command=self.toggle_save_csv)
        self.save_csv_btn.pack(side="left")

        log_frame = ttk.LabelFrame(right, text="Raw Live Log", padding=6)
        log_frame.pack(fill="both", expand=True, pady=(8, 0))
        self.log_text = tk.Text(log_frame, wrap="none", height=8)
        self.log_text.pack(fill="both", expand=True)

        scroll_y = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll_y.set)
        scroll_y.place(relx=1.0, rely=0.5, relheight=0.95, anchor="e")

        bottom = ttk.LabelFrame(root, text="Current Selected Port Metadata", padding=10)
        bottom.pack(fill="x", pady=(10, 0))

        self.meta_var = tk.StringVar(value="No port selected.")
        ttk.Label(bottom, textvariable=self.meta_var, justify="left").pack(anchor="w")

        self.port_combo.bind("<<ComboboxSelected>>", self._on_port_selected)

    def _build_gnss_dashboard(self, parent):
        # Pocket SDR style: Speed in m/s, HDOP unitless, Alt in meters.
        ordered_fields = [
            ("Lat", "Lat (°)"),
            ("Lng", "Lng (°)"),
            ("Alt", "Alt (m)"),
            ("Speed", "Speed (m/s)"),
            ("HDOP", "HDOP"),
            ("Satellites", "Satellites"),
        ]
        for idx, (key, label) in enumerate(ordered_fields):
            self.gnss_vars[key] = tk.StringVar(value="-")
            row = idx // 3
            col = (idx % 3) * 2
            ttk.Label(parent, text=f"{label}:").grid(row=row, column=col, sticky="e", padx=(0, 4), pady=2)
            ttk.Label(parent, textvariable=self.gnss_vars[key], width=14).grid(
                row=row, column=col + 1, sticky="w", padx=(0, 14), pady=2
            )

    def _set_lat_lng(self, lat: float, lng: float):
        # Pocket PVT style: 8 decimal degrees
        self.gnss_vars["Lat"].set(f"{lat:.8f}")
        self.gnss_vars["Lng"].set(f"{lng:.8f}")

    def _set_alt_m(self, alt: float):
        self.gnss_vars["Alt"].set(f"{alt:.3f}")

    def _set_speed_mps(self, speed_mps: float):
        self.gnss_vars["Speed"].set(f"{speed_mps:.3f}")

    def _set_hdop(self, hdop: float):
        self._last_hdop = hdop
        self.gnss_vars["HDOP"].set(f"{hdop:.3f}")

    def _update_gnss_from_text(self, txt_line: str):
        line = txt_line.strip()
        if BITMASK_RE.fullmatch(line):
            sat_count = line.count("1")
            if self.has_valid_lock:
                self.gnss_vars["Satellites"].set(str(sat_count))
                self.fix_status_var.set(f"Valid fix (bitmask satellites: {sat_count})")
            else:
                self.gnss_vars["Satellites"].set("0")
                self.fix_status_var.set("No valid fix (bitmask received, lock not confirmed)")
            return

        location_match = LOCATION_RE.search(txt_line)
        if location_match:
            lat_s, lng_s, alt_s, speed_s, sats_s = location_match.groups()
            sats = int(sats_s)
            if sats <= 0:
                self.has_valid_lock = False
                self.gnss_vars["Satellites"].set("0")
                self.fix_status_var.set("No valid fix (satellites = 0)")
                return

            lat = float(lat_s)
            lng = float(lng_s)
            alt = float(alt_s)
            # Espressif Location "Speed" matches Pocket display scale in km/h
            # (high-dynamic peak ~6120 equals Pocket ~6120 km/h, not m/s).
            # Convert to m/s for Pocket-compatible dashboard/CSV/NMEA pipeline.
            speed_kmh = float(speed_s)
            speed_mps = speed_kmh / 3.6

            self.has_valid_lock = True
            self.fix_status_var.set("Valid fix")
            self._set_lat_lng(lat, lng)
            self._set_alt_m(alt)
            self._set_speed_mps(speed_mps)
            self.gnss_vars["Satellites"].set(str(sats))
            # Allow NMEA emit only after a real Location update post session reset
            # (avoids writing leftover dashboard speed into a new file).
            self._nmea_await_fresh_fix = False
            self._append_derived_csv()
            self._append_derived_nmea()

        hdop_match = HDOP_RE.search(txt_line)
        if hdop_match:
            self._set_hdop(float(hdop_match.group(1)))

    def _append_derived_csv(self):
        # Pocket-style CSV: lat/lon 8 dp, alt 3 dp, speed m/s 3 dp, hdop 3 dp
        lat = self.gnss_vars["Lat"].get()
        lng = self.gnss_vars["Lng"].get()
        alt = self.gnss_vars["Alt"].get()
        speed = self.gnss_vars["Speed"].get()
        hdop = self.gnss_vars["HDOP"].get()
        sats = self.gnss_vars["Satellites"].get()
        if any(v in ("", "-", "N/A") for v in (lat, lng)):
            return

        if self.csv_save_path and not self._csv_header_written:
            self._write_stream_line("csv", CSV_HEADER)
            self._csv_header_written = True

        if self.csv_text.index("end-1c") == "1.0":
            self.csv_text.insert("end", CSV_HEADER + "\n")

        lat_f = self._as_float(lat, 0.0)
        lng_f = self._as_float(lng, 0.0)
        alt_f = self._as_float(alt, 0.0)
        speed_f = self._as_float(speed, 0.0)
        hdop_f = self._as_float(hdop, None)
        if hdop_f is None:
            hdop_f = self._last_hdop
        sats_i = int(self._as_float(sats, 0))
        hdop_out = "" if hdop_f is None else f"{hdop_f:.3f}"
        csv_line = f"{lat_f:.8f},{lng_f:.8f},{alt_f:.3f},{speed_f:.3f},{hdop_out},{sats_i}"
        self._append_stream(self.csv_text, csv_line, stream_kind="csv")

    def _reset_nmea_session_clock(self):
        """Start a continuous Pocket-like NMEA timeline at 00:00:00."""
        self._nmea_epoch_index = 0
        self._nmea_session_date0 = datetime.utcnow().date()
        self._nmea_last_wall = None
        self._pending_nmea = None
        self._pending_nmea_wall_sec = None
        self.last_synth_nmea = ""
        # Drop stale dashboard speed from a previous RF run so the first epochs
        # of a new session are not written as ~1000+ m/s then crashing to ~1 m/s.
        self._last_fix_sample = None
        self._nmea_await_fresh_fix = True
        if "Speed" in self.gnss_vars:
            self.gnss_vars["Speed"].set("0.000")

    def _nmea_time_from_epoch(self, epoch_index: int):
        """Map session-second index → (HHMMSS, DDMMYY) without wall-clock gaps."""
        from datetime import date as _date

        day0 = self._nmea_session_date0 or datetime.utcnow().date()
        total = max(0, int(epoch_index))
        days, sod = divmod(total, 86400)
        hh, rem = divmod(sod, 3600)
        mm, ss = divmod(rem, 60)
        dd = _date.fromordinal(day0.toordinal() + days)
        sec_key = f"{hh:02d}{mm:02d}{ss:02d}"
        date_str = dd.strftime("%d%m%y")
        return sec_key, date_str

    def _append_derived_nmea(self):
        """
        Pocket-SDR-compatible NMEA pair (1 Hz, unique timestamps):
          $GNRMC,... speed in knots (from m/s / 0.514444)
          $GNGGA,... alt meters .3f, hdop .3f

        Cadence follows wall-clock seconds (1 Hz). NMEA time/date fields use a
        monotonic session clock so overnight appends cannot create multi-hour
        plot gaps (wall HHMMSS/DDMMYY would).
        """
        lat = self._as_float(self.gnss_vars["Lat"].get(), None)
        lng = self._as_float(self.gnss_vars["Lng"].get(), None)
        alt = self._as_float(self.gnss_vars["Alt"].get(), None)
        sats = int(self._as_float(self.gnss_vars["Satellites"].get(), 0))
        hdop = self._as_float(self.gnss_vars["HDOP"].get(), None)
        if hdop is None:
            hdop = self._last_hdop
        speed_mps = self._as_float(self.gnss_vars["Speed"].get(), None)

        if lat is None or lng is None or sats <= 0:
            return
        if getattr(self, "_nmea_await_fresh_fix", False):
            # Wait until a Location line arrives after Save/session reset.
            return

        now = datetime.utcnow()
        if self._nmea_session_date0 is None:
            # First fix of a session: start clock without rejecting this sample.
            self._nmea_epoch_index = 0
            self._nmea_session_date0 = now.date()
            self._nmea_last_wall = None
            self._pending_nmea = None
            self._pending_nmea_wall_sec = None
            self.last_synth_nmea = ""
            self._last_fix_sample = None

        # Large wall gap → restart continuous NMEA timestamps only (keep file).
        if self._nmea_last_wall is not None:
            wall_gap = (now - self._nmea_last_wall).total_seconds()
            if wall_gap > 30.0:
                self._append_log(
                    f"[{self._ts()}] NMEA session gap {wall_gap:.0f}s — "
                    "restarting continuous timeline (avoid plot holes)"
                )
                self.flush_pending_nmea()
                self._reset_nmea_session_clock()
                return

        self._nmea_last_wall = now
        wall_sec = now.strftime("%H%M%S")
        nmea_sec, date_str = self._nmea_time_from_epoch(self._nmea_epoch_index)

        course_deg = 0.0
        loc_speed_mps = speed_mps
        if self._last_fix_sample is not None:
            prev_dt, prev_lat, prev_lng, _prev_spd = self._last_fix_sample
            dt = (now - prev_dt).total_seconds()
            if dt > 1e-3:
                dist_m = self._haversine_m(prev_lat, prev_lng, lat, lng)
                course_deg = self._bearing_deg(prev_lat, prev_lng, lat, lng)
                pos_speed = dist_m / max(dt, 1e-3)
                # Espressif Location "Speed" often holds coarse steps for several
                # seconds while lat/lon keep updating. Pocket RMC uses live PVT
                # velocity each epoch — distance/dt is the closest proxy here.
                # If Location speed is stuck at 0, we must still derive speed
                # from position deltas; otherwise we end up writing RMC
                # speed_knots as 0.00 and the motion plot collapses to zeros.
                if loc_speed_mps is None or loc_speed_mps <= 0.0:
                    # Clamp dt so high-frequency position jitter doesn't
                    # explode speed estimates when the receiver emits
                    # Location updates faster than our 1 Hz NMEA cadence.
                    dt_for_speed = max(dt, 0.2)
                    speed_mps = dist_m / max(dt_for_speed, 1e-3)
                elif 0.2 < dt < 5.0:
                    if pos_speed > loc_speed_mps * 1.25 and pos_speed > 5.0:
                        # Location lagging during high-dynamic ramp
                        speed_mps = pos_speed
                    elif loc_speed_mps > max(50.0, pos_speed * 5.0) and pos_speed < 20.0:
                        # Stale high Location after session restart / pause
                        speed_mps = pos_speed
                    else:
                        speed_mps = loc_speed_mps
                elif speed_mps is None or speed_mps <= 0.0:
                    # Generic fallback if something degenerated unexpectedly.
                    speed_mps = pos_speed

        if speed_mps is None:
            speed_mps = 0.0

        sample = {
            "now": now,
            "sec_key": nmea_sec,
            "date_str": date_str,
            "lat": lat,
            "lng": lng,
            "alt": alt,
            "sats": sats,
            "hdop": hdop,
            "speed_mps": speed_mps,
            "course_deg": course_deg,
        }

        if self._pending_nmea is not None and self._pending_nmea_wall_sec != wall_sec:
            self._emit_nmea_pair(self._pending_nmea)
            self._nmea_epoch_index += 1
            nmea_sec, date_str = self._nmea_time_from_epoch(self._nmea_epoch_index)
            sample["sec_key"] = nmea_sec
            sample["date_str"] = date_str

        self._pending_nmea = sample
        self._pending_nmea_wall_sec = wall_sec
        self._last_fix_sample = (now, lat, lng, speed_mps)

    def _emit_nmea_pair(self, sample: dict):
        """Write one Pocket-style RMC+GGA pair for a completed 1 Hz epoch."""
        speed_knots = sample["speed_mps"] / MS_PER_KNOT
        timestamp = f"{sample['sec_key']}.00"
        lat_raw, lat_hemi = self._decimal_to_nmea_lat(sample["lat"])
        lng_raw, lng_hemi = self._decimal_to_nmea_lng(sample["lng"])
        alt = sample["alt"]
        hdop = sample["hdop"]
        alt_str = f"{alt:.3f}" if alt is not None else "0.000"
        hdop_str = f"{hdop:.3f}" if hdop is not None else ""
        sats = int(sample["sats"])

        rmc_body = (
            f"GNRMC,{timestamp},A,{lat_raw},{lat_hemi},{lng_raw},{lng_hemi},"
            f"{speed_knots:.3f},{sample['course_deg']:.2f},{sample['date_str']},0.0,E,A,V"
        )
        gga_body = (
            f"GNGGA,{timestamp},{lat_raw},{lat_hemi},{lng_raw},{lng_hemi},1,"
            f"{sats:02d},{hdop_str},{alt_str},M,0.000,M,0.0,0000"
        )
        rmc_line = self._with_nmea_checksum(rmc_body)
        gga_line = self._with_nmea_checksum(gga_body)

        pair_key = f"{rmc_line}|{gga_line}"
        if pair_key == self.last_synth_nmea:
            return
        self.last_synth_nmea = pair_key

        self._append_stream(self.nmea_text, rmc_line, max_lines=500, stream_kind="nmea")
        self._append_stream(self.nmea_text, gga_line, max_lines=500, stream_kind="nmea")
        # Pocket SDR (RTKLIB writefile): fflush after every NMEA burst so
        # editors/tails see the file grow in realtime.
        if self._nmea_fp is not None:
            try:
                self._nmea_fp.flush()
            except OSError:
                pass

    def flush_pending_nmea(self):
        """Emit any buffered NMEA epoch (call on disconnect / stop-save)."""
        if self._pending_nmea is not None:
            self._emit_nmea_pair(self._pending_nmea)
            self._pending_nmea = None
            self._pending_nmea_wall_sec = None

    @staticmethod
    def _haversine_m(lat1, lon1, lat2, lon2):
        r = 6371000.0
        p1, l1, p2, l2 = map(math.radians, (lat1, lon1, lat2, lon2))
        dlat = p2 - p1
        dlon = l2 - l1
        a = math.sin(dlat / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlon / 2) ** 2
        return 2.0 * r * math.asin(math.sqrt(a))

    @staticmethod
    def _bearing_deg(lat1, lon1, lat2, lon2):
        p1, p2 = math.radians(lat1), math.radians(lat2)
        dlon = math.radians(lon2 - lon1)
        x = math.sin(dlon) * math.cos(p2)
        y = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dlon)
        return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0

    def _append_stream(self, widget: tk.Text, line: str, max_lines: int = 500, stream_kind: str = ""):
        widget.insert("end", line + "\n")
        total_lines = int(widget.index("end-1c").split(".")[0])
        if total_lines > max_lines:
            widget.delete("1.0", f"{total_lines - max_lines}.0")
        widget.see("end")
        self._write_stream_line(stream_kind, line)

    def _close_save_fp(self, kind: str):
        fp_attr = "_nmea_fp" if kind == "nmea" else "_csv_fp"
        fp = getattr(self, fp_attr, None)
        if fp is None:
            return
        try:
            fp.flush()
            fp.close()
        except OSError:
            pass
        setattr(self, fp_attr, None)

    def _open_save_fp(self, kind: str, path: str):
        """Open save file once (overwrite). Keep handle open — Pocket-style."""
        self._close_save_fp(kind)
        # Line-buffered text + explicit flush after each NMEA epoch (like
        # RTKLIB writefile's fwrite+fflush) so the .nmea file updates live.
        fp = open(path, "w", encoding="utf-8", buffering=1)
        if kind == "nmea":
            self._nmea_fp = fp
            self.nmea_save_path = path
        else:
            self._csv_fp = fp
            self.csv_save_path = path

    def toggle_save_nmea(self):
        if self.nmea_save_path:
            self.flush_pending_nmea()
            self._close_save_fp("nmea")
            self.nmea_save_path = None
            self.save_nmea_btn.config(text="Save NMEA")
            self._append_log(f"[{self._ts()}] Stopped saving NMEA")
            return
        path = filedialog.asksaveasfilename(
            title="Save NMEA Data",
            defaultextension=".nmea",
            filetypes=[("NMEA files", "*.nmea"), ("Text files", "*.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            self._open_save_fp("nmea", path)
        except OSError as exc:
            messagebox.showerror("Save failed", f"Could not open NMEA file:\n{exc}")
            return
        self._reset_nmea_session_clock()
        # Clear on-screen stream so it matches the new (truncated) file, like Pocket.
        self.nmea_text.delete("1.0", "end")
        self.save_nmea_btn.config(text="Stop Save NMEA")
        self._append_log(f"[{self._ts()}] Saving NMEA to {path} (new file / overwrite)")

    def toggle_save_csv(self):
        if self.csv_save_path:
            self._close_save_fp("csv")
            self.csv_save_path = None
            self._csv_header_written = False
            self.save_csv_btn.config(text="Save CSV")
            self._append_log(f"[{self._ts()}] Stopped saving CSV")
            return
        path = filedialog.asksaveasfilename(
            title="Save CSV Data",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("Text files", "*.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            self._open_save_fp("csv", path)
        except OSError as exc:
            messagebox.showerror("Save failed", f"Could not open CSV file:\n{exc}")
            return
        self._csv_header_written = False
        self.csv_text.delete("1.0", "end")
        self.save_csv_btn.config(text="Stop Save CSV")
        self._append_log(f"[{self._ts()}] Saving CSV to {path} (new file / overwrite)")

    def _write_stream_line(self, stream_kind: str, line: str):
        if stream_kind == "nmea":
            fp = self._nmea_fp
        elif stream_kind == "csv":
            fp = self._csv_fp
        else:
            return
        if fp is None:
            return
        try:
            fp.write(line + "\n")
            # Match Pocket/RTKLIB: make each line visible on disk immediately.
            fp.flush()
        except OSError as exc:
            if stream_kind == "nmea":
                self._close_save_fp("nmea")
                self.nmea_save_path = None
                self.save_nmea_btn.config(text="Save NMEA")
            else:
                self._close_save_fp("csv")
                self.csv_save_path = None
                self._csv_header_written = False
                self.save_csv_btn.config(text="Save CSV")
            messagebox.showerror("Save failed", f"Could not write {stream_kind.upper()} file:\n{exc}")

    def _with_nmea_checksum(self, nmea_body: str) -> str:
        checksum = 0
        for ch in nmea_body:
            checksum ^= ord(ch)
        return f"${nmea_body}*{checksum:02X}"

    def _as_float(self, value, default=None):
        try:
            return float(value)
        except (TypeError, ValueError):
            return default

    def _parse_nmea_and_update(self, txt_line: str) -> bool:
        if not txt_line.startswith("$"):
            return False
        line = txt_line.strip()
        parts = line.split(",")
        if not parts:
            return False

        talker_type = parts[0]
        msg_type = talker_type[-3:]

        if msg_type == "RMC" and len(parts) > 7:
            status = parts[2] if len(parts) > 2 else ""
            if status != "A":
                self.has_valid_lock = False
                self.fix_status_var.set("No valid fix (RMC status not A)")
                return False
            self.has_valid_lock = True
            lat = self._nmea_to_decimal(parts[3], parts[4] if len(parts) > 4 else "")
            lng = self._nmea_to_decimal(parts[5], parts[6] if len(parts) > 6 else "")
            speed_knots = self._as_float(parts[7], 0.0)
            if lat is None or lng is None:
                return False
            self._set_lat_lng(lat, lng)
            # Pocket: dashboard speed is m/s
            self._set_speed_mps(speed_knots * MS_PER_KNOT)
            self._append_stream(self.nmea_text, line, stream_kind="nmea")
            self.fix_status_var.set("Valid fix (NMEA)")
            return True

        if msg_type == "GGA" and len(parts) > 9:
            fix_quality = int(parts[6] or "0")
            if fix_quality <= 0:
                self.has_valid_lock = False
                self.gnss_vars["Satellites"].set("0")
                self.fix_status_var.set("No valid fix (GGA quality = 0)")
                return False
            self.has_valid_lock = True
            lat = self._nmea_to_decimal(parts[2], parts[3])
            lng = self._nmea_to_decimal(parts[4], parts[5])
            sats = int(parts[7] or "0")
            hdop = self._as_float(parts[8], None)
            alt = self._as_float(parts[9], None)
            if lat is None or lng is None:
                return False
            self._set_lat_lng(lat, lng)
            self.gnss_vars["Satellites"].set(str(sats))
            if hdop is not None:
                self._set_hdop(hdop)
            if alt is not None:
                self._set_alt_m(alt)
            self._append_stream(self.nmea_text, line, stream_kind="nmea")
            self.fix_status_var.set("Valid fix (NMEA)")
            return True

        if msg_type == "GSA" and len(parts) > 16:
            hdop = parts[16] if len(parts) > 16 else ""
            hdop_val = self._as_float(hdop, None)
            if hdop_val is not None and hdop_val > 0:
                self._set_hdop(hdop_val)
                self._append_stream(self.nmea_text, line, stream_kind="nmea")
                self.fix_status_var.set("Valid fix (NMEA)")
                return True
            return False

        return False

    def _parse_csv_and_update(self, txt_line: str) -> bool:
        if txt_line.startswith("$"):
            return False
        if "," not in txt_line:
            return False

        line = txt_line.strip()
        parts = [p.strip() for p in line.split(",")]
        if not parts:
            return False

        lower_parts = [p.lower() for p in parts]
        if {"lat", "lng", "alt"}.issubset(set(lower_parts)) and (
            "speed" in lower_parts or "speed_mps" in lower_parts
        ):
            self.csv_header = lower_parts
            return False

        if self.csv_header and len(parts) == len(self.csv_header):
            row = dict(zip(self.csv_header, parts))
            lat = self._as_float(row.get("lat"))
            lng = self._as_float(row.get("lng"))
            sats = int(self._as_float(row.get("satellites"), 0))
            if lat is None or lng is None or sats <= 0:
                self.has_valid_lock = False
                self.gnss_vars["Satellites"].set("0")
                self.fix_status_var.set("No valid fix (CSV satellites = 0)")
                return False
            self.has_valid_lock = True
            self._set_lat_lng(lat, lng)
            if row.get("alt"):
                self._set_alt_m(self._as_float(row.get("alt"), 0.0))
            speed_key = "speed_mps" if "speed_mps" in row else "speed"
            if row.get(speed_key):
                self._set_speed_mps(self._as_float(row.get(speed_key), 0.0))
            if row.get("hdop"):
                self._set_hdop(self._as_float(row.get("hdop"), 0.0))
            self.gnss_vars["Satellites"].set(str(sats))
            self._append_stream(self.csv_text, line, stream_kind="csv")
            self.fix_status_var.set("Valid fix (CSV)")
            return True

        # positional CSV: lat,lng,alt,speed_mps,hdop,satellites
        lat = self._as_float(parts[0])
        lng = self._as_float(parts[1]) if len(parts) > 1 else None
        if lat is None or lng is None:
            return False
        sats = int(self._as_float(parts[5], 0)) if len(parts) > 5 else 0
        if sats <= 0:
            self.has_valid_lock = False
            self.gnss_vars["Satellites"].set("0")
            self.fix_status_var.set("No valid fix (CSV satellites = 0)")
            return False
        self.has_valid_lock = True
        self._set_lat_lng(lat, lng)
        if len(parts) > 2:
            self._set_alt_m(self._as_float(parts[2], 0.0))
        if len(parts) > 3:
            self._set_speed_mps(self._as_float(parts[3], 0.0))
        if len(parts) > 4 and parts[4] != "":
            self._set_hdop(self._as_float(parts[4], 0.0))
        self.gnss_vars["Satellites"].set(str(sats))
        self._append_stream(self.csv_text, line, stream_kind="csv")
        self.fix_status_var.set("Valid fix (CSV)")
        return True

    def _nmea_to_decimal(self, raw_value: str, hemi: str):
        if not raw_value:
            return None
        num = self._as_float(raw_value)
        if num is None:
            return None
        degrees = int(num / 100)
        minutes = num - (degrees * 100)
        decimal = degrees + (minutes / 60.0)
        hemi = (hemi or "").upper()
        if hemi in ("S", "W"):
            decimal *= -1
        return decimal

    def _decimal_to_nmea_lat(self, value: float):
        hemi = "N" if value >= 0 else "S"
        abs_val = abs(value)
        degrees = int(abs_val)
        minutes = (abs_val - degrees) * 60.0
        # Match higher-precision style used in nmsea.nmea
        return f"{degrees:02d}{minutes:010.7f}", hemi

    def _decimal_to_nmea_lng(self, value: float):
        hemi = "E" if value >= 0 else "W"
        abs_val = abs(value)
        degrees = int(abs_val)
        minutes = (abs_val - degrees) * 60.0
        return f"{degrees:03d}{minutes:010.7f}", hemi

    def refresh_ports(self):
        ports = []
        if list_ports is not None:
            ports = list(list_ports.comports())

        entries = [f"{p.device}  |  {p.description}" for p in ports]
        known_paths = {p.device for p in ports}
        # Fallback: expose tty nodes even when USB metadata is unavailable.
        fallback_paths = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
        for path in fallback_paths:
            if path not in known_paths:
                entries.append(f"{path}  |  serial device")

        self.port_combo["values"] = entries
        if entries:
            self.port_combo.current(0)
            self._on_port_selected()
        else:
            if list_ports is None:
                self.meta_var.set("pyserial not installed. Install with: pip install pyserial")
            else:
                self.meta_var.set("No serial ports found.")

    def _selected_device_path(self):
        selected = self.port_var.get()
        if not selected:
            return None
        return selected.split("  |  ")[0].strip()

    def _selected_port_obj(self):
        if list_ports is None:
            return None
        device_path = self._selected_device_path()
        if not device_path:
            return None
        for p in list_ports.comports():
            if p.device == device_path:
                return p
        return None

    def _on_port_selected(self, _event=None):
        device_path = self._selected_device_path()
        p = self._selected_port_obj()
        if not p and not device_path:
            self.meta_var.set("No valid port selected.")
            self.device_info_var.set("Device: not selected")
            return

        if p:
            self.device_info_var.set(f"Device: {p.device}")
            text = (
                f"Path: {p.device}\n"
                f"Description: {p.description}\n"
                f"HWID: {p.hwid}\n"
                f"VID: {hex(p.vid) if p.vid else 'N/A'}\n"
                f"PID: {hex(p.pid) if p.pid else 'N/A'}\n"
                f"Manufacturer: {p.manufacturer or 'N/A'}\n"
                f"Product: {p.product or 'N/A'}\n"
                f"Serial Number: {p.serial_number or 'N/A'}"
            )
        else:
            self.device_info_var.set(f"Device: {device_path}")
            text = (
                f"Path: {device_path}\n"
                "Description: serial device\n"
                "HWID: N/A\n"
                "VID: N/A\n"
                "PID: N/A\n"
                "Manufacturer: N/A\n"
                "Product: N/A\n"
                "Serial Number: N/A"
            )
        self.meta_var.set(text)

    def connect(self):
        if serial is None:
            messagebox.showerror("Missing dependency", "Install pyserial first: pip install pyserial")
            return
        if self.serial_conn and self.serial_conn.is_open:
            return

        p = self._selected_port_obj()
        device_path = p.device if p else self._selected_device_path()
        if not device_path:
            messagebox.showwarning("Port missing", "Select a serial port first.")
            return

        try:
            baud = int(self.baud_var.get().strip())
        except ValueError:
            messagebox.showwarning("Invalid baud", "Baud must be a number, e.g. 115200.")
            return

        try:
            self.serial_conn = serial.Serial(device_path, baudrate=baud, timeout=0.2)
        except Exception as exc:
            messagebox.showerror("Connect failed", str(exc))
            return

        self.stop_event.clear()
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()
        self._append_log(f"[{self._ts()}] Connected to {device_path} @ {baud} baud")

    def disconnect(self):
        self.flush_pending_nmea()
        self._close_save_fp("nmea")
        self._close_save_fp("csv")
        if self.nmea_save_path:
            self.nmea_save_path = None
            self.save_nmea_btn.config(text="Save NMEA")
        if self.csv_save_path:
            self.csv_save_path = None
            self._csv_header_written = False
            self.save_csv_btn.config(text="Save CSV")
        self.stop_event.set()
        if self.serial_conn and self.serial_conn.is_open:
            try:
                self.serial_conn.close()
            except Exception:
                pass
        self._append_log(f"[{self._ts()}] Disconnected")

    def _on_close(self):
        self.flush_pending_nmea()
        self._close_save_fp("nmea")
        self._close_save_fp("csv")
        self.stop_event.set()
        if self.serial_conn and self.serial_conn.is_open:
            try:
                self.serial_conn.close()
            except Exception:
                pass
        self.destroy()

    def _reader_loop(self):
        while not self.stop_event.is_set():
            try:
                if not self.serial_conn or not self.serial_conn.is_open:
                    break
                raw = self.serial_conn.readline()
                if raw:
                    self.rx_queue.put(raw)
            except Exception as exc:
                self.rx_queue.put(f"ERROR:{exc}".encode("utf-8", errors="ignore"))
                break

    def _drain_rx_queue(self):
        # Bound work per tick so Tk stays responsive under high packet rates.
        max_per_tick = 80
        processed = 0
        while processed < max_per_tick:
            try:
                raw = self.rx_queue.get_nowait()
            except queue.Empty:
                break

            processed += 1
            self.packet_count += 1
            self.counter_var.set(f"Packets: {self.packet_count}")

            if raw.startswith(b"ERROR:"):
                self._append_log(f"[{self._ts()}] {raw.decode(errors='ignore')}")
                continue

            txt_line = raw.decode("utf-8", errors="replace").rstrip()
            is_valid_nmea = self._parse_nmea_and_update(txt_line)
            is_valid_csv = self._parse_csv_and_update(txt_line)
            if not is_valid_nmea and not is_valid_csv:
                self._update_gnss_from_text(txt_line)
            # Log text only (skip HEX) — HEX doubles widget work and freezes UI.
            self._append_log(f"[{self._ts()}] TXT: {txt_line}")

        # Flush 1 Hz NMEA if wall-clock second advanced without a new Location.
        if self._pending_nmea is not None:
            now_sec = datetime.utcnow().strftime("%H%M%S")
            if now_sec != self._pending_nmea_wall_sec:
                self.flush_pending_nmea()
                self._nmea_epoch_index += 1

        self.after(50 if processed >= max_per_tick else 100, self._drain_rx_queue)

    def _append_log(self, line: str, max_lines: int = 400):
        self.log_text.insert("end", line + "\n")
        total_lines = int(self.log_text.index("end-1c").split(".")[0])
        if total_lines > max_lines:
            self.log_text.delete("1.0", f"{total_lines - max_lines}.0")
        self.log_text.see("end")

    @staticmethod
    def _ts():
        return datetime.now().strftime("%H:%M:%S")


if __name__ == "__main__":
    app = EspDeviceGui()
    app.mainloop()
