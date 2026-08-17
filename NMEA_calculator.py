#!/usr/bin/env python3
"""
NMEA Motion Analysis Tool
Reads NMEA files and calculates/plots speed, acceleration, and jerk
(All units in SI: m/s, m/s^2, m/s^3)
"""

import argparse
import os
import sys
from datetime import datetime

import matplotlib.pyplot as plt
import numpy as np


def nmea_checksum_ok(sentence: str) -> bool:
    """Validate NMEA checksum."""
    if "*" not in sentence:
        return True
    try:
        data, chk = sentence.rsplit("*", 1)
        data = data.lstrip("$")
        computed = 0
        for ch in data:
            computed ^= ord(ch)
        return computed == int(chk.strip(), 16)
    except Exception:
        return False


def parse_nmea_time(time_str: str, date_str: str = ""):
    """Parse NMEA HHMMSS.ss + DDMMYY into a datetime."""
    try:
        h = int(time_str[0:2])
        m = int(time_str[2:4])
        s = float(time_str[4:])
        sec = int(s)
        us = int((s - sec) * 1_000_000)
        if date_str and len(date_str) == 6:
            d = int(date_str[0:2])
            mo = int(date_str[2:4])
            yr = 2000 + int(date_str[4:6])
        else:
            today = datetime.utcnow()
            d, mo, yr = today.day, today.month, today.year
        return datetime(yr, mo, d, h, m, sec, us)
    except Exception:
        return None


def knots_to_ms(knots: float) -> float:
    return knots * 0.514444


def kmh_to_ms(kmh: float) -> float:
    return kmh / 3.6


def parse_lat_lon(lat_str: str, lat_dir: str, lon_str: str, lon_dir: str):
    """Convert NMEA DDMM.MMMM / DDDMM.MMMM coordinates to decimal degrees."""
    if not lat_str or not lat_dir or not lon_str or not lon_dir:
        return None, None
    try:
        lat_deg = float(lat_str[:2])
        lat_min = float(lat_str[2:])
        latitude = lat_deg + lat_min / 60.0
        if lat_dir == "S":
            latitude = -latitude

        lon_deg = float(lon_str[:3])
        lon_min = float(lon_str[3:])
        longitude = lon_deg + lon_min / 60.0
        if lon_dir == "W":
            longitude = -longitude

        return latitude, longitude
    except Exception:
        return None, None


class NMEAMotionAnalyzer:
    def __init__(self):
        self.timestamps = []
        self.speeds = []
        self.accelerations = []
        self.jerks = []
        # Plot-only arrays: these may include NaN separators so the UI leaves
        # visible gaps during lock-loss intervals. To revert this behavior,
        # remove these arrays and plot `self.speeds/self.accelerations/self.jerks`
        # directly against `self.timestamps`.
        self.plot_times_s = []
        self.plot_speeds = []
        self.plot_accelerations = []
        self.plot_jerks = []
        self.latitudes = []
        self.longitudes = []
        self.valid_data = []

    def reset(self):
        self.timestamps = []
        self.speeds = []
        self.accelerations = []
        self.jerks = []
        self.plot_times_s = []
        self.plot_speeds = []
        self.plot_accelerations = []
        self.plot_jerks = []
        self.latitudes = []
        self.longitudes = []
        self.valid_data = []

    def parse_nmea_file(self, filename: str) -> bool:
        """Parse NMEA file using the validated motion logic from nmea_parsing.py."""
        self.reset()

        if not os.path.exists(filename):
            print(f"Error: File '{filename}' not found.")
            return False

        print(f"Reading NMEA file: {filename}")

        speed_records = []
        positions_by_time = {}
        # Change for lock-break handling: store invalid-fix timestamps from NMEA
        # so the plot can skip those durations. To revert, remove this list and
        # pass only valid speed records into `_finalize_motion_data()`.
        invalid_fix_times = []
        last_time = None
        valid_count = 0

        with open(filename, "r", errors="replace") as file:
            for raw_line in file:
                line = raw_line.strip()
                if not line or not line.startswith("$") or not nmea_checksum_ok(line):
                    continue

                sentence = line.split("*")[0].lstrip("$")
                fields = sentence.split(",")
                tag = fields[0].upper()

                if tag in ("GPRMC", "GNRMC"):
                    record = self._parse_rmc_sentence(fields)
                    if record is None:
                        invalid_time = self._parse_invalid_rmc_time(fields)
                        if invalid_time is not None:
                            invalid_fix_times.append(invalid_time)
                        continue
                    last_time = record["time"]
                    speed_records.append(
                        {"time": record["time"], "speed_ms": record["speed_ms"]}
                    )
                    if record["latitude"] is not None and record["longitude"] is not None:
                        positions_by_time[record["time"]] = (
                            record["latitude"],
                            record["longitude"],
                        )
                    valid_count += 1
                elif tag in ("GPVTG", "GNVTG"):
                    record = self._parse_vtg_sentence(fields, last_time)
                    if record is not None:
                        speed_records.append(record)
                elif tag in ("GPGGA", "GNGGA"):
                    parsed_time = self._parse_gga_sentence(fields)
                    if parsed_time is not None:
                        last_time = parsed_time
                    else:
                        invalid_time = self._parse_invalid_gga_time(fields)
                        if invalid_time is not None:
                            invalid_fix_times.append(invalid_time)

        print(f"Processed {valid_count} valid RMC entries")

        if len(speed_records) < 3:
            print("Not enough valid speed records found. Need at least 3 samples.")
            return False

        return self._finalize_motion_data(
            speed_records, positions_by_time, invalid_fix_times
        )

    def _parse_rmc_sentence(self, fields):
        """Parse GPRMC / GNRMC sentence."""
        if len(fields) < 10 or fields[2] != "A":
            return None

        dt = parse_nmea_time(fields[1], fields[9])
        if dt is None:
            return None

        try:
            speed_ms = knots_to_ms(float(fields[7]))
        except (ValueError, IndexError):
            return None

        latitude, longitude = parse_lat_lon(
            fields[3] if len(fields) > 3 else "",
            fields[4] if len(fields) > 4 else "",
            fields[5] if len(fields) > 5 else "",
            fields[6] if len(fields) > 6 else "",
        )

        return {
            "time": dt,
            "speed_ms": speed_ms,
            "latitude": latitude,
            "longitude": longitude,
        }

    def _parse_vtg_sentence(self, fields, last_time):
        """Parse GPVTG / GNVTG sentence (speed only, no position)."""
        if last_time is None:
            return None

        try:
            speed_ms = kmh_to_ms(float(fields[7]))
        except (ValueError, IndexError, ZeroDivisionError):
            try:
                speed_ms = knots_to_ms(float(fields[5]))
            except Exception:
                return None

        return {"time": last_time, "speed_ms": speed_ms}

    def _parse_invalid_rmc_time(self, fields):
        """Return timestamp for invalid RMC sentences (status V)."""
        if len(fields) < 10 or fields[2] == "A":
            return None
        return parse_nmea_time(fields[1], fields[9])

    def _parse_gga_sentence(self, fields):
        """Parse GPGGA / GNGGA to update time reference."""
        if len(fields) < 7 or fields[6] == "0":
            return None
        return parse_nmea_time(fields[1])

    def _parse_invalid_gga_time(self, fields):
        """Return timestamp for invalid GGA sentences (fix quality 0)."""
        if len(fields) < 7 or fields[6] != "0":
            return None
        return parse_nmea_time(fields[1])

    def _build_plot_series(self, times_s, speeds, accel, jerk, timestamps, invalid_fix_times):
        """Insert NaN separators so plots do not bridge loss-of-fix periods."""
        # Revert note: if you want the old continuous plot behavior again,
        # remove this helper and use the raw `times_s/speeds/accel/jerk` arrays.
        if len(times_s) == 0:
            return [], [], [], []

        dts = np.diff(times_s)
        positive_dts = dts[dts > 0]
        median_dt = float(np.median(positive_dts)) if len(positive_dts) else 1.0
        gap_threshold_s = max(2.0, 3.0 * median_dt)
        invalid_fix_times = sorted(t for t in invalid_fix_times if t is not None)

        plot_times_s = []
        plot_speeds = []
        plot_accelerations = []
        plot_jerks = []
        invalid_idx = 0

        for i in range(len(times_s)):
            plot_times_s.append(float(times_s[i]))
            plot_speeds.append(float(speeds[i]))
            plot_accelerations.append(float(accel[i]))
            plot_jerks.append(float(jerk[i]))

            if i == len(times_s) - 1:
                continue

            current_time = timestamps[i]
            next_time = timestamps[i + 1]
            dt_s = (next_time - current_time).total_seconds()
            has_invalid_fix = False

            while invalid_idx < len(invalid_fix_times) and invalid_fix_times[invalid_idx] <= current_time:
                invalid_idx += 1
            if invalid_idx < len(invalid_fix_times):
                has_invalid_fix = invalid_fix_times[invalid_idx] < next_time

            if has_invalid_fix or dt_s > gap_threshold_s:
                gap_time_s = 0.5 * (times_s[i] + times_s[i + 1])
                plot_times_s.append(float(gap_time_s))
                plot_speeds.append(np.nan)
                plot_accelerations.append(np.nan)
                plot_jerks.append(np.nan)

        return plot_times_s, plot_speeds, plot_accelerations, plot_jerks

    def _finalize_motion_data(self, records, positions_by_time, invalid_fix_times) -> bool:
        """Sort, de-duplicate, and compute speed/acceleration/jerk arrays."""
        records = sorted(records, key=lambda r: r["time"])

        unique_records = []
        seen_times = set()
        for record in records:
            timestamp = record["time"]
            if timestamp in seen_times:
                continue
            seen_times.add(timestamp)
            unique_records.append(record)

        if len(unique_records) < 3:
            print("Not enough unique speed records found after duplicate removal.")
            return False

        t0 = unique_records[0]["time"]
        times_s = np.array(
            [(record["time"] - t0).total_seconds() for record in unique_records],
            dtype=float,
        )
        speeds = np.array([record["speed_ms"] for record in unique_records], dtype=float)

        if np.any(np.diff(times_s) <= 0):
            print("Invalid non-increasing timestamps found after sorting.")
            return False

        accel = np.gradient(speeds, times_s)
        jerk = np.gradient(accel, times_s)

        self.timestamps = [record["time"] for record in unique_records]
        self.speeds = speeds.tolist()
        self.accelerations = accel.tolist()
        self.jerks = jerk.tolist()
        # Build UI plot series with NaN gaps at lock breaks. Revert by deleting
        # this assignment block and keeping only the raw arrays above.
        (
            self.plot_times_s,
            self.plot_speeds,
            self.plot_accelerations,
            self.plot_jerks,
        ) = self._build_plot_series(
            times_s, speeds, accel, jerk, self.timestamps, invalid_fix_times
        )
        self.valid_data = [True] * len(self.timestamps)

        last_lat = None
        last_lon = None
        self.latitudes = []
        self.longitudes = []
        for timestamp in self.timestamps:
            coords = positions_by_time.get(timestamp)
            if coords is not None:
                last_lat, last_lon = coords
            self.latitudes.append(last_lat if last_lat is not None else 0.0)
            self.longitudes.append(last_lon if last_lon is not None else 0.0)

        return True

    def plot_motion_data(
        self,
        save_plots: bool = False,
        output_dir: str = ".",
        plot_name: str = None,
    ):
        """Create comprehensive motion analysis plots (units in m/s, m/s^2, m/s^3)."""
        if len(self.timestamps) == 0:
            print("No data to plot")
            return

        print("Creating motion analysis plots...")

        # Prefer gap-aware series for UI plotting. Revert by switching these
        # back to the original raw arrays based on `self.timestamps`.
        time_rel = self.plot_times_s or [
            (ts - self.timestamps[0]).total_seconds() for ts in self.timestamps
        ]
        plot_speeds = self.plot_speeds or self.speeds
        plot_accelerations = self.plot_accelerations or self.accelerations
        plot_jerks = self.plot_jerks or self.jerks

        fig, axes = plt.subplots(4, 1, figsize=(12, 16))
        fig.suptitle("NMEA Motion Analysis", fontsize=16, fontweight="bold")

        ax1 = axes[0]
        ax1.plot(time_rel, plot_speeds, "b-", linewidth=1.5, label="Speed")
        ax1.set_ylabel("Speed (m/s)")
        ax1.set_title("Speed vs Time")
        ax1.grid(True, alpha=0.3)
        ax1.legend()

        ax1.text(
            0.02,
            0.98,
            f"Max: {max(self.speeds):.2f} m/s\n"
            f"Mean: {np.mean(self.speeds):.2f} m/s\n"
            f"Std: {np.std(self.speeds):.2f} m/s",
            transform=ax1.transAxes,
            verticalalignment="top",
            bbox=dict(boxstyle="round", facecolor="white", alpha=0.8),
        )

        ax2 = axes[1]
        ax2.plot(
            time_rel, plot_accelerations, "g-", linewidth=1.5, label="Acceleration"
        )
        ax2.set_ylabel("Acceleration (m/s^2)")
        ax2.set_title("Acceleration vs Time")
        ax2.grid(True, alpha=0.3)
        ax2.legend()
        ax2.axhline(y=0, color="k", linestyle="--", alpha=0.5)

        ax3 = axes[2]
        ax3.plot(time_rel, plot_jerks, "r-", linewidth=1.5, label="Jerk")
        ax3.set_ylabel("Jerk (m/s^3)")
        ax3.set_title("Jerk vs Time")
        ax3.grid(True, alpha=0.3)
        ax3.legend()
        ax3.axhline(y=0, color="k", linestyle="--", alpha=0.5)

        ax4 = axes[3]
        if len(set(self.latitudes)) > 1 and len(set(self.longitudes)) > 1:
            scatter = ax4.scatter(
                self.longitudes,
                self.latitudes,
                c=self.speeds,
                cmap="viridis",
                s=20,
                alpha=0.7,
            )
            ax4.plot(
                self.longitudes[0], self.latitudes[0], "go", markersize=8, label="Start"
            )
            ax4.plot(
                self.longitudes[-1], self.latitudes[-1], "ro", markersize=8, label="End"
            )

            cbar = plt.colorbar(scatter, ax=ax4)
            cbar.set_label("Speed (m/s)")

            ax4.set_xlabel("Longitude (deg)")
            ax4.set_ylabel("Latitude (deg)")
            ax4.set_title("GPS Track (colored by speed)")
            ax4.legend()
            ax4.grid(True, alpha=0.3)
            ax4.set_aspect("equal", adjustable="box")
        else:
            ax4.text(
                0.5,
                0.5,
                "Insufficient GPS position\nvariation for track plot",
                ha="center",
                va="center",
                transform=ax4.transAxes,
            )
            ax4.set_title("GPS Track")

        plt.tight_layout(rect=[0, 0, 1, 0.97])

        if save_plots:
            if plot_name:
                name = plot_name
                if not name.lower().endswith((".png", ".pdf", ".svg", ".jpg", ".jpeg")):
                    name = f"{name}.png"
                # Absolute / relative paths with dirs are honored; bare names
                # go under output_dir (default: current directory).
                if os.path.isabs(name) or os.path.dirname(name):
                    output_path = name
                else:
                    output_path = os.path.join(output_dir, name)
            else:
                output_path = os.path.join(output_dir, "nmea_motion_analysis.png")
            out_parent = os.path.dirname(output_path)
            if out_parent:
                os.makedirs(out_parent, exist_ok=True)
            plt.savefig(output_path, dpi=300, bbox_inches="tight")
            print(f"Plot saved to: {output_path}")

        plt.show()

    def print_statistics(self):
        """Print detailed motion statistics (SI units)."""
        if len(self.speeds) == 0:
            print("No data available for statistics")
            return

        print("\n" + "=" * 60)
        print("MOTION ANALYSIS STATISTICS (SI Units)")
        print("=" * 60)

        total_time = (self.timestamps[-1] - self.timestamps[0]).total_seconds()
        print(f"Recording Duration: {total_time:.1f} seconds ({total_time/60:.1f} minutes)")
        print(f"Data Points: {len(self.timestamps)}")
        if total_time > 0:
            print(f"Average Sample Rate: {len(self.timestamps)/total_time:.2f} Hz")
        else:
            print("Average Sample Rate: N/A")

        print("\nSPEED STATISTICS (m/s):")
        print(f"  Maximum: {max(self.speeds):.2f}")
        print(f"  Average: {np.mean(self.speeds):.2f}")
        print(f"  Minimum: {min(self.speeds):.2f}")
        print(f"  Std Dev: {np.std(self.speeds):.2f}")

        print("\nACCELERATION STATISTICS (m/s^2):")
        print(f"  Maximum: {max(self.accelerations):.3f}")
        print(f"  Minimum: {min(self.accelerations):.3f}")
        print(f"  Average: {np.mean(self.accelerations):.3f}")
        print(f"  Std Dev: {np.std(self.accelerations):.3f}")

        high_accel = [a for a in self.accelerations if abs(a) > 2.0]
        if high_accel:
            print(f"  High acceleration events (>2 m/s^2): {len(high_accel)}")

        print("\nJERK STATISTICS (m/s^3):")
        print(f"  Maximum: {max(self.jerks):.3f}")
        print(f"  Minimum: {min(self.jerks):.3f}")
        print(f"  Average: {np.mean(self.jerks):.3f}")
        print(f"  Std Dev: {np.std(self.jerks):.3f}")

        high_jerk = [j for j in self.jerks if abs(j) > 5.0]
        if high_jerk:
            print(f"  High jerk events (>5 m/s^3): {len(high_jerk)}")

        print("=" * 60)

    def export_data(self, filename: str):
        """Export processed data to CSV file (m/s, m/s^2, m/s^3)."""
        if len(self.timestamps) == 0:
            print("No data to export")
            return

        print(f"Exporting data to: {filename}")

        with open(filename, "w") as f:
            f.write("Timestamp,Speed_ms,Acceleration_ms2,Jerk_ms3,Latitude,Longitude\n")

            for i in range(len(self.timestamps)):
                f.write(
                    f"{self.timestamps[i].isoformat()},{self.speeds[i]:.6f},"
                    f"{self.accelerations[i]:.6f},{self.jerks[i]:.6f},"
                    f"{self.latitudes[i]:.8f},{self.longitudes[i]:.8f}\n"
                )

        print(f"Data exported successfully to {filename}")


def main():
    parser = argparse.ArgumentParser(
        description="Analyze motion data from NMEA files (SI units)"
    )
    parser.add_argument("input_file", help="Input NMEA file path")
    parser.add_argument("--save-plots", action="store_true", help="Save plots to file")
    parser.add_argument(
        "--output-dir", default=".", help="Output directory for saved files"
    )
    parser.add_argument(
        "--plot-name",
        default=None,
        help=(
            "Output plot filename (e.g. my_plot.png). Saved in the current "
            "directory by default, or under --output-dir if only a basename "
            "is given. Overrides the default nmea_motion_analysis.png name."
        ),
    )
    parser.add_argument("--export-csv", help="Export processed data to CSV file")
    parser.add_argument(
        "--no-plot", action="store_true", help="Skip plotting (useful for batch processing)"
    )

    args = parser.parse_args()

    analyzer = NMEAMotionAnalyzer()

    if not analyzer.parse_nmea_file(args.input_file):
        sys.exit(1)

    analyzer.print_statistics()

    if not args.no_plot:
        # --plot-name implies saving a file even without --save-plots
        save_plots = args.save_plots or bool(args.plot_name)
        analyzer.plot_motion_data(
            save_plots=save_plots,
            output_dir=args.output_dir,
            plot_name=args.plot_name,
        )

    if args.export_csv:
        analyzer.export_data(args.export_csv)


if __name__ == "__main__":
    main()
