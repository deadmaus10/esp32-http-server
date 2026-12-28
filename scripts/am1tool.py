#!/usr/bin/env python3
"""Read ESP32 AM01 v1/v2/v3 captures using bounded memory and Python 3.10+."""

import argparse
import csv
import datetime
import math
import os
import struct
import sys
from contextlib import nullcontext

BASE = struct.Struct("<4sHHII")
EXT = struct.Struct("<4BIIfI32s16s32s32sHH")
LSB_1015 = (3, 2, 1, 0.5, 0.25, 0.125)


def label(field):
    return field.split(b"\0", 1)[0].decode("ascii")


class Am1File:
    def __init__(self, path, adc=None):
        self.path = path
        with open(path, "rb") as src:
            magic, version, reserved, epoch, ticks = BASE.unpack(src.read(BASE.size))
            if magic != b"AM01" or version not in (1, 2, 3) or ticks == 0:
                raise ValueError("invalid AM01 version, magic or timing")
            self.version = version
            self.time_unit = ticks / 1e6
            self.epoch = epoch
            n = self.channels = 2 if version == 1 else 4
            cal = struct.Struct(f"<{n}H{n}B{n}f{n}f{n}f")
            values = cal.unpack(src.read(cal.size))
            self.sps, self.gain, self.shunt, self.scale, self.offset = (
                values[i:i+n] for i in range(0, 5*n, n)
            )
            self.frame = struct.Struct(f"<I{n}h" + ("BB" if version == 3 else ""))
            self.active = (1 << n) - 1
            if version == 3:
                (channels, model, self.active, flags, self.part, self.calibration,
                 self.hz, fraction, serial, board, build, run, frame_size,
                 _) = EXT.unpack(src.read(EXT.size))
                if (reserved != src.tell() or channels != 4 or model not in (1, 2)
                        or frame_size != self.frame.size or not 1 <= self.active <= 15
                        or fraction >= 1000000 or bool(flags & 1) != bool(epoch)
                        or (not epoch and fraction) or ticks != 10):
                    raise ValueError("invalid AM01 v3 metadata")
                self.epoch += fraction / 1e6
                self.serial, self.board, self.build, self.run = map(label, (serial, board, build, run))
                self.adc = "ADS1015" if model == 1 else "ADS1115"
                if adc and adc != self.adc:
                    raise ValueError("ADC override conflicts with v3 metadata")
            else:
                self.adc = adc or ("ADS1115" if version == 1 else "ADS1015")
            self.start = src.tell()
            self.count, tail = divmod(os.fstat(src.fileno()).st_size - self.start, self.frame.size)
            if tail:
                raise ValueError(f"truncated last frame ({tail} bytes)")
            if any(g >= len(LSB_1015) for g in self.gain):
                raise ValueError("invalid ADC gain")
            self.lsb = [LSB_1015[g] / (16 if self.adc == "ADS1115" else 1) for g in self.gain]

    def rows(self):
        with open(self.path, "rb") as src:
            src.seek(self.start)
            for _ in range(self.count):
                fields = self.frame.unpack(src.read(self.frame.size))
                valid, fault = fields[-2:] if self.version == 3 else (self.active, 0)
                yield fields[0] * self.time_unit, fields[1:self.channels+1], valid, fault

    def info(self):
        print(f"AM01 v{self.version}, {self.channels} channels, {self.count} frames")
        note = " (legacy assumption or override)" if self.version < 3 else ""
        print(f"ADC: {self.adc}{note}")
        start = datetime.datetime.fromtimestamp(self.epoch, datetime.timezone.utc) if self.epoch else "unsynced"
        print(f"Header UTC: {start}")
        if self.version == 3:
            print(f"Device: {self.serial} / {self.board} / {self.build}")
            print(f"Run: {self.run} part {self.part}, calibration {self.calibration}, previous Hz {self.hz:.2f}")
        first = last = None
        invalid = 0
        for t, _, converted, fault in self.rows():
            if first is None:
                first = t
            last = t
            invalid += (converted & ~fault & self.active) != self.active
        if self.version == 3:
            print(f"Frames with invalid active channels: {invalid}")
        if first is not None and last > first:
            print(f"Part duration: {last-first:.6f} s, frame rate: {(self.count-1)/(last-first):.3f} Hz")
        for i in range(self.channels):
            print(f"CH{i+1} {self.sps[i]} SPS target, {self.lsb[i]:g} mV/count, "
                  f"{self.shunt[i]:g} ohm, {self.scale[i]:g} mm, offset {self.offset[i]:g} mm")

    def export(self, out, cols):
        writer = csv.writer(out, lineterminator="\n")
        channels = range(self.channels)
        names = ["raw"] + (["mv"] if cols != "raw" else []) + (["ma", "mm"] if cols == "full" else [])
        masks = ["converted_mask", "range_mask"] if self.version == 3 else []
        writer.writerow(["time_s"] + [f"{name}{i}" for name in names for i in channels] + masks)
        for t, raw, converted, fault in self.rows():
            row = [f"{t:.6f}", *raw]
            if cols != "raw":
                mv = [raw[i] * self.lsb[i] if converted & self.active & 1 << i else math.nan for i in channels]
                row.extend(f"{v:.3f}" for v in mv)
                if cols == "full":
                    ma = [mv[i] / self.shunt[i] if self.shunt[i] > 0.1 else math.nan for i in channels]
                    row.extend(f"{v:.3f}" for v in ma)
                    for i in channels:
                        mm = math.nan
                        if math.isfinite(ma[i]) and not (fault & 1 << i):
                            mm = min(1, max(0, (ma[i]-4)/16)) * self.scale[i] + self.offset[i]
                        row.append(f"{mm:.2f}")
            if masks:
                row.extend([converted, fault])
            writer.writerow(row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    for command in ("info", "csv"):
        cmd = sub.add_parser(command)
        cmd.add_argument("path")
        cmd.add_argument("--adc", choices=("ADS1015", "ADS1115"), help="Override legacy ADC assumption")
        if command == "csv":
            cmd.add_argument("--cols", choices=("full", "rawmv", "raw"), default="full")
            cmd.add_argument("-o", "--output", default="-")
    args = parser.parse_args()
    try:
        capture = Am1File(args.path, args.adc)
        if args.command == "info":
            capture.info()
        else:
            if args.output != "-" and os.path.exists(args.output) and os.path.samefile(args.path, args.output):
                raise ValueError("CSV would replace input capture")
            with (nullcontext(sys.stdout) if args.output == "-" else open(args.output, "w", newline="")) as out:
                capture.export(out, args.cols)
    except (OSError, ValueError, struct.error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
