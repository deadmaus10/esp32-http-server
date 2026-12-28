"""Cross-check packed firmware output, legacy captures and the Python reader."""
import csv
import io
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "scripts"))
from am1tool import Am1File


def fields(f):
    output = io.StringIO()
    f.export(output, "full")
    return next(csv.DictReader(io.StringIO(output.getvalue())))


def reject(path, adc=None):
    try:
        Am1File(path, adc)
    except ValueError:
        return
    raise AssertionError("Invalid input accepted")


with tempfile.TemporaryDirectory() as work:
    p = Path(work) / "part_0001.am1"
    exe = Path(work) / "fixture"
    subprocess.run(["c++", "-std=c++17", str(root / "tests/am1_fixture.cpp"), "-o", str(exe)], check=True)
    data = subprocess.check_output([str(exe)])
    p.write_bytes(data)
    f = Am1File(p)
    assert f.count == 5 and f.part == 1 and f.serial == "112233445566"
    assert f.epoch == 1700000000.123456 and f.calibration == 12 and f.active == 7
    row = fields(f)
    assert row["time_s"] == "120.000000"
    assert row["converted_mask"] == "3" and row["range_mask"] == "2"
    assert row["raw1"] == "-1" and row["ma1"] == "-0.013"
    assert row["mm1"] == row["mm2"] == row["mm3"] == "nan"
    assert row["ma0"] == "12.000" and row["mm0"] == "20.00"
    reject(p, "ADS1115")
    p.write_bytes(data[:-1])
    reject(p)
    for ver, count, raw in [(1, 2, 15360), (2, 4, 960)]:
        header = struct.pack("<4sHHII", b"AM01", ver, 0, 1700000000, 10)
        cal = struct.pack(f"<{count}H{count}B{count}f{count}f{count}f",
                          *([100]*count+[1]*count+[160]*count+[40]*count+[0]*count))
        p.write_bytes(header + cal + struct.pack(f"<I{count}h", 123, *([raw] * count)))
        assert fields(Am1File(p))[f"mm{count-1}"] == "20.00"
    print("AM1 v1, v2 and firmware-generated v3 passed")
