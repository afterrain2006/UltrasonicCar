"""协议解析、拆包、矩形显示坐标及 CSV 的桌面测试。"""
import csv
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"Tools"))
from serial_console import LineReceiver, parse_record, rectangle, write_csv


class SerialConsoleTests(unittest.TestCase):
    def test_fragment_and_combined_lines(self):
        receiver = LineReceiver()
        self.assertEqual(receiver.feed(b"TEL ms="), [])
        self.assertEqual(receiver.feed(b"123 ir=00011000\r\nSCAN deg=7 mm=150\n"),
                         ["TEL ms=123 ir=00011000", "SCAN deg=7 mm=150"])
        kind, data = parse_record("TEL ms=123 ir=00011000")
        self.assertEqual((kind, data), ("TEL", {"ms":"123", "ir":"00011000"}))

    def test_oversized_line_rejected(self):
        receiver = LineReceiver()
        self.assertEqual(receiver.feed(b"x"*520 + b"stop\nOK\n"), ["OK"])

    def test_rectangle_orientation(self):
        xs, ys = rectangle({"x_mm":"50","y_mm":"60","yaw_mrad":str(math.pi*500)})
        self.assertAlmostEqual(max(xs)-min(xs),50)
        self.assertAlmostEqual(max(ys)-min(ys),150)

    def test_csv_combines_fields(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"output.csv"
            write_csv(path, [{"type":"TEL","ir":"00010000"},{"type":"SCAN","mm":"150"}])
            with path.open(encoding="utf-8-sig",newline="") as source:
                rows = list(csv.DictReader(source))
            self.assertEqual(rows[0]["ir"], "00010000")
            self.assertEqual(rows[1]["mm"], "150")


if __name__ == "__main__":
    unittest.main()
