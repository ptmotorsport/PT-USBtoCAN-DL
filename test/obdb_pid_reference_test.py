import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import obdb_pid_reference as ref


def signal(sid, name, **fmt):
    return {"id": sid, "name": name, "fmt": fmt}


def command(hdr, service, pid, signals, rax=None, **extra):
    cmd = {"hdr": hdr, "cmd": {service: pid}, "freq": 1, "signals": signals}
    if rax:
        cmd["rax"] = rax
    cmd.update(extra)
    return cmd


RPM = signal("RPM", "Engine RPM", len=16, max=16383.75, div=4, unit="rpm")
COOLANT = signal("ECT", "Coolant", len=8, max=215, min=-40, add=-40, unit="celsius")
TRIM = signal("TRIM", "Fuel trim", len=8, max=99.2, min=-100, mul=100, div=128, add=-100, unit="percent")
VOLTS = signal("VOLTS", "Aux voltage", bix=88, len=16, max=655.35, div=100, unit="volts", blsb=True)
FLAG = signal("FLAG", "Charging", len=1, map={"0": "OFF", "1": {"value": "ON", "description": "x"}})


def write_repo(root, name, files):
    for filename, data in files.items():
        path = root / name / "signalsets" / "v3" / filename
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data), encoding="utf-8")


def build_tree(root):
    write_repo(root, "SAEJ1979", {"default.json": {"commands": [
        command("7E0", "01", "0C", [RPM], "7E8"), command("7E0", "01", "05", [COOLANT], "7E8")]}})
    write_repo(root, "Nissan", {"default.json": {"commands": [
        command("7E0", "22", "1234", [FLAG], "7E8", din="C0")]}})
    write_repo(root, "Nissan-Navara", {"default.json": {"commands": []}})
    write_repo(root, "Hyundai-Test", {
        "default.json": {"ecu": [{"hdr": "744", "type": "charger"}], "commands": [
            command("744", "22", "E001", [VOLTS, FLAG], "74C", fcm1=True, dbg=True, filter={"from": 2021, "to": 2027}),
            command("DA10", "22", "F010", [TRIM], "18"),
            command("7E1", "21", "a1", [TRIM], "7E9", eax="05"),
            command("7E0", "01", "05", [COOLANT], "7E8", proto="14230")]},
        "2005-2018.json": {"commands": [command("7E4", "22", "0101", [TRIM], "7EC", fcm1=True)]}})


class PidReferenceTest(unittest.TestCase):
    def test_export_and_pages(self):
        with tempfile.TemporaryDirectory() as directory:
            src, out = Path(directory) / "obdb", Path(directory) / "out"
            build_tree(src)
            index = ref.build(ref.load(src), out)
            self.assertEqual(sorted(v["repo"] for v in index),
                             ["Hyundai-Test", "Nissan", "Nissan-Navara", "SAEJ1979"])
            by_repo = {v["repo"]: v for v in index}
            self.assertEqual(by_repo["SAEJ1979"]["layers"], [])
            self.assertEqual(by_repo["Nissan"]["layers"], ["SAEJ1979"])
            self.assertEqual(by_repo["Nissan-Navara"]["layers"], ["SAEJ1979", "Nissan"])  # empty model: make fallback
            self.assertEqual(by_repo["Hyundai-Test"]["layers"], ["SAEJ1979"])

            export = json.loads((out / "json" / "Hyundai-Test.json").read_text(encoding="utf-8"))
            self.assertEqual(export["format"], ref.FORMAT)
            self.assertIn("CC BY-SA 4.0", export["source"]["attribution"])
            default, older = export["sets"]
            self.assertEqual((default["file"], default["years"]), ("default.json", None))
            self.assertEqual((older["file"], older["years"]), ("2005-2018.json", {"from": 2005, "to": 2018}))
            aux, wide, ext, kline = default["requests"]
            self.assertEqual((aux["can_id"], aux["reply_id"], aux["service"], aux["pid"]), ("0x744", "0x74C", "22", "E001"))
            self.assertEqual(aux["request"], "03 22 E0 01 00 00 00 00")
            self.assertEqual(aux["years"], {"from": 2021, "to": 2027})
            self.assertTrue(aux["flow_control"] and aux["debug"])
            self.assertEqual(aux["needs"], ["flow-control-reply-id"])  # reply 0x74C gets no flow control today
            self.assertEqual((aux["signals"][0]["bit_offset"], aux["signals"][0]["bit_length"],
                              aux["signals"][0]["little_endian"], aux["signals"][0]["div"]), (88, 16, True, 100))
            self.assertEqual((wide["can_id"], wide["request"], wide["needs"]), (None, None, ["29-bit"]))
            self.assertEqual((ext["pid"], ext["request"], ext["needs"]), ("A1", None, ["extended-address"]))
            self.assertEqual(kline["needs"], ["k-line"])
            self.assertEqual(older["requests"][0]["request"], "03 22 01 01 00 00 00 00")
            self.assertEqual(older["requests"][0]["needs"], [])  # 0x7EC is answered with flow control
            nissan = json.loads((out / "json" / "Nissan.json").read_text(encoding="utf-8"))
            self.assertEqual(nissan["sets"][0]["requests"][0]["needs"], ["diagnostic-session"])

            page = (out / "vehicles" / "Hyundai-Test.md").read_text(encoding="utf-8")
            self.assertIn("| 744 | 74C | 22 | E001 | 1 s | 2021-2027 | fc, dbg | flow-control-reply-id |", page)
            self.assertIn("## 2005-2018.json (model years 2005-2018)", page)
            navara = (out / "vehicles" / "Nissan-Navara.md").read_text(encoding="utf-8")
            self.assertIn("no model-specific commands", navara)
            self.assertIn("[Nissan](Nissan.md)", navara)
            self.assertIn("### Hyundai", (out / "INDEX.md").read_text(encoding="utf-8"))

    def test_decode(self):
        rec = lambda s: ref.signal_record(s)
        self.assertEqual(ref.decode(rec(RPM), bytes([0x1A, 0xF8])), 1726)
        self.assertEqual(ref.decode(rec(COOLANT), bytes([0x7B])), 83)
        self.assertEqual([ref.decode(rec(TRIM), bytes([b])) for b in (0x00, 0x80, 0xFF)], [-100, 0, 99.2])
        self.assertEqual(ref.decode(rec(VOLTS), bytes(11) + bytes([0x10, 0x27])), 100)  # little endian: 0x2710 / 100
        self.assertEqual([ref.decode(rec(FLAG), bytes([b])) for b in (0x00, 0x80, 0x40)], ["OFF", "ON", "OFF"])
        with self.assertRaises(ValueError):
            ref.decode(rec(RPM), bytes([0x1A]))
        signed = signal("S", "Signed", len=8, max=127, min=-128, sign=True, unit="scalar")
        self.assertEqual(ref.decode(ref.signal_record(signed), bytes([0xFF])), -1)
        nulled = signal("N", "Null", len=8, max=255, unit="scalar", nullmax=255)
        self.assertIsNone(ref.decode(ref.signal_record(nulled), bytes([0xFF])))

    def test_years_text(self):
        self.assertEqual(ref.years_text(None), "")
        self.assertEqual(ref.years_text({"from": 2021, "to": 2028}), "2021-2028")
        self.assertEqual(ref.years_text({"to": 2021, "from": 2028}), "<=2021 or >=2028")
        self.assertEqual(ref.years_text({"from": 0, "to": 2004}), "<=2004")
        self.assertEqual(ref.years_text({"years": [2017, 2015]}), "2015, 2017")


if __name__ == "__main__":
    unittest.main()
