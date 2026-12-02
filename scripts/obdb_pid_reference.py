#!/usr/bin/env python3
"""Build a per-vehicle PID reference and a machine-readable PID definition export from the OBDb download.

Planning material only: the firmware does not read these files. See OBD2_PID_SELECTION.md.

Input:  notes/obdb, as downloaded by scripts/fetch_obdb.py
Output (default notes/obdb_pids, which is gitignored):
  INDEX.md             every vehicle with its request and signal counts, and how to read the tables
  vehicles/<repo>.md   per vehicle: which request (CAN id, service, PID) returns which vehicle values
  json/<repo>.json     the same, machine readable: which CAN message corresponds to which vehicle value
  json/index.json      list of the exports

OBDb data is CC BY-SA 4.0 and its maintainers ask to be contacted before a product ships with it, so the
output is local working material. Do not commit it.

Standard library only. decode() is the reference for how an exported signal turns into a value.
"""

import argparse
import json
import re
import sys
from pathlib import Path

FORMAT = "pt-usbtocan-pid-definitions"
FORMAT_VERSION = 1
ATTRIBUTION = ("Vehicle signal definitions adapted from the OBDb (https://github.com/OBDb), by OBDb contributors, "
               "licensed under CC BY-SA 4.0 (https://creativecommons.org/licenses/by-sa/4.0/).")
# Replies the firmware answers with flow control (serviceObd2FlowControl in USBtoCAN_Datalogger.ino).
FLOW_CONTROL_REPLY_IDS = range(0x7E8, 0x7F0)
# OBDb layers these under a vehicle (.schemas/python/can/command_registry.py): the standard PIDs always,
# the shared Nissan/Infiniti set for those makes, and the make's own repo when the model has no commands.
STANDARD_REPO = "SAEJ1979"
SHARED_REPOS = {"nissan": "NissanInfiniti", "infiniti": "NissanInfiniti"}


def load(src):
    """repo name -> [(file name, model years the file covers or None, signalset)], default.json first."""
    repos = {}
    for folder in sorted(p for p in Path(src).iterdir() if p.is_dir()):
        files = []
        for path in (folder / "signalsets" / "v3").glob("*.json"):
            years = re.fullmatch(r"(\d{4})-(\d{4})", path.stem)
            span = {"from": int(years[1]), "to": int(years[2])} if years else None
            files.append((path.name, span, json.loads(path.read_text(encoding="utf-8"))))
        if files:
            repos[folder.name] = sorted(files, key=lambda f: (f[0] != "default.json", f[0]))
    return repos


def layers(repo, repos):
    """The other OBDb repositories whose commands also apply to this vehicle."""
    make = repo.split("-")[0]
    if repo == STANDARD_REPO or repo == make:
        return [] if repo == STANDARD_REPO else [STANDARD_REPO]
    out = [STANDARD_REPO]
    shared = SHARED_REPOS.get(make.lower())
    if shared in repos:
        out.append(shared)
    if make in repos and not any(f[2].get("commands") for f in repos[repo]):
        out.append(make)
    return out


def needs(cmd):
    """What this firmware cannot do today for the command (empty: expressible as a vehicle-mode request)."""
    if cmd.get("proto") in ("14230", "9141-2"):
        return ["k-line"]
    out = []
    eleven_bit = len(cmd["hdr"]) == 3 and cmd.get("proto") != "15765-4-29bit"
    if not eleven_bit:
        out.append("29-bit")
    if "eax" in cmd:
        out.append("extended-address")
    if "din" in cmd:
        out.append("diagnostic-session")
    rax = cmd.get("rax", "")
    if cmd.get("fcm1") and eleven_bit and not (len(rax) == 3 and int(rax, 16) in FLOW_CONTROL_REPLY_IDS):
        out.append("flow-control-reply-id")
    return out


def request_bytes(service, pid):
    """The 8 byte single-frame request payload: length, service, PID (1 byte) or DID (2 bytes), zero padded."""
    body = bytes([int(service, 16)]) + bytes.fromhex(pid)
    return (bytes([len(body)]) + body).ljust(8, b"\0")


def signal_record(signal):
    fmt = signal["fmt"]
    out = {"id": signal["id"], "name": signal["name"], "unit": fmt.get("unit"),
           "bit_offset": fmt.get("bix", 0), "bit_length": fmt["len"],
           "little_endian": fmt.get("blsb", False), "signed": fmt.get("sign", False),
           "mul": fmt.get("mul", 1), "div": fmt.get("div", 1), "add": fmt.get("add", 0),
           "min": fmt.get("min", 0), "max": fmt.get("max")}
    for key, name in (("nullmin", "null_min"), ("nullmax", "null_max"), ("map", "map")):
        if key in fmt:
            out[name] = fmt[key]
    if "path" in signal:
        out["path"] = signal["path"]
    if "suggestedMetric" in signal:
        out["metric"] = signal["suggestedMetric"]
    if signal.get("hidden"):
        out["hidden"] = True
    return out


def request_record(cmd):
    service, pid = next(iter(cmd["cmd"].items()))
    eleven_bit = len(cmd["hdr"]) == 3 and cmd.get("proto") != "15765-4-29bit"
    rax = cmd.get("rax")
    out = {"hdr": cmd["hdr"], "rax": rax}
    for key in ("eax", "pri", "tst", "din", "dout", "tmo"):
        if key in cmd:
            out[key] = cmd[key]
    out.update({
        "can_id": "0x" + cmd["hdr"].upper() if eleven_bit else None,
        "reply_id": "0x" + rax.upper() if eleven_bit and rax and len(rax) == 3 else None,
        "service": service, "pid": pid.upper(),
        "request": " ".join("%02X" % b for b in request_bytes(service, pid)) if eleven_bit and "eax" not in cmd else None,
        "interval_s": cmd["freq"], "years": cmd.get("filter"),
        "flow_control": bool(cmd.get("fcm1")), "debug": bool(cmd.get("dbg")), "needs": needs(cmd),
        "signals": [signal_record(s) for s in cmd["signals"]]})
    return out


def vehicle_record(repo, files, repos):
    return {"format": FORMAT, "format_version": FORMAT_VERSION,
            "source": {"name": "OBDb", "repo": repo, "url": "https://github.com/OBDb/" + repo,
                       "license": "CC BY-SA 4.0", "attribution": ATTRIBUTION},
            "vehicle": repo.replace("-", " "), "layers": layers(repo, repos),
            "sets": [{"file": name, "years": span, "ecus": data.get("ecu", []),
                      "diagnostic_level": data.get("diagnosticLevel"),
                      "requests": [request_record(c) for c in data.get("commands", [])]}
                     for name, span, data in files]}


def decode(signal, data):
    """Value of one exported signal. data: the reply bytes after the service byte (0x40 + service) and the PID
    echo (1 byte for services 01 and 21, 2 bytes for 22), after ISO-TP reassembly. Returns None when the
    value is flagged unavailable. Follows the OBDb reference decoder (.schemas/python/can/signals.py)."""
    start, length = signal["bit_offset"], signal["bit_length"]
    if start + length > len(data) * 8:
        raise ValueError("reply too short")
    buf = bytearray(data)
    if signal["little_endian"] and length > 8 and "map" not in signal:
        first = start // 8
        last = min(first + (length + 7) // 8, len(buf))
        buf[first:last] = buf[first:last][::-1]
    raw = 0
    for bit in range(start, start + length):  # bit 0 is the most significant bit of the first byte
        raw = (raw << 1) | ((buf[bit // 8] >> (7 - bit % 8)) & 1)
    if "map" in signal:
        label = signal["map"].get(str(raw))
        return label["value"] if isinstance(label, dict) else label
    if signal["signed"] and raw & (1 << (length - 1)):
        raw -= 1 << length
    value = raw * signal["mul"] / signal["div"] + signal["add"]
    if signal["max"] is not None and signal["max"] > signal["min"]:
        value = max(signal["min"], min(value, signal["max"]))
    if "null_min" in signal and value <= signal["null_min"]:
        return None
    if "null_max" in signal and value >= signal["null_max"]:
        return None
    return value


def years_text(span):
    """OBDb year filter {from, to, years} as text. From above to means every year outside that range."""
    if not span:
        return ""
    lo, hi, parts = span.get("from") or None, span.get("to"), []
    if lo is not None and hi is not None:
        parts.append(str(lo) if lo == hi else "%d-%d" % (lo, hi) if lo < hi else "<=%d or >=%d" % (hi, lo))
    elif hi is not None:
        parts.append("<=%d" % hi)
    elif lo is not None:
        parts.append(">=%d" % lo)
    if span.get("years"):
        parts.append(", ".join(str(y) for y in sorted(span["years"])))
    return "; ".join(parts)


def cell(text):
    return str(text).replace("|", "\\|").replace("\n", " ")


def number(value):
    return ("%g" % value) if isinstance(value, float) else str(value)


def request_row(r):
    names = "; ".join(s["name"] + (" (%s)" % s["unit"] if s.get("unit") else "") for s in r["signals"])
    flags = ", ".join(f for f, on in (("fc", r["flow_control"]), ("dbg", r["debug"])) if on)
    cols = (r["hdr"], r["rax"] or "any", r["service"], r["pid"], number(r["interval_s"]) + " s",
            years_text(r["years"]), flags, ", ".join(r["needs"]), names)
    return "| " + " | ".join(cell(c) for c in cols) + " |"


def vehicle_markdown(rec):
    repo = rec["source"]["repo"]
    out = ["# " + rec["vehicle"], "",
           "Source: [OBDb %s](%s), CC BY-SA 4.0 (attribution in INDEX.md). Columns: see INDEX.md." % (repo, rec["source"]["url"]), ""]
    if rec["layers"]:
        out += ["Also applies (OBDb layers these under this vehicle): " +
                ", ".join("[%s](%s.md)" % (name, name) for name in rec["layers"]), ""]
    if not any(s["requests"] for s in rec["sets"]):
        out += ["OBDb has no model-specific commands for this vehicle.", ""]
    for s in rec["sets"]:
        if not s["requests"]:
            continue
        title = s["file"] + (" (model years %s)" % years_text(s["years"]) if s["years"]
                             else " (model years without a file of their own)")
        out += ["## " + title, ""]
        if s["ecus"]:
            out += ["ECUs named by OBDb: " + ", ".join("%s %s" % (e["hdr"], e["type"]) for e in s["ecus"]), ""]
        out += ["%d requests, %d signals" % (len(s["requests"]), sum(len(r["signals"]) for r in s["requests"])), "",
                "| Request | Reply | Service | PID | Every | Years | Flags | Needs | Signals |",
                "|---|---|---|---|---|---|---|---|---|"]
        out += [request_row(r) for r in s["requests"]]
        out.append("")
    return "\n".join(out)


INDEX_HEAD = """# OBDb PID reference (generated)

Planning material for future vehicle-specific PIDs. The firmware does not use any of this: the supported
feature is generic OBD2 mode (README). Generated by `scripts/obdb_pid_reference.py`; see OBD2_PID_SELECTION.md.

**Licence.** OBDb data is CC BY-SA 4.0. Credit:

> %s

OBDb asks anyone who ships a product with its data to get in touch first (support@clutch.engineering).
Do not commit this folder; regenerate it instead.

## Reading a vehicle page

- **Request** is the CAN id the request goes to (OBDb `hdr`), **Reply** the CAN id the answer comes from
  (`rax`; `any` means OBDb does not restrict the reply id). 3 hex digits are 11-bit ids; 4 digits are 29-bit.
- **Service / PID**: 01 and 21 take a 1 byte PID, 22 a 2 byte DID. The request frame is the length byte, the
  service and the PID, zero padded: service 22, DID E001 is `03 22 E0 01 00 00 00 00`.
- **Every**: seconds between requests that OBDb suggests. **Years**: model years the request applies to
  (`<=2021 or >=2028` means every year outside that range).
- **Flags**: `fc` = OBDb expects flow control (multi-frame reply), `dbg` = OBDb's debug flag.
- **Needs**: what this firmware cannot do yet for the request; blank means it can be written as a
  vehicle-mode request today (include/obd2_vehicles.h). `29-bit`, `extended-address` (an address byte in
  front of the frame), `diagnostic-session` (a session must be opened first), `k-line` (not CAN) and
  `flow-control-reply-id` (the flow-control responder only answers replies on 0x7E8-0x7EF).
- Several pages apply to one vehicle: OBDb adds the standard PIDs ([SAEJ1979](SAEJ1979.md)) to every vehicle,
  the shared Nissan/Infiniti set to those makes, and falls back to the make's own page when a model has no
  commands. Each page lists the layers it uses.
- Signal bit layouts and scaling are in `json/<repo>.json`; `decode()` in the script shows how to apply them.
"""


def index_markdown(index):
    out = [INDEX_HEAD % ATTRIBUTION, "## Coverage", "",
           "%d vehicles and makes, %d requests, %d signals." % (
               len(index), sum(v["requests"] for v in index), sum(v["signals"] for v in index)), ""]
    groups = {}
    for v in sorted(index, key=lambda v: v["repo"].lower()):
        groups.setdefault(v["repo"].split("-")[0], []).append(v)
    for make, vehicles in sorted(groups.items(), key=lambda g: g[0].lower()):
        out += ["### " + make, "", "| Vehicle | Requests | Signals | Also uses |", "|---|---|---|---|"]
        for v in vehicles:
            note = ", ".join(v["layers"]) if v["requests"] or not v["layers"] else (
                "no model commands: " + ", ".join(v["layers"]))
            out.append("| [%s](vehicles/%s.md) | %d | %d | %s |" % (cell(v["vehicle"]), v["repo"], v["requests"],
                                                                    v["signals"], cell(note)))
        out.append("")
    return "\n".join(out)


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def build(repos, out):
    index = []
    for repo, files in repos.items():
        rec = vehicle_record(repo, files, repos)
        requests = [r for s in rec["sets"] for r in s["requests"]]
        write(out / "vehicles" / (repo + ".md"), vehicle_markdown(rec))
        write(out / "json" / (repo + ".json"), json.dumps(rec, separators=(",", ":"), ensure_ascii=False))
        index.append({"repo": repo, "vehicle": rec["vehicle"], "file": "json/%s.json" % repo,
                      "requests": len(requests), "signals": sum(len(r["signals"]) for r in requests),
                      "layers": rec["layers"]})
    write(out / "INDEX.md", index_markdown(index))
    write(out / "json" / "index.json", json.dumps({"format": FORMAT, "format_version": FORMAT_VERSION,
                                                    "attribution": ATTRIBUTION, "vehicles": index}, indent=1))
    return index


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--src", default="notes/obdb", type=Path, help="OBDb download (scripts/fetch_obdb.py)")
    parser.add_argument("--out", default="notes/obdb_pids", type=Path, help="where to write the reference")
    args = parser.parse_args(argv)
    if not args.src.is_dir():
        sys.exit("%s not found: run scripts/fetch_obdb.py first" % args.src)
    repos = load(args.src)
    if not repos:
        sys.exit("no signalsets under %s: run scripts/fetch_obdb.py first" % args.src)
    index = build(repos, args.out)
    print("%d vehicles written to %s (open INDEX.md). OBDb data is CC BY-SA 4.0: do not commit it." % (
        len(index), args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
