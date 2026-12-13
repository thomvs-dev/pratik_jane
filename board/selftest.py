# SPDX-License-Identifier: Apache-2.0
"""Run the board tests from the laptop and print a pass/fail table.

  python board/selftest.py --link pico:/dev/ttyACM0                 # Pico bridge does it all
  python board/selftest.py --link pico:COM5 --clk 40e6               # SW0 = 1 (40 MHz)
  python board/selftest.py --link ftdi: --uart /dev/ttyUSB0          # FT232H + USB-UART
  python board/selftest.py --link jtag:                             # only the JTAG cable
  python board/selftest.py --link pico:/dev/ttyACM0 --only uart spi  # name filter
  python board/selftest.py ... --json report.json                    # keep the numbers

Exit code 0 only if every selected test passes.
"""
import argparse
import json
import sys
import time
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from partners import NoPartner, PicoPartner, SerialPartner  # noqa: E402
from pe_host import Host, PicoTransport, open_link  # noqa: E402
from tests import Result, all_tests  # noqa: E402


def run(h, partner, cfg, only=None, log=print):
    results = []
    for name, fn in all_tests(cfg):
        if only and not any(o in name for o in only):
            continue
        t0 = time.time()
        try:
            r = fn(h, partner, cfg)
        except Exception as e:  # noqa: BLE001  (a test crash is a failure, keep going)
            r = Result(name, False, f"crashed: {e!r}")
            log(traceback.format_exc())
        r.metrics["seconds"] = round(time.time() - t0, 3)
        results.append(r)
        mark = "PASS" if r.ok else ("SKIP" if r.detail.startswith("skipped") else "FAIL")
        log(f"{mark:4}  {r.name:15} {r.detail}")
        for k, v in r.metrics.items():
            if k != "seconds":
                log(f"      {k} = {v:.6g}" if isinstance(v, float) else f"      {k} = {v}")
    try:
        h.clean()
    except Exception:  # noqa: BLE001
        pass
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--link", required=True, help="pico:<port>, ftdi:<url> or jtag:[path to xsdb]")
    ap.add_argument("--uart", help="USB-UART port for the UART tests when the link is not a Pico")
    ap.add_argument("--clk", type=float, default=48e6, help="design clock (SW0: 0 = 48e6, 1 = 40e6)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sck", type=float, default=1e6, help="SPI clock for the SPI tests")
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--json")
    a = ap.parse_args()

    link = open_link(a.link, a.clk)
    if a.uart:
        partner = SerialPartner(a.uart)
    elif isinstance(link, PicoTransport):
        partner = PicoPartner(link)
    else:
        partner = NoPartner()
    cfg = {"baud": a.baud, "sck_hz": a.sck}
    h = Host(link, a.clk)
    res = run(h, partner, cfg, a.only)
    link.close()
    n_pass = sum(r.ok for r in res)
    print(f"\n{n_pass}/{len(res)} passed")
    if a.json:
        Path(a.json).write_text(json.dumps([r.__dict__ for r in res], indent=2))
    sys.exit(0 if n_pass == len(res) else 1)


if __name__ == "__main__":
    main()
