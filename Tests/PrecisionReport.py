"""Check the KSP flight logs against the last telemetry sample. Run after the test."""
import csv
import re
from pathlib import Path

base = Path(__file__).resolve().parents[1] / "Records"

def extract(text, name):
    return float(re.search(r"\b" + name + r"=([0-9.Ee+-]+)", text)[1])

def flight(case):
    path = base / ("Precision" + case)
    log = path.with_suffix(".log").read_text(encoding="utf-8-sig")
    log = log[log.rfind("[BF] adjusted copied SAS"):] if "[BF] adjusted copied SAS" in log else log
    end = log.split("FLIGHT END ")[1]
    assert "remaining_nodes=0 success=True" in end
    with path.with_suffix(".csv").open(encoding="utf-8-sig") as stream:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    last = rows[-1]
    assert last["throttle_cmd"] == last["thrust_kN"] == 0
    assert all(0 <= r["throttle_cmd"] <= 1 and r["limiter"] == 100 for r in rows)
    assert all(r["warp"] == 1 for r in rows if r["thrust_kN"] > 0)
    assert abs(last["ap_m"] - extract(end, "ap")) < .001
    assert abs(last["pe_m"] - extract(end, "pe")) < .001
    target = extract(log, "goal") * 1000
    off = [extract(end, x) - target for x in ("pe", "ap")]
    peak = max(r["thrust_kN"] for r in rows)
    print(case, "Pe/Ap (m)", *(round(x, 5) for x in off), "peak kN", peak,
          "miss before/after", extract(end, "miss_before"), extract(end, "miss_after"))
    if "offset_m" in log:
        assert extract(log, "offset_m") < .001
        assert abs(peak - 60) < .01
    if case in ("E","F"):
        brake = max(r["thrust_kN"] for r in rows if r["phase"] == 2)
        print("braking peak kN", brake)
        assert 5.75 < brake < 5.85
    return max(map(abs, off)), extract(log, "ut"), target

if __name__ == "__main__":
    for old, new in (("C", "D"), ("C", "E"), ("A", "B")):
        a, t1, r1 = flight(old)
        b, t2, r2 = flight(new)
        assert t1 == t2 and r1 == r2
        print("max altitude error reduction", round((1-b/a)*100, 2), "%")
    flight("F")
