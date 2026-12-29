"""Check the Duna run with game telemetry and reconstruct apsides independently from a and e."""
import csv
from itertools import groupby
import re
from pathlib import Path

data = Path(__file__).resolve().parents[1] / "Records"
logs = (data / "DunaFlight.log").read_text(encoding="utf-8-sig").splitlines()
with (data / "DunaFlight.csv").open(encoding="utf-8-sig") as f:
    rows = list(csv.DictReader(f))

def line(key):
    return next(row for row in logs if key in row)

def value(row, key):
    return float(re.search(r"\b" + key + r"=([0-9.Ee+-]+)", row)[1])

goal = value(line("FLIGHT START"), "goal") * 1000
escape = next(r for r in rows if r["body"] == "Sun")
print("Sun at UT", escape["UT"])
assert [b for b, _ in groupby(r["body"] for r in rows)] == ["Kerbin","Sun","Duna"]
entry = next(r for r in rows if r["body"] == "Duna")
assert rows[0]["body"] == "Kerbin" and float(entry["ecc"]) > 1
assert float(rows[-1]["ecc"]) < 1 and rows[-1]["body"] == "Duna"
assert float(rows[-1]["thrust_kN"]) == float(rows[-1]["throttle_cmd"]) == 0
assert all(float(r["warp"]) == 1 for r in rows if float(r["thrust_kN"]) > 0 and r["packed"] == "False")
print("First Duna sample",entry["UT"],"Pe error m",float(entry["pe_m"])-goal)
for stage in "012":
    burn = [r for r in rows if r["phase"] == stage and float(r["thrust_kN"])>0 and r["packed"]=="False"]
    if burn:
        print("stage",stage,"body",burn[0]["body"],"peak kN",max(float(r["thrust_kN"]) for r in burn),"active UT",burn[0]["UT"],burn[-1]["UT"])
finish = line("FLIGHT END")
assert "remaining_nodes=0 success=True" in finish and "body=Duna" in finish
for name in ["pe", "ap"]:
    assert abs(value(finish,name)-float(rows[-1][name+"_m"]))<.001
for key in ["FLIGHT END","COAST body=Duna","[TEST] check","[TEST] oneOrbit"]:
    result = line(key)
    pe, ap = value(result,"pe"), value(result,"ap")
    assert 50000 < pe <= ap
    if "[TEST]" in key:
        a, e, r = [value(result,k) for k in ("sma","eccentricity","radius")]
        assert abs(a*(1-e)-r-pe)<.001 and abs(a*(1+e)-r-ap)<.001
        assert "state=ORBITING" in result and "rails=False" in result
    print(key, "Pe,Ap errors m",round(pe-goal,4),round(ap-goal,4),
          "peak m",round(max(abs(pe-goal),abs(ap-goal)),4))
check, later = line("[TEST] check"),line("[TEST] oneOrbit")
assert value(later,"ut")-value(check,"ut") >= value(check,"period")
print("available delta-v before and after",value(line("dv_available"),"dv_available"),value(later,"dv"))

