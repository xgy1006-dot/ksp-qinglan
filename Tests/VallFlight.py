"""Check archived QLVall01 using KSP saves independently of controller orbital telemetry."""
from pathlib import Path
import re
from math import log

ROOT = Path(__file__).resolve().parents[1] / "Records" / "VallLive"
read = lambda name: (ROOT / name).read_text(encoding="utf-8-sig")
def field(data, key):
    return re.search(r"(?m)^\s*" + key + r" = (.+)$", data)[1]

def state(name):
    raw = read("QLVall01/" + name + ".sfs")
    candidates = re.split(r"(?m)^\s*VESSEL\s*\n\s*\{", raw)[1:]
    ship, = [x for x in candidates if field(x, "name") == "QL-J5A"]
    units = re.findall(r"name = (?:LiquidFuel|Oxidizer)\s+amount = ([\d.eE+-]+)", ship)
    assert len(units)==4
    a,e = (float(field(ship,k)) for k in ("SMA","ECC"))
    ref = int(field(ship,"REF"))
    r = {1:600000,8:6000000,10:300000}[ref]
    pe,ap = a*(1-e)-r,a*(1+e)-r
    fuel = .005*sum(map(float,units))
    mass = 10.71+fuel
    t = float(field(raw,"UT"))
    print(f"{name:7} UT {t:.3f} ref {ref:2d} pe {pe:.3f} ap {ap:.3f} fuel {fuel:.6f} t")
    return t,ref,pe,ap,mass,field(ship,"pid"),field(ship,"sit")

def verify():
    track = read("VallTrack.log")
    logbook = read("flight.log")
    assert track.count("END True")==1 and "ERROR" not in track
    assert re.findall(r"FLYBY (\w+)",logbook)==["Eve","Duna","Eve"]
    assert logbook.count("[QLAero] exit")==1 and "[QLM] complete 0" in logbook
    rows = [state(k) for k in ("park","jool","coast","exit","raised","vallIn","final")]
    assert len(set(row[5] for row in rows))==1
    assert all(i[0]<j[0] and i[4]>=j[4]-1e-6 for i,j in zip(rows,rows[1:]))
    assert [row[1] for row in rows]==[1,8,8,8,8,10,10]
    assert rows[3][2]<200000<rows[4][2] and rows[-1][-1]=="ORBITING"
    assert abs(rows[2][4]-rows[3][4])<1e-6
    end=track.split("END True")[1]
    get = lambda k: float(re.search(r"\b"+k+r"=([\d.eE+-]+)",end)[1])
    assert all(abs(saved-get(key))<.01 for key,saved in zip(("Pe","Ap","m"),rows[-1][2:5]))
    assert max(abs(x-100000) for x in rows[-1][2:4])<3
    ve=350*9.80665
    cost=ve*log(rows[0][4]/rows[-1][4])
    assert abs(cost-get("upper"))<.2
    assert abs(get("asc")+get("upper")-get("total"))<1e-6
    print(f"Upper stage mass check {cost:.5f} m/s, thrust integral {get('upper'):.5f}, difference {get('upper')-cost:+.5f}")
    print(f"Remaining ideal {ve*log(rows[-1][4]/10.71):.2f} m/s, single vacuum stage")
    print("PASS")

if __name__=="__main__":
    verify()
