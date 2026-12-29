"""Cross-check the archived Duna cases with the flight-scene verification log."""

from launch import ROOT, Planner, csv, re, json, np, TAU, length, dot


def verify():
    log = (ROOT / "joint.log").read_text(encoding="utf-8-sig").splitlines()
    records = log[2:-1]
    ut, deg = (
        float(v) for v in re.search(r"UT=([\d.]+) lon=([-\d.]+)", log[0]).groups()
    )
    i = 0
    for scenario in ["ksc", "higher", "later"]:
        cfg = json.loads((ROOT / (scenario + ".json")).read_text(encoding="utf-8-sig"))
        p = Planner(cfg)
        measured = np.deg2rad(deg)
        predicted = np.deg2rad(-138.31006702208711) + (ut - p.epoch) * p.w
        assert abs(np.sin(predicted - measured)) < 1.0e-6
        with (ROOT / (scenario + ".csv")).open(encoding="utf-8-sig") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) > 1
        peak = 0.0
        for r in rows:
            row = records[i]
            assert row.startswith(f"[JOINT] {i} {r['route']} ")
            i += 1
            vals = {
                k: float(v)
                for k, v in re.findall(r"(duna|capture|brake|pe|ap)=([^ ]+)", row)
            }
            assert np.isfinite(vals["duna"])
            peak = max(peak, abs(vals["pe"] - 100000), abs(vals["ap"] - 100000))
            assert abs(vals["brake"] - float(r["capture"])) < 0.02
            assert abs(vals["capture"] - float(r["capture_ut"])) < 0.05
            if r["route"] == "Mun":
                h = float(re.search(r"Mun\(([^)]+)", row)[1])
                assert abs(h - 1000 * float(r["flyby_alt_km"])) < 0.1
                assert float(r["swing_in"]) < float(r["swing_out"]) < float(r["escape"])
            T, C, L = [float(r[x]) for x in ("depart", "coast", "launch")]
            assert abs(T - L - C - p.ascent) < 1e-6
            assert p.min_coast <= C <= p.limit and p.start <= L - p.epoch <= p.stop
            assert int(C * p.n / TAU) == int(r["laps"])
            # Independently reconstruct insertion at launch longitude and rotate
            # about its initial angular momentum through ascent and coasting.
            lon = p.site + p.w * (L - p.epoch)
            s = np.array(
                [
                    np.cos(lon) * np.cos(p.lat),
                    np.sin(lon) * np.cos(p.lat),
                    np.sin(p.lat),
                ]
            )
            east = np.array([-np.sin(lon), np.cos(lon), 0])
            az = east * np.sin(p.az) + np.cross(s, east) * np.cos(p.az)
            a = p.arc + C * p.n
            r0 = np.array([float(r[k]) for k in ("rx", "ry", "rz")])
            v0 = np.array([float(r[k]) for k in ("vx", "vy", "vz")])
            assert length(r0 - (s * np.cos(a) + az * np.sin(a)) * p.r0) < 0.01
            assert (
                abs(dot(r0, v0)) / length(r0) < 1.0e-8
                and abs(length(v0) - p.v0) < 1.0e-6
            )
        assert peak < 1.0
        print(scenario, len(rows), "peak predicted altitude difference (m)", peak)
        if scenario == "ksc":
            best = next(r for r in rows if r["route"] == "Mun")
            changes = p.retime(best, [0, 120])
            assert all(q["valid"] for q in changes)
            assert abs(changes[0]["total"] - float(best["total"])) < 0.001
            assert abs(changes[1]["launch"] - float(best["launch"]) - 120) < 1.0e-6
            assert not p.retime(best, [-1.0e7])[0]["valid"]
            print("Retiming 120 s", changes[1])
    assert log[-1] == f"[JOINT] done {i}" and i == len(records)


if __name__ == "__main__":
    verify()
