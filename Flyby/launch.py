"""Launch -> circular parking -> optional unpowered Mun flyby -> solar transfer.
All angles in radians internally. All lengths in m, times relative to one snapshot.
No active vessel or fixed burn epoch is used. Stock KSP reference frame only.
"""

import argparse
import csv
import json
import re
from pathlib import Path
import numpy as np
from numpy import sqrt, cos, sin, cross, pi
from kepler import dot, length, unit, mul, elements, mean, state, drift, outbound

ROOT = Path(__file__).resolve().parent
DAY = 21600.0
TAU = 2 * pi


def angle(r):
    return np.arctan2(r[..., 1], r[..., 0])


def wrap(a):
    return (a + pi) % TAU - pi


def xy(a, z=0.0):
    return np.stack(np.broadcast_arrays(cos(a), sin(a), z), axis=-1)


def plane(r, v):
    return unit(cross(r, v))


def rotate(r, tangent, arc):
    return mul(r, cos(arc)) + mul(tangent, sin(arc))


def load_bodies(folder=ROOT):
    with (folder / "bodies.csv").open(encoding="utf-8-sig") as f:
        bodies = {
            r[0]: np.array(r[1:], float)
            for r in list(csv.reader(f))[1:]
            if r[0] != "Vessel"
        }
    site = (folder / "site.log").read_text(encoding="utf-8-sig")
    a = re.search(r"ut=([\d.]+) angle_deg=([-\d.]+) rotation=([\d.]+)", site)
    b = re.search(r"LaunchPad LaunchPad lat=([-\d.]+) lon=([-\d.]+).*ok=True", site)
    ut, greenwich, period = map(float, a.groups())
    if any(abs(v[0] - ut) > 0.001 for v in bodies.values()):
        raise ValueError("Site and ephemerides must share an epoch")
    return bodies, ut, greenwich, period, *map(float, b.groups())


class Planner:
    def __init__(self, c):
        self.c = c
        self.b, self.epoch, zero, period, lat, lon = load_bodies()
        self.w = TAU / period
        self.lat = np.deg2rad(c.get("latitude_deg", lat))
        self.site = np.deg2rad(zero + c.get("longitude_deg", lon))
        self.az = np.deg2rad(c["inertial_heading_deg"])
        self.arc = np.deg2rad(c["ascent_arc_deg"])
        self.ascent = c["ascent_s"]
        self.target = c["target"]
        self.K, self.M, self.S, self.D = [
            self.b[k][1] for k in ("Kerbin", "Mun", "Sun", self.target)
        ]
        self.rm, self.sm = self.b["Mun"][2:4]
        self.sk = self.b["Kerbin"][3]
        self.rd, self.sd = self.b[self.target][2:4]
        self.rp = self.rd + c["capture_km"] * 1000
        self.r0 = self.b["Kerbin"][2] + c["parking_km"] * 1000
        self.v0 = sqrt(self.K / self.r0)
        self.n = self.v0 / self.r0
        self.R = length(self.b["Mun"][4:7])
        self.wm = sqrt(self.K / self.R**3)
        self.phim = angle(self.b["Mun"][4:7])
        self.start = c.get("start_ut", self.epoch) - self.epoch
        self.stop = self.start + DAY * c["launch_days"]
        self.min_coast = c["setup_s"]
        self.limit = c["max_coast_s"]
        self.min_alt = 1000 * c["min_flyby_km"]
        self.aK = self.sma("Kerbin")
        self.aD = self.sma(self.target)
        self.half = pi * sqrt(((self.aK + self.aD) / 2) ** 3 / self.S)
        self.syn = TAU / abs(sqrt(self.S / self.aK**3) - sqrt(self.S / self.aD**3))
        self.excess = sqrt(self.S / self.aK) * (
            sqrt(2 * self.aD / (self.aD + self.aK)) - 1
        )
        if not (
            self.target in ("Duna", "Eve", "Dres", "Jool", "Moho", "Eeloo")
            and 71000 <= self.r0 - 600000 <= 4000000
            and self.n > self.w
            and 0 < self.ascent
            and 0 <= self.arc < pi
            and self.min_alt >= 10000
            and 0 <= self.min_coast < self.limit
            and self.stop > self.start
            and abs(self.lat) < np.deg2rad(30)
            and abs(self.az - pi / 2) < np.deg2rad(25)
            and {"Duna": 60, "Eve": 100, "Jool": 210}.get(self.target, 10)
            <= c["capture_km"]
            < self.sd * 0.5 / 1000
        ):
            raise ValueError(
                "Unsupported parking, site, heading, target or time domain"
            )

    def sma(self, key):
        q = self.b[key]
        return 1 / (2 / length(q[4:7]) - dot(q[7:10], q[7:10]) / self.S)

    def body(self, key, t):
        b = self.b[key]
        if key == "Mun":
            a = self.phim + self.wm * t
            return xy(a) * self.R, xy(a + pi / 2) * (self.R * self.wm)
        return drift(b[4:7], b[7:10], self.S, t)

    def parking(self, t, coast):
        # The site turns with Kerbin until launch. From launch to insertion,
        # the ascent profile specifies an inertial downrange arc.
        launch = t - coast - self.ascent
        lon = self.site + self.w * launch
        q = xy(lon, np.tan(self.lat)) * cos(self.lat)
        east = xy(lon + pi / 2)
        tangent = east * sin(self.az) + cross(q, east) * cos(self.az)
        u = self.arc + self.n * coast
        return rotate(q, tangent, u), rotate(tangent, -q, u)

    def launch_phase(self, t, lon, coast_id):
        # Solve for coast duration using the projected longitude, including
        # inclination. Keep the selected integer branch during refinement.
        base = lon - self.site - self.w * (t - self.ascent) - self.arc
        coast = (base + TAU * coast_id) / (self.n - self.w)
        for _ in range(5):
            q, v = self.parking(t, coast)
            slope = self.n * cross(q, v)[..., 2] / (1 - q[..., 2] ** 2) - self.w
            coast += wrap(lon - angle(q)) / slope
        return coast

    def encounter_longitude(self, t, p, n, gap):
        # Set the projected angular separation at the lunar orbit. The actual
        # sphere crossing, flight time and periapsis are computed below.
        speed2 = (self.v0 + p) ** 2 + n * n
        e = self.r0 * speed2 / self.K - 1
        f = np.arccos((self.r0 * (1 + e) / self.R - 1) / e)
        dt = mean(e, f) * sqrt(abs(self.r0 / (1 - e)) ** 3 / self.K)
        return self.phim + self.wm * (t + dt) + gap / self.R - f

    def swing(self, t, r, v):
        K = self.K
        x, y, e, p, f0 = elements(r, v, K)
        scale = sqrt(abs(p / (1 - e * e)) ** 3 / K)
        f = np.arccos((p / (self.R - self.sm * 0.78) - 1) / e)
        for _ in range(8):
            u, w = state(x, y, e, p, f, K)
            ts = t + scale * (mean(e, f) - mean(e, f0))
            q, b = self.body("Mun", ts)
            dr = u - q
            vel = w - b
            f -= (
                (length(dr) - self.sm)
                * length(dr)
                / dot(dr, vel)
                * sqrt(K * p)
                / dot(u, u)
            )
        l, c, dt, peri = outbound(dr, vel, self.M, self.sm)
        te = ts + dt
        q, b = self.body("Mun", te)
        out, ov, dt2, _ = outbound(q + l, b + c, K, self.sk)
        good = (
            (abs(length(dr) - self.sm) < 0.01)
            & (dot(dr, vel) < 0)
            & (dt > 0)
            & (ts > t)
            & (dt2 > 0)
            & (dot(q + l, b + c) > 0)
            & (dot(vel, vel) > 2 * self.M / self.sm)
        )
        return te + dt2, out, ov, peri - self.rm, good, ts, te

    def aim(self, tx, r, v, ti):
        pos, vel = drift(r, v, self.S, ti - tx)
        q, w = self.body(self.target, ti)
        rel = vel - w
        impact = self.rp * sqrt(
            1 + 2 * self.D * (1 / self.rp - 1 / self.sd) / dot(rel, rel)
        )
        offset = mul(unit(cross(rel, cross(q, w))), impact) - mul(
            unit(rel), sqrt(self.sd**2 - impact**2)
        )
        speed = sqrt(dot(rel, rel) + 2 * self.D * (1 / self.rp - 1 / self.sd))
        return pos - q - offset, speed - sqrt(self.D / self.rp)

    def evaluate(self, z, case):
        via, anchor, gap, arrival, branch = case
        u, p, n = z.T
        if via:
            t = anchor + u * 1000
            targetlon = self.encounter_longitude(t, p, n, gap)
        else:
            t = anchor
            targetlon = u * 0.01
        coast = self.launch_phase(t, targetlon, branch)
        q, d = self.parking(t, coast)
        r = q * self.r0
        v = mul(d, self.v0 + p) + mul(cross(q, d), n)
        if via:
            tx, o, ov, h, good, ts, te = self.swing(t, r, v)
        else:
            o, ov, dt, _ = outbound(r, v, self.K, self.sk)
            tx = t + dt
            h = ts = te = np.zeros_like(tx)
            good = dt > 0
        a, b = self.body("Kerbin", tx)
        miss, brake = self.aim(tx, a + o, b + ov, arrival)
        good &= (
            (abs(wrap(angle(q) - targetlon)) < 1e-8)
            & (tx < arrival)
            & (p > 0)
            & (brake > 0)
        )
        return miss, brake, t, coast, tx, h, good, ts, te, q, d

    def centers(self):
        # Find recurring Hohmann-like opposition dates from moving ephemerides.
        t = np.linspace(
            self.start - 0.5 * self.syn,
            self.stop + 0.5 * self.syn,
            int(300 * (self.stop - self.start) / self.syn) + 301,
        )
        err = dot(
            unit(self.body("Kerbin", t)[0]),
            unit(self.body(self.target, t + self.half)[0]),
        )
        return t[1:-1][(err[1:-1] < err[:-2]) & (err[1:-1] <= err[2:])]

    def seeds(self, via):
        vc = sqrt(self.excess**2 + 2 * self.K / self.r0) - self.v0
        t0 = self.centers()
        if not len(t0):
            return
        moon_period = TAU / (self.wm - sqrt(self.S / self.aK**3))
        offsets = np.arange(-4, 5)
        # Build energy / impact parameter seeds without any known transfer date.
        if via:
            gap, speed, delay, base, k = np.meshgrid(
                -np.array([320, 475, 750, 1200, 1700]) * 1000.0,
                vc - np.array([15.0, 50.0, 95.0, 140.0]) * min(1.0, self.v0 / 2000),
                self.c["transfer_fractions"],
                t0,
                offsets,
                indexing="ij",
            )
        else:
            gap, speed, delay, base, k = np.meshgrid(
                [0.0],
                [vc],
                self.c["transfer_fractions"],
                t0,
                np.arange(-12, 13) * 0.33,
                indexing="ij",
            )
        gap, p, delay, base, k = [a.ravel() for a in (gap, speed, delay, base, k)]
        t = base + k * moon_period
        n = np.zeros_like(p)

        def along(t):
            return angle(self.body("Kerbin", t)[1]) + (pi if self.excess < 0 else 0)

        if via:
            longitude = self.encounter_longitude(t, p, n, gap)
            tx, r, v, h, ok, *_ = self.swing(
                t, xy(longitude) * self.r0, mul(xy(longitude + pi / 2), self.v0 + p)
            )
            t = t + wrap(along(tx) - angle(v)) * moon_period / TAU
            longitude = self.encounter_longitude(t, p, n, gap)
            u = np.zeros_like(p)
            mask = ok & (h > 0)
        else:
            r = xy(n) * self.r0
            _, ov, dt, _ = outbound(
                r, mul(xy(n + pi / 2), self.v0 + p), self.K, self.sk
            )
            longitude = along(t + dt) - angle(ov)
            u = longitude * 100
            mask = dt > 0
        arr = t + delay * self.half
        mask &= (t >= self.start - 20000) & (t <= self.stop + self.limit + 20000)
        base = longitude - self.site - self.w * (t - self.ascent) - self.arc
        branch = np.ceil((self.min_coast * (self.n - self.w) - base) / TAU)
        nbranch = (
            int(np.ceil((self.limit - self.min_coast) * (self.n - self.w) / TAU)) + 1
        )
        for j in range(-1, nbranch + 1):
            coast = (base + TAU * (branch + j)) / (self.n - self.w)
            idx = mask & (coast > self.min_coast - 8000) & (coast < self.limit + 8000)
            if idx.any():
                yield (
                    np.stack([u, p, n], axis=1)[idx],
                    (via, t[idx], gap[idx], arr[idx], branch[idx] + j),
                )

    def clear_moon(self, t, r, v, mu, key, inward=False, reverse=False):
        # Cross the radial shell occupied by the moon. For an outbound/inbound
        # monotone arc, all possible encounters are inside this interval.
        # Pad the SOI by half a sample's maximum relative motion.
        sat = self.b[key]
        x, y, e, p, f0 = elements(r, v, mu)
        _, _, em, pm, _ = elements(sat[4:7], sat[7:10], mu)
        low = pm / (1 + em) - sat[3]
        high = pm / (1 - em) + sat[3]
        sign = -1 if inward and not reverse else 1
        scale = sqrt(abs(p / (1 - e * e)) ** 3 / mu)
        safe_start = length(r) >= high if inward else length(r) <= low
        f1 = sign * np.arccos((p / (high if inward else low) - 1) / e)
        f2 = sign * np.arccos((p / (low if inward else high) - 1) / e)
        if inward and not reverse:
            f2 = np.where(p / (1 + e) >= low, 0, f2)
        outside = (
            (p / (1 + e) > high)
            if inward and not reverse
            else np.zeros_like(e, dtype=bool)
        )
        count = 32
        maxspeed = sqrt(mu * (2 / low - (1 - e**2) / p)) + sqrt(mu * (1 + em) ** 2 / pm)
        padding = (f2 - f1) * high**2 / sqrt(mu * p) * maxspeed / (2 * count)
        if reverse:
            f1, f2 = f2, f1
        clear = safe_start & (sign * dot(r, v) > -1e-4) & (f2 >= f1)
        for u in np.linspace(0, 1, count + 1):
            f = f1 + u * (f2 - f1)
            ship, _ = state(x, y, e, p, f, mu)
            moon, _ = drift(
                sat[4:7], sat[7:10], mu, t + (mean(e, f) - mean(e, f0)) * scale
            )
            clear &= length(ship - moon) > sat[3] + padding
        return clear | outside

    def screen(self, via, t, p, n, q, d, ts, te, tx, ti):
        r = q * self.r0
        v = mul(d, self.v0 + p) + mul(cross(q, d), n)
        valid = np.ones_like(t, dtype=bool)
        if via:
            # Reverse the outgoing arc at the Kerbin SOI for the Minmus test.
            _, o, ov, _, _, _, _ = self.swing(t, r, v)
        else:
            valid &= self.clear_moon(t, r, v, self.K, "Mun")
            o, ov, _, _ = outbound(r, v, self.K, self.sk)
        valid &= self.clear_moon(tx, o, ov, self.K, "Minmus", inward=True, reverse=True)
        a, b = self.body("Kerbin", tx)
        sr, sv = drift(a + o, b + ov, self.S, ti - tx)
        planet, speed = self.body(self.target, ti)
        u, w = sr - planet, sv - speed
        _, _, e, p, f = elements(u, w, self.D)
        valid &= (e > 1) & (dot(u, w) < 0) & (abs(p / (1 + e) - self.rp) < 1.0)
        if self.target in ("Duna", "Eve"):
            valid &= self.clear_moon(
                ti,
                u,
                w,
                self.D,
                "Ike" if self.target == "Duna" else "Gilly",
                inward=True,
            )
        return valid, ti - mean(e, f) * sqrt(abs(p / (1 - e * e)) ** 3 / self.D)

    def refine(self, z, case, model=None):
        model = model or self.evaluate
        # Match the SOI entry position in three axes. One free variable is
        # departure epoch for a lunar pass, parking longitude for a direct leg.
        best = z.copy()
        norm = np.full(len(z), np.inf)
        for it in range(14):
            miss = model(z, case)[0]
            nd = length(miss)
            take = nd < norm
            best[take] = z[take]
            norm[take] = nd[take]
            done = nd < 0.02
            if done.all():
                break
            steps = np.array([0.00001, 0.0001, 0.0001])
            jac = np.stack(
                [
                    (model(z + step, case)[0] - miss) / s
                    for step, s in zip(np.diag(steps), steps)
                ],
                axis=-1,
            )
            ok = (
                np.isfinite(jac).all(axis=(1, 2))
                & (abs(np.linalg.det(jac)) > 1.0e-8)
                & ~done
            )
            jac[~ok] = np.eye(3)
            d = np.linalg.solve(jac, np.where(ok[:, None], miss, 0.0)[..., None])[
                ..., 0
            ]
            z -= mul(d, 1 / np.maximum(1, length(d) / 100))
        if model == self.fixed:
            improved = length(model(z, case)[0]) < norm
            best[improved] = z[improved]
            return best
        return z

    def fixed(self, z, case):
        launch, t0, arrival, via = case
        dt, p, n = z.T
        t = t0 + dt
        c = t - self.ascent - launch
        q, d = self.parking(t, c)
        r = q * self.r0
        v = mul(d, self.v0 + p) + mul(cross(q, d), n)
        if via:
            tx, o, ov, h, good, ts, te = self.swing(t, r, v)
        else:
            o, ov, tau, _ = outbound(r, v, self.K, self.sk)
            tx = t + tau
            good = tau > 0
            h = ts = te = np.zeros_like(t)
        a, b = self.body("Kerbin", tx)
        miss, brake = self.aim(tx, a + o, b + ov, arrival)
        return miss, brake, t, c, tx, h, good, ts, te, q, d

    def retime(self, row, offsets):
        # Re-solve for a fixed launch and fixed arrival. Nominal time shift
        # cancels the longitude change for an equatorial circular orbit.
        offsets = np.atleast_1d(offsets).astype(float)
        depart = float(row["depart"]) - self.epoch
        t0 = float(row["launch"]) - self.epoch + offsets
        via = row["route"] == "Mun"
        ti = np.full_like(t0, float(row["arrival_soi"]) - self.epoch)
        case = t0, depart, ti, via
        z = np.tile([0.0, float(row["prograde"]), float(row["normal"])], (len(t0), 1))
        z[:, 0] = offsets * (1 - self.w / self.n)
        with np.errstate(all="ignore"):
            # Sun-centred metres can oscillate near floating-point resolution.
            # Keep the best iterate for each sample independently.
            z = self.refine(z, case, self.fixed)
            miss, b, t, c, tx, h, g, ts, te, q, d = self.fixed(z, case)
            good = (
                g
                & (c >= self.min_coast)
                & (c <= self.limit)
                & (t0 >= self.start)
                & (t0 <= self.stop)
                & (length(miss) < 0.1)
                & (tx < ti)
                & (z[:, 1] > 0)
                & (b > 0)
            )
            safe, peri = self.screen(via, t, z[:, 1], z[:, 2], q, d, ts, te, tx, ti)
            if via:
                good &= h >= self.min_alt
        return [
            dict(
                delay_s=lag,
                valid=bool(ok),
                launch=t0[i] + self.epoch,
                depart=t[i] + self.epoch,
                coast=c[i],
                prograde=z[i, 1],
                normal=z[i, 2],
                total=length(z[i, 1:]) + b[i],
                altitude=h[i] / 1000,
                capture=peri[i] + self.epoch,
                fit_m=length(miss[i]),
            )
            for i, (lag, ok) in enumerate(zip(offsets, good & safe))
        ]

    def solve(self, via):
        seen = set()
        for z, case in self.seeds(via):
            z = self.refine(z, case)
            miss, brake, t, c, tx, h, good, ts, te, q, d = self.evaluate(z, case)
            launch = t - c - self.ascent
            dv = length(z[:, 1:])
            valid = (
                good & (length(miss) < 0.1) & (c >= self.min_coast) & (c <= self.limit)
            )
            valid &= (launch >= self.start) & (launch <= self.stop)
            if via:
                valid &= h >= self.min_alt
            ids = np.where(valid)[0]
            if not len(ids):
                continue
            safe, peri = self.screen(
                via,
                t[ids],
                z[ids, 1],
                z[ids, 2],
                q[ids],
                d[ids],
                ts[ids],
                te[ids],
                tx[ids],
                case[3][ids],
            )
            for i, arrival in zip(ids[safe], peri[safe]):
                key = tuple(
                    round(float(x), 1) for x in (t[i], launch[i], case[3][i], dv[i])
                )
                if key in seen:
                    continue
                seen.add(key)
                yield dict(
                    route="Mun" if via else "direct",
                    launch=self.epoch + launch[i],
                    insertion=self.epoch + launch[i] + self.ascent,
                    coast=c[i],
                    laps=int(self.n * c[i] / TAU),
                    depart=self.epoch + t[i],
                    prograde=z[i, 1],
                    normal=z[i, 2],
                    departure_dv=dv[i],
                    swing_in=self.epoch + ts[i] if via else "",
                    swing_out=self.epoch + te[i] if via else "",
                    flyby_alt_km=h[i] / 1000 if via else "",
                    escape=self.epoch + tx[i],
                    arrival_soi=self.epoch + case[3][i],
                    capture=brake[i],
                    total=brake[i] + dv[i],
                    fit_m=length(miss[i]),
                    **dict(
                        zip(
                            ("rx", "ry", "rz", "vx", "vy", "vz"),
                            [*(q[i] * self.r0), *(d[i] * self.v0)],
                        )
                    ),
                    capture_ut=self.epoch + arrival,
                )


def run(config, out):
    p = Planner(config)
    print(
        "Hohmann centers (UT)",
        p.centers() + p.epoch,
        "parking period",
        TAU / p.n,
        flush=True,
    )
    with np.errstate(all="ignore"):
        rows = []
        for via in (False, True):
            batch = sorted(p.solve(via), key=lambda r: r["total"])
            print(
                "via Mun" if via else "direct",
                len(batch),
                "best",
                round(float(batch[0]["total"]), 3) if batch else None,
                flush=True,
            )
            rows.extend(batch)
    if not rows:
        raise ValueError("No solution in searched branches")
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("scenario", type=Path, nargs="?", default=ROOT / "ksc.json")
    args = parser.parse_args()
    run(
        json.loads(args.scenario.read_text(encoding="utf-8-sig")),
        args.scenario.with_suffix(".csv"),
    )
