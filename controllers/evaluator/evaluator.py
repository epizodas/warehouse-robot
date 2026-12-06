"""Vertintojas: paruošia scenarijų ir pasyviai matuoja rezultatą; su robotu nesikalba."""

import csv
import json
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "common"))

from controller import Supervisor  # noqa: E402

import site_plan as site  # noqa: E402

# kur rašomi CSV; per WAREHOUSE_RESULTS galima nukreipti kitur
RESULTS = os.environ.get("WAREHOUSE_RESULTS", os.path.join(HERE, "..", "..", "experiments", "results"))
# tikrosios dėžių spalvos pasaulyje; geltona neturi savo zonos, ji turi atsidurti tikrinimo zonoje
TRUE_COLORS = {"red": (0.9, 0.1, 0.1), "green": (0.1, 0.7, 0.1), "blue": (0.1, 0.2, 0.9), "yellow": (0.9, 0.8, 0.1)}
# mažiausias atstumas tarp išmėtytų dėžių (m) ir pusė dėžės dydžio (m)
CRATE_SPACING = 0.6
CRATE_HALF = 0.06


# Prideda eilutes į CSV aplanke RESULTS; jei failas naujas, įrašo antraštę.
def append_rows(name, rows):
    if not rows:
        return
    os.makedirs(RESULTS, exist_ok=True)
    path = os.path.join(RESULTS, name)
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        if new:
            writer.writeheader()
        writer.writerows(rows)


# Prižiūrėtojas (supervisor): paruošia scenarijų ir matuoja rezultatą. Robotui nieko neliepia,
# tik skaito jo būseną ir tikras padėtis.
class Evaluator:
    # Nuskaito nustatymus (aplinkos kintamuosius) ir suranda visas dėžes bei jų tikras spalvas.
    def __init__(self):
        self.sup = Supervisor()
        self.ts = int(self.sup.getBasicTimeStep())
        self.name = os.environ.get("WAREHOUSE_SCENARIO", "demo")
        self.scenario = site.scenario(self.name)
        self.seed = int(os.environ.get("WAREHOUSE_SEED", "1"))
        self.limit = float(os.environ.get("WAREHOUSE_TIME_LIMIT", "600"))
        self.batch = os.environ.get("WAREHOUSE_BATCH") == "1"
        self.run_id = f"{self.name}-{self.seed}"
        self.picker = self.sup.getFromDef("PICKER")
        self.crates = {}
        k = 1
        while self.sup.getFromDef(f"CRATE_{k}") is not None:
            node = self.sup.getFromDef(f"CRATE_{k}")
            rgb = node.getField("appearance").getSFNode().getField("baseColor").getSFColor()
            # spalvos pavadinimas, artimiausias dėžės RGB
            color = min(TRUE_COLORS, key=lambda c: sum((a - b) ** 2 for a, b in zip(rgb, TRUE_COLORS[c])))
            self.crates[f"CRATE_{k}"] = {"node": node, "color": color, "placed_at": None}
            k += 1
        self.drift = []
        self.truth = {}

    # Paruošia paleidimą: išmėto dėžes pagal sėklą ir pašalina nereikalingus objektus.
    def set_up(self):
        sc, rng = self.scenario, random.Random(self.seed)
        x0, x1, y0, y1 = site.RECEIVING
        spots = []
        # atsitiktinės vietos, ne arčiau nei CRATE_SPACING viena nuo kitos; ta pati sėkla – tas pats išdėstymas
        while len(spots) < len(self.crates):
            p = (rng.uniform(x0 + 0.3, x1 - 0.3), rng.uniform(y0 + 0.3, y1 - 0.3))
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > CRATE_SPACING for q in spots):
                spots.append(p)
        for crate, (x, y) in zip(self.crates.values(), spots):
            yaw = math.radians(rng.uniform(-sc["crate_yaw"], sc["crate_yaw"]))
            crate["node"].getField("translation").setSFVec3f([x, y, CRATE_HALF])
            crate["node"].getField("rotation").setSFRotation([0, 0, 1, yaw])
            crate["node"].resetPhysics()
        for flag, name in (("obstacles", "OBSTACLES"), ("pedestrian", "PEDESTRIAN")):
            if not sc[flag] and self.sup.getFromDef(name) is not None:
                self.sup.getFromDef(name).remove()
        print(f"[evaluator] run {self.run_id}: {sc}")

    # Paskutinė roboto būsena (JSON jo customData lauke); {}, jei jos nėra arba ji neišbaigta.
    def robot_status(self):
        try:
            return json.loads(self.picker.getField("customData").getSFString() or "{}")
        except ValueError:
            return {}

    # Kas žingsnį: kurios dėžės padėtos ir kiek roboto apskaičiuota padėtis nutolusi nuo tikrosios.
    def watch(self, status):
        now = self.sup.getTime()
        for crate in self.crates.values():
            x, y, z = crate["node"].getPosition()
            # padėta – guli zonoje ant grindų, nekabo griebtuve
            if site.zone_at(x, y) and z < CRATE_HALF + 0.03:
                crate["placed_at"] = crate["placed_at"] or now
            else:
                crate["placed_at"] = None
        # roboto būsena vėluoja iki 0,5 s: lyginame su tikra padėtimi tą pačią akimirką
        self.truth = {t: p for t, p in self.truth.items() if now - t < 2.0}
        self.truth[round(now, 3)] = self.picker.getPosition()[:2]
        t = status.get("t")
        if t in self.truth:
            (tx, ty), (ex, ey, _) = self.truth.pop(t), status["pose"]
            self.drift.append({"run": self.run_id, "scenario": self.name, "seed": self.seed, "t": round(t, 1),
                               "error_m": round(math.hypot(tx - ex, ty - ey), 4)})

    # Paleidimo pabaiga: po eilutę kiekvienai dėžei (zona, ar teisinga, padėjimo paklaida) ir viena suvestinės eilutė.
    def finish(self, status):
        now = self.sup.getTime()
        rows = []
        for name, crate in self.crates.items():
            x, y, _ = crate["node"].getPosition()
            zone = site.zone_at(x, y)
            wanted = crate["color"] if crate["color"] in site.ZONES else "check"
            # padėjimo paklaida – atstumas iki artimiausios tos zonos vietos
            error = min(math.hypot(x - sx, y - sy) for sx, sy in site.slots(zone)) if zone else None
            rows.append({"run": self.run_id, "scenario": self.name, "seed": self.seed, "crate": name,
                         "color": crate["color"], "zone": zone or "", "correct": zone == wanted,
                         "error_m": "" if error is None else round(error, 4),
                         "placed_at": "" if crate["placed_at"] is None else round(crate["placed_at"], 1)})
        correct = sum(r["correct"] for r in rows)
        in_zone = sum(r["zone"] != "" for r in rows)
        counters = {k: v for k, v in status.items() if k not in ("t", "state", "done", "pose")}
        run = {"run": self.run_id, "scenario": self.name, "seed": self.seed, **self.scenario,
               "sim_time": round(now, 1), "finished": bool(status.get("done")), "crates": len(rows),
               "correct": correct, "wrong_zone": in_zone - correct, "not_in_zone": len(rows) - in_zone, **counters}
        # rezultatus rašo tik bandymai be grafikos; paleidimas lange duomenų nekeičia
        if self.batch:
            append_rows("crates.csv", rows)
            append_rows("runs.csv", [run])
            append_rows("drift.csv", self.drift)
        print(f"[evaluator] {self.run_id} finished at {now:.0f} s: {correct}/{len(rows)} crates in the right zone, "
              f"{in_zone - correct} wrong, {len(rows) - in_zone} not in a zone")
        sys.stdout.flush()

    # Pagrindinis ciklas: paruošia, tada stebi, kol robotas praneša apie pabaigą arba baigiasi laikas.
    # Batch režimu uždaro Webots; kitaip langas veikia toliau.
    def run(self):
        self.sup.step(self.ts)
        self.set_up()
        while self.sup.step(self.ts) != -1:
            status = self.robot_status()
            self.watch(status)
            if status.get("done") or self.sup.getTime() >= self.limit:
                self.finish(status)
                break
        if self.batch:
            self.sup.simulationQuit(0)
            self.sup.step(self.ts)
        while self.sup.step(self.ts) != -1:
            pass


if __name__ == "__main__":
    Evaluator().run()
