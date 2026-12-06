# Roboto užduotis: kamera randa dėžes priėmimo zonoje, robotas kiekvieną nuveža
# į jos spalvos zoną. Paleidžia Webots (valdiklis „bot“).

import json
import math
import os
import sys
from collections import Counter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))

from controller import Robot

import site_plan as site 
from motion import Driver, wrap
from vision import find_crates, to_world

# griebtuvo keltuvo padėtys (m): neigiama – aukštyn, teigiama – žemyn
LIFT_UP, LIFT_MIDDLE, LIFT_DOWN = -0.05, 0.0, 0.05
# pirštų padėtys: 0,1 – atidaryti, 0 – suspausti
FINGERS_OPEN, FINGERS_CLOSED = 0.1, 0.0
# daugiau nei 2 N pirštuose – kažką laikome (tuščias suspaudimas ~0 N, dėžė ~10 N)
GRIP_FORCE = 2.0
# atstumo jutiklis rodo 3 cm – dėžė jau tarp pirštų
GRASP_DISTANCE = 0.03
# kiek radianų robotas pasisuka į kiekvieną pusę nuo vakarų, ieškodamas dėžių
SCAN_SWEEP = 0.9
# artėjimo kampai (rad): tiesiai, tada ±20° ir ±40°; griebtuvas išlaiko tik iki ~10° pasuktą
# dėžę, o dėžė atrodo vienodai kas 90°, todėl taip apimami visi atvejai
APPROACH_ANGLES = [0.0, 0.35, -0.35, 0.7, -0.7]
MAX_MISSES = len(APPROACH_ANGLES)
DEBUG = os.environ.get("WAREHOUSE_DEBUG") == "1"


# Būsenų mašina: kiekviena būsena turi metodą do_<BŪSENA>, kuris kviečiamas kas 16 ms žingsnį.
class Picker:
    # Prijungia įrenginius ir pradeda nuo GOTO_LOOKOUT.
    def __init__(self):
        self.robot = Robot()
        self.ts = int(self.robot.getBasicTimeStep())
        self.scenario = site.scenario(os.environ.get("WAREHOUSE_SCENARIO", "demo"))
        self.drive = Driver(self.robot, self.ts, self.scenario["pose"], site.START)
        self.camera = self.robot.getDevice("camera")
        self.camera.enable(2 * self.ts)
        self.front = self.robot.getDevice("front distance")
        self.front.enable(self.ts)
        self.lift = self.robot.getDevice("lift motor")
        self.fingers = [self.robot.getDevice("finger motor::left"), self.robot.getDevice("finger motor::right")]
        self.fingers[0].enableForceFeedback(self.ts)

        # skaitikliai, kuriuos vertintojas įrašo į runs.csv
        self.counters = {"placed": 0, "grasps": 0, "misses": 0, "drops": 0, "skipped": 0, "unknown": 0}
        # kiek dėžių padėta kiekvienoje zonoje; pagal tai renkama kita laisva vieta
        self.fill = Counter()
        # vietos ant grindų, kur dėžės paimti nepavyko
        self.trouble = []
        self.lookout = 0
        self.empty_lookouts = 0
        self.target = None
        self.lineups = 0
        self.misses = 0
        # spalvų balsai: kiekvienas kameros kadras balsuoja už matomą spalvą
        self.votes = Counter()
        self.heading = math.pi
        self.last_seen = 0.0
        self.job = None
        self.grip_lost = None
        self.done = False
        self.last_report = -1.0
        self.state = None
        self.enter("GOTO_LOOKOUT")

    # Simuliacijos laikas sekundėmis.
    def now(self):
        return self.robot.getTime()

    # Pereina į kitą būseną: išveda žurnale, paleidžia būsenos laikmatį iš naujo,
    # atstato važiavimo tikslą ir pažymi vietą (nuo jos matuojama atbulinė eiga).
    def enter(self, state, why=""):
        print(f"[picker] {self.now():6.1f} s  {self.state} -> {state}  {why}")
        self.state, self.since = state, self.now()
        self.drive.reset_goal()
        self.mark = (self.drive.x, self.drive.y)

    # Kiek sekundžių praėjo nuo dabartinės būsenos pradžios.
    def elapsed(self):
        return self.now() - self.since

    # Nustato keltuvą ir abu pirštus.
    def gripper(self, lift, fingers):
        self.lift.setPosition(lift)
        for f in self.fingers:
            f.setPosition(fingers)

    # True, kai pirštai jaučia pasipriešinimą, t. y. laiko dėžę.
    def holding(self):
        return abs(self.fingers[0].getForceFeedback()) > GRIP_FORCE

    # Kiek kartų nepavyko paimti dėžės 35 cm spinduliu nuo šios vietos.
    def failures_near(self, x, y):
        return sum(math.hypot(x - tx, y - ty) < 0.35 for tx, ty in self.trouble)

    # Dėžės, kurias verta imti: kameros dėmės paverčiamos salės koordinatėmis ir paliekamos,
    # jei guli priėmimo zonoje ir nebuvo dukart atmestos.
    def crates_in_view(self):
        x, y, yaw = self.drive.pose()
        # IMU pokrypis pataiso atstumo įvertį
        pitch = self.drive.imu.getRollPitchYaw()[1]
        found = []
        for blob in find_crates(self.camera):
            seen = blob.floor_position(pitch)
            if seen is None:
                continue
            # +0,06 m: nuo dėžės priekinio krašto iki jos centro
            cx, cy = to_world(x, y, yaw, seen[0] + 0.06, seen[1])
            if site.in_receiving(cx, cy, margin=0.3) and self.failures_near(cx, cy) < 2:
                found.append((blob, (cx, cy)))
        return found

    # Atsisako šios dėžės ir įsimena vietą; antrą kartą toje pačioje vietoje
    # dėžė praleidžiama visam laikui (paliekama žmogui).
    def give_up(self, why):
        self.trouble.append(self.target)
        if self.failures_near(*self.target) == 2:
            self.counters["skipped"] += 1
        self.gripper(LIFT_MIDDLE, FINGERS_OPEN)
        self.enter("GOTO_LOOKOUT", why)

    # Kas 0,5 s paskelbia būseną JSON formatu roboto customData lauke:
    # ją skaito vertintojas, rodo Webots.
    def report(self):
        x, y, yaw = self.drive.pose()
        status = {"t": round(self.now(), 3), "state": self.state, "done": self.done,
                  "pose": [round(x, 3), round(y, 3), round(yaw, 3)],
                  "travelled": round(self.drive.travelled, 2), "min_clearance": round(self.drive.min_clearance, 3),
                  **self.counters, **self.drive.counters}
        self.robot.setCustomData(json.dumps(status))
        if DEBUG:
            print(f"[picker]   {self.now():6.1f} {self.state:12s} {self.drive.mode:7s} x={x:+.2f} y={y:+.2f} "
                  f"yaw={yaw:+.2f} front={self.front.getValue():.3f} grip={self.fingers[0].getForceFeedback():+.1f} N "
                  f"target={self.target and tuple(round(v, 2) for v in self.target)}")

    # Važiuoja į dabartinį stebėjimo tašką ir atsisuka į vakarus (į priėmimo zoną).
    def do_GOTO_LOOKOUT(self):
        self.gripper(LIFT_MIDDLE, FINGERS_OPEN)
        x, y = site.LOOKOUTS[self.lookout]
        if self.drive.go_to(x, y, math.pi):
            self.enter("SCAN")

    # Žvalgosi: vakarai, kairė, dešinė, vakarai (po 2,5 s). Pamatė dėžę – LINE_UP.
    # Nieko nerado nė viename taške – DONE.
    def do_SCAN(self):
        crates = self.crates_in_view()
        if crates:
            # rytiniausia iš matomų dėžių: tarp jos ir roboto nestovi kitos matomos dėžės;
            # renkamės vos pamatę, todėl dėžė, dar esanti už kadro krašto, gali stovėti kelyje (baseline-5)
            blob, self.target = max(crates, key=lambda c: c[1][0])
            self.empty_lookouts, self.lineups, self.misses, self.votes = 0, 0, 0, Counter()
            self.enter("LINE_UP", f"{blob.color} crate at ({self.target[0]:+.2f}, {self.target[1]:+.2f})")
            return
        targets = [math.pi, math.pi + SCAN_SWEEP, math.pi - SCAN_SWEEP, math.pi]
        self.drive.turn_to(targets[min(int(self.elapsed() // 2.5), len(targets) - 1)])
        if self.elapsed() > 2.5 * len(targets):
            self.empty_lookouts += 1
            if self.empty_lookouts >= len(site.LOOKOUTS):
                self.enter("DONE", "no crates left")
            else:
                self.lookout = (self.lookout + 1) % len(site.LOOKOUTS)
                self.enter("GOTO_LOOKOUT", "nothing here")

    # Artėjimo kryptis: kiekvienas nepataikymas parenka kitą kampą iš APPROACH_ANGLES.
    def approach_heading(self):
        return math.pi + APPROACH_ANGLES[min(self.misses, MAX_MISSES - 1)]

    # Atsistoja 0,75 m prieš dėžę, atsisukęs į ją. Iš arti pažiūri dar kartą ir,
    # jei dėžė daugiau nei 4 cm į šoną, išsirikiuoja iš naujo (ne daugiau kaip 2 kartus).
    def do_LINE_UP(self):
        tx, ty = self.target
        h = self.approach_heading()
        if not self.drive.go_to(tx - site.LINE_UP * math.cos(h), ty - site.LINE_UP * math.sin(h), h,
                                tolerance=0.03):
            if self.elapsed() > 40:
                self.give_up("cannot get to the crate")
            return
        near = [c for c in self.crates_in_view() if math.hypot(c[1][0] - tx, c[1][1] - ty) < 0.3]
        if not near:
            self.give_up("crate not where I expected it")
            return
        self.target = min(near, key=lambda c: abs(c[0].offset))[1]
        # šoninis nuokrypis: kiek dėžė nutolusi nuo roboto judėjimo linijos
        side = -(self.target[0] - self.drive.x) * math.sin(h) + (self.target[1] - self.drive.y) * math.cos(h)
        if abs(side) > 0.04 and self.lineups < 2:
            self.lineups += 1
            self.enter("LINE_UP", "correcting")
        else:
            self.start_approach(h)

    # Pradeda galutinį artėjimą nurodyta kryptimi ir atstato jo laikmačius.
    def start_approach(self, heading, why=""):
        self.heading, self.last_seen, self.close_since = heading, self.now(), None
        self.enter("APPROACH", why)

    # Vizualinis valdymas: lėtai važiuoja tiesiai, laikydamas dėžę vaizdo viduryje,
    # kol atstumo jutiklis parodo 3 cm.
    def do_APPROACH(self):
        self.gripper(LIFT_MIDDLE, FINGERS_OPEN)
        distance = self.front.getValue()
        offset = 0.0
        ahead = [b for b in find_crates(self.camera) if abs(b.offset) < 0.4]
        if ahead:
            # žemiausia vaizde – arčiausia dėžė, ne ta, kuri stovi už jos
            blob = max(ahead, key=lambda b: b.bottom)
            self.last_seen, offset = self.now(), blob.offset
            self.votes[blob.color] += 1
        # kur dėžė pirmą kartą buvo arti (<30 cm): nuo čia matuojamas stūmimas
        if distance < 0.3 and self.close_since is None:
            self.close_since = (self.drive.x, self.drive.y)
        # tvarka svarbi: pirma tikriname griebimą, tada stūmimą, pametimą ir laiko limitą
        if distance < GRASP_DISTANCE:
            self.drive.stop()
            self.enter("GRASP")
        elif self.close_since and math.dist(self.close_since, (self.drive.x, self.drive.y)) > 0.4:
            self.miss("pushing the crate")
        elif self.now() - self.last_seen > 1.0 and distance > 0.3:
            self.give_up("lost the crate")
        elif self.elapsed() > 20:
            self.give_up("approach took too long")
        else:
            # vairavimas: dėžę į vaizdo vidurį ir išlaikyti artėjimo kryptį
            heading_error = wrap(self.drive.yaw - self.heading)
            self.drive.set_speed(0.08 if distance < 0.3 else 0.2, -0.8 * offset - 1.0 * heading_error)

    # Griebimas pagal laiką: 0,6 s nuleisti, 0,8 s suspausti, tada patikrinti jėgą. Laiko –
    # spalva pagal balsų daugumą ir zona; nelaiko – nepataikymas.
    def do_GRASP(self):
        if self.elapsed() < 0.6:
            self.gripper(LIFT_DOWN, FINGERS_OPEN)
        elif self.elapsed() < 1.4:
            self.gripper(LIFT_DOWN, FINGERS_CLOSED)
        elif self.holding():
            self.counters["grasps"] += 1
            self.gripper(LIFT_UP, FINGERS_CLOSED)
            color = self.votes.most_common(1)[0][0] if self.votes else "unknown"
            if color == "unknown":
                self.counters["unknown"] += 1
            zone = site.choose_zone(color, self.fill)
            if zone is None:
                self.enter("DONE", "all zones full")
                return
            self.job = {"zone": zone, "slot": site.slots(zone)[self.fill[zone]]}
            self.enter("BACK_OUT", f"holding a {color} crate -> {zone} zone")
        else:
            self.miss("closed on nothing")

    # Nepataikymas: suskaičiuoja ir atsitraukia, kad bandytų kitu kampu.
    def miss(self, why):
        self.counters["misses"] += 1
        self.misses += 1
        self.gripper(LIFT_MIDDLE, FINGERS_OPEN)
        self.enter("BACK_OFF", f"missed ({self.misses}): {why}")

    # Atsitraukia 40 cm, tada: iškritusią dėžę ima iš naujo, po 5 nepataikymų atsisako,
    # arba išsirikiuoja kitu kampu.
    def do_BACK_OFF(self):
        if self.elapsed() > 0.5 and self.drive.reverse(0.4, self.mark):
            # darbas dar priskirtas – dėžė iškrito pakeliui: ji guli priešais, imame ją iš naujo
            if self.job:
                self.job = None
                self.start_approach(self.drive.yaw, "pick the dropped crate up again")
            elif self.misses >= MAX_MISSES:
                self.give_up("cannot grip this crate")
            else:
                self.lineups = 0
                self.enter("LINE_UP", "try from another angle")

    # Su dėže atbulas išvažiuoja 35 cm iš dėžių tarpo, kad sukdamasis nieko neužkliudytų.
    def do_BACK_OUT(self):
        if self.elapsed() > 0.8 and self.drive.reverse(0.35, self.mark):
            self.enter("TO_STAGING")

    # Tikrina, ar dėžė vis dar griebtuve; jei jėgos nėra ilgiau nei 0,3 s – iškrito.
    def still_holding(self):
        if self.holding():
            self.grip_lost = None
            return True
        # trumpas jėgos dingimas dar nėra kritimas: laukiame 0,3 s
        self.grip_lost = self.grip_lost or self.now()
        if self.now() - self.grip_lost > 0.3:
            self.counters["drops"] += 1
            self.grip_lost = None
            self.gripper(LIFT_MIDDLE, FINGERS_OPEN)
            self.enter("BACK_OFF", "dropped the crate")
            return False
        return True

    # Neša dėžę į tarpinį tašką prieš zoną (x = 2,4, vietos y).
    def do_TO_STAGING(self):
        if self.still_holding() and self.drive.go_to(site.STAGING_X, self.job["slot"][1], carrying=True,
                                                     tolerance=0.3):
            self.enter("TO_SLOT")

    # Įvažiuoja tiesiai į vietą, atsisukęs į rytus (docking: mažesnis saugos atstumas).
    def do_TO_SLOT(self):
        sx, sy = self.job["slot"]
        if self.still_holding() and self.drive.go_to(sx - site.GRIP_REACH, sy, 0.0, carrying=True, docking=True):
            self.enter("PLACE")

    # Nuleidžia, atleidžia ir atbulas atsitraukia 45 cm; tik tada dėžė laikoma padėta.
    def do_PLACE(self):
        if self.elapsed() < 0.7:
            self.gripper(LIFT_DOWN, FINGERS_CLOSED)
        elif self.elapsed() < 1.3:
            self.gripper(LIFT_DOWN, FINGERS_OPEN)
        elif self.drive.reverse(0.45, self.mark):
            self.gripper(LIFT_MIDDLE, FINGERS_OPEN)
            self.fill[self.job["zone"]] += 1
            self.counters["placed"] += 1
            self.job = None
            self.enter("GOTO_LOOKOUT", "crate placed")

    # Darbas baigtas: važiuoja į stovėjimo vietą ir praneša vertintojui (done = True).
    def do_DONE(self):
        self.gripper(LIFT_MIDDLE, FINGERS_CLOSED)
        x, y, heading = site.HOME
        if self.drive.go_to(x, y, heading):
            self.drive.stop()
            self.done = True

    # Pagrindinis ciklas: kas žingsnį atnaujina padėtį, vykdo dabartinės būsenos metodą
    # ir kas 0,5 s paskelbia būseną.
    def run(self):
        while self.robot.step(self.ts) != -1:
            self.drive.update()
            getattr(self, "do_" + self.state)()
            if self.now() - self.last_report >= 0.5:
                self.last_report = self.now()
                self.report()


if __name__ == "__main__":
    Picker().run()
