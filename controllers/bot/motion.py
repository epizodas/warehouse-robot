# Važiavimas: kur robotas yra, kas aplink ir kaip nuvažiuoti iki taško
# (režimai DRIVE, WAIT, AVOID, RECOVER).

import math
from types import SimpleNamespace

import numpy as np

# Pioneer 3-DX matmenys (m) ir didžiausias ratų greitis (rad/s)
WHEEL_RADIUS = 0.0975
HALF_AXLE = 0.165
MAX_WHEEL_SPEED = 12.0
# važiavimo greičiai (m/s): tuščiam ir su dėže
SPEED = 0.5
CARRY_SPEED = 0.35
# sukimosi greičiai (rad/s); su dėže sukantis greičiau ji išsprūsta iš griebtuvo (išbandyta)
TURN_RATE = 1.5
CARRY_TURN_RATE = 0.7
# ratų pagreičio riba (rad/s²): be staigių stabdymų, kad dėžė neiškristų
WHEEL_ACCELERATION = 5.0

# sonarų žiedas yra 15 cm nuo roboto centro; so11 ir so12 žiūri atgal
SONAR_TO_CENTRE = 0.15
REAR_SONARS = ("so11", "so12")

# saugos atstumai nuo roboto centro (m): griebtuvas su dėže siekia 0,4 m;
# mažesnis įvažiuojant į zoną; CLEAR – kelias vėl laisvas
STOP_DISTANCE = 0.75
DOCK_STOP_DISTANCE = 0.45
CLEAR_DISTANCE = 1.0
# koridorius: 0,9 m pločio juosta; kryptis laisva, jei juosta tuščia 1,5 m
HALF_WIDTH = 0.45
LOOK_AHEAD = 1.5
# kryptys, tikrinamos ieškant tarpo: kas 10° nuo -120° iki +120°
CANDIDATES = [math.radians(a) for a in range(-120, 121, 10)]
# laiko ribos (s): stovinti kliūtis, judanti kliūtis (žmogus), jokios pažangos
WAIT_STATIC = 3.0
WAIT_MAX = 15.0
STUCK_TIME = 20.0


# Kampas į intervalą [-π, π).
def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# Apriboja v tarp lo ir hi.
def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# Viskas apie judėjimą: kur robotas yra (odometrija arba GPS), kas aplink jį
# (lidaras, sonarai) ir kaip nuvažiuoti iki taško.
class Driver:
    # Perjungia ratus į greičio režimą ir įjungia visus jutiklius.
    def __init__(self, robot, timestep, pose_source, start):
        self.robot = robot
        self.left = robot.getDevice("left wheel")
        self.right = robot.getDevice("right wheel")
        for m in (self.left, self.right):
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
            m.setAcceleration(WHEEL_ACCELERATION)
        self.encoders = [robot.getDevice("left wheel sensor"), robot.getDevice("right wheel sensor")]
        self.gps = robot.getDevice("gps")
        self.imu = robot.getDevice("inertial unit")
        self.lidar = robot.getDevice("Hokuyo URG-04LX")
        self.sonars = {f"so{i}": robot.getDevice(f"so{i}") for i in range(16)}
        for device in [*self.encoders, self.gps, self.imu, self.lidar, *self.sonars.values()]:
            device.enable(timestep)
        self.pose_source = pose_source
        self.x, self.y, self.yaw = start
        self.last_wheels = None
        self.travelled = 0.0
        self.min_clearance = math.inf
        self.counters = {"waits": 0, "avoids": 0, "recoveries": 0}
        self.max_turn = TURN_RATE
        self.reset_goal()

    # Kas žingsnį: odometrija (ratų koduotuvai matuoja atstumą, IMU duoda kryptį);
    # jei leidžia scenarijus, x ir y pakeičia GPS.
    def update(self):
        wheels = [e.getValue() for e in self.encoders]
        yaw = self.imu.getRollPitchYaw()[2]
        if self.last_wheels is not None and not any(math.isnan(w) for w in wheels):
            ds = WHEEL_RADIUS * ((wheels[0] - self.last_wheels[0]) + (wheels[1] - self.last_wheels[1])) / 2
            # vidutinė kryptis per žingsnį: tikslesnė posūkiuose
            mid = self.yaw + wrap(yaw - self.yaw) / 2
            self.x += ds * math.cos(mid)
            self.y += ds * math.sin(mid)
            self.travelled += abs(ds)
        self.last_wheels = wheels
        self.yaw = yaw
        if self.pose_source == "gps":
            gx, gy, _ = self.gps.getValues()
            if not math.isnan(gx):
                self.x, self.y = gx, gy

    # (x, y, kryptis): kur robotas mano esąs.
    def pose(self):
        return self.x, self.y, self.yaw

    # Sonaro reikšmė (0..1024) paverčiama metrais (0..5 m).
    def sonar(self, name):
        return 5.0 * (1.0 - self.sonars[name].getValue() / 1024.0)

    # Laisvas atstumas 8 priekinių sonarų kryptimis (m nuo centro);
    # nešama dėžė uždengia so3 ir so4, todėl tada jie ignoruojami.
    def clearances(self, carrying):
        return [math.inf if carrying and i in (3, 4) else self.sonar(f"so{i}") + SONAR_TO_CENTRE for i in range(8)]

    # Lidaro taškai roboto koordinatėmis: x – į priekį, y – į kairę.
    def lidar_points(self):
        r = np.array(self.lidar.getRangeImage())
        fov = self.lidar.getFov()
        angles = fov / 2 - np.arange(len(r)) * fov / (len(r) - 1)
        ok = np.isfinite(r) & (r > 0.05)
        return r[ok] * np.cos(angles[ok]), r[ok] * np.sin(angles[ok])

    @staticmethod
    # Kiek robotas gali nuvažiuoti kryptimi `angle`, kol jo pločio juostoje
    # atsiranda lidaro taškas.
    def corridor(points, angle):
        px, py = points
        along = px * math.cos(angle) + py * math.sin(angle)
        across = -px * math.sin(angle) + py * math.cos(angle)
        hit = (along > 0) & (np.abs(across) < HALF_WIDTH)
        return float(along[hit].min()) if hit.any() else math.inf

    # „Sek tarpą“: jei juosta į tikslą laisva – tiesiai; kitaip artimiausia tikslui laisva kryptis;
    # jei laisvų nėra – atviriausia.
    def free_direction(self, points, goal_angle, goal_dist):
        need = min(LOOK_AHEAD, goal_dist)
        if self.corridor(points, goal_angle) > need:
            return goal_angle
        clear = {a: self.corridor(points, a) for a in CANDIDATES}
        free = [a for a, d in clear.items() if d > need]
        if free:
            return min(free, key=lambda a: abs(wrap(a - goal_angle)))
        return max(clear, key=clear.get)

    # Ar už roboto yra bent 30 cm laisvos vietos.
    def rear_clear(self):
        return min(self.sonar(n) for n in REAR_SONARS) > 0.3

    # Greitis (m/s) ir sukimosi greitis (rad/s) → ratų greičiai; jei ratas viršytų ribą,
    # abu mažinami kartu, kad trajektorija nepasikeistų.
    def set_speed(self, v, w):
        w = clamp(w, -self.max_turn, self.max_turn)
        left = (v - w * HALF_AXLE) / WHEEL_RADIUS
        right = (v + w * HALF_AXLE) / WHEEL_RADIUS
        k = max(1.0, abs(left) / MAX_WHEEL_SPEED, abs(right) / MAX_WHEEL_SPEED)
        self.left.setVelocity(left / k)
        self.right.setVelocity(right / k)

    # Sustabdo abu ratus.
    def stop(self):
        self.set_speed(0.0, 0.0)

    # Sukasi vietoje į kryptį `heading`; True, kai pasisuko. Ne lėčiau nei 0,15 rad/s, kad neužstrigtų.
    def turn_to(self, heading, tolerance=0.03):
        error = wrap(heading - self.yaw)
        if abs(error) < tolerance:
            self.stop()
            return True
        w = clamp(2.5 * error, -1.5, 1.5)
        self.set_speed(0.0, w if abs(w) > 0.15 else math.copysign(0.15, w))
        return False

    # Važiuoja atbulas, kol nutolsta `distance` m nuo `start` arba kol gale atsiranda kliūtis.
    def reverse(self, distance, start):
        if math.hypot(self.x - start[0], self.y - start[1]) >= distance or not self.rear_clear():
            self.stop()
            return True
        self.set_speed(-0.2, 0.0)
        return False

    # Naujas tikslas: DRIVE režimas ir nauja pažangos atskaita.
    def reset_goal(self):
        self.mode = "DRIVE"
        self.mode_start = self.robot.getTime()
        self.best = (math.inf, self.robot.getTime())

    # Pakeičia režimą ir įsimena, kada jis prasidėjo.
    def set_mode(self, mode):
        self.mode = mode
        self.mode_start = self.robot.getTime()

    # Vienas žingsnis link (gx, gy), paskui posūkis į `heading`. Kviesti kas žingsnį, kol grąžins True.
    # Vieną kartą nuskaito jutiklius, patikrina, ar neužstrigo, tada vykdo dabartinio režimo metodą.
    def go_to(self, gx, gy, heading=None, carrying=False, docking=False, tolerance=0.05):
        now = self.robot.getTime()
        self.max_turn = CARRY_TURN_RATE if carrying else TURN_RATE
        dist = math.hypot(gx - self.x, gy - self.y)
        c = self.clearances(carrying)
        points = self.lidar_points()
        nearest = float(np.hypot(*points).min()) if len(points[0]) else math.inf
        self.min_clearance = min(self.min_clearance, min(c), nearest)
        # šio žingsnio matavimai, bendri visiems režimams; front – artimiausia kliūtis tiesiai priekyje
        # (lidaro juosta arba žemi sonarai so3/so4)
        step = SimpleNamespace(now=now, dist=dist, error=wrap(math.atan2(gy - self.y, gx - self.x) - self.yaw),
                               c=c, points=points, front=min(self.corridor(points, 0.0), c[3], c[4]),
                               heading=heading, carrying=carrying, docking=docking, tolerance=tolerance)
        # per 20 s nepriartėjo prie tikslo nė 20 cm: joks režimas nepadeda, todėl RECOVER
        if dist < self.best[0] - 0.2:
            self.best = (dist, now)
        elif now - self.best[1] > STUCK_TIME and self.mode != "RECOVER":
            self.counters["recoveries"] += 1
            self.set_mode("RECOVER")
        return getattr(self, "_" + self.mode.lower())(step)

    # DRIVE: važiuoja laisva kryptimi, artimiausia tikslui; pasiekęs tikslą atsisuka į `heading`.
    def _drive(self, s):
        if s.dist < s.tolerance:
            return s.heading is None or self.turn_to(s.heading)
        # docking: tiesiai į vietą, be tarpo paieškos
        direction = s.error if s.docking else self.free_direction(s.points, s.error, s.dist)
        # sustoja tik tada, kai tuoj važiuotų į kliūtį; posūkis vietoje saugus
        forward = abs(direction) < 0.6
        if forward and s.front < (DOCK_STOP_DISTANCE if s.docking else STOP_DISTANCE) and s.dist > 0.3:
            self.stop()
            self.counters["waits"] += 1
            self.set_mode("WAIT")
            self.wait_front, self.still_since = s.front, s.now
            return False
        w = clamp(2.0 * direction, -1.5, 1.5)
        # artėjant prie tikslo lėtėja (0,8 × atstumas)
        v = min(CARRY_SPEED if s.carrying else SPEED, 0.8 * s.dist + 0.05) if forward else 0.0
        self.set_speed(v, w)
        return False

    # WAIT: stovi vietoje. Judančios kliūties (žmogaus) laukia iki 15 s;
    # stovinčią 3 s apvažiuoja (AVOID).
    def _wait(self, s):
        self.stop()
        # atstumas pasikeitė: kliūtis juda, „stovėjimo“ laikmatis iš naujo
        if abs(s.front - self.wait_front) > 0.08:
            self.wait_front, self.still_since = s.front, s.now
        if s.front > CLEAR_DISTANCE:
            self.set_mode("DRIVE")
        elif s.now - self.still_since > WAIT_STATIC or s.now - self.mode_start > WAIT_MAX:
            self.counters["avoids"] += 1
            self.avoid_heading = wrap(self.yaw + self.free_direction(s.points, s.error, s.dist))
            self.set_mode("AVOID")
        return False

    # AVOID: pasisuka į laisvą kryptį (ne ilgiau nei 4 s), tada vėl DRIVE.
    def _avoid(self, s):
        if self.turn_to(self.avoid_heading, tolerance=0.1) or self.robot.getTime() - self.mode_start > 4.0:
            self.set_mode("DRIVE")
            self.best = (math.inf, s.now)
        return False

    # RECOVER: 2 s atbulas (jei gale laisva), 1,5 s sukasi į laisvesnę pusę, tada vėl DRIVE.
    def _recover(self, s):
        if s.now - self.mode_start < 2.0 and self.rear_clear():
            self.set_speed(-0.2, 0.0)
        elif s.now - self.mode_start < 3.5:
            self.set_speed(0.0, 1.0 if sum(s.c[:3]) > sum(s.c[5:]) else -1.0)
        else:
            self.set_mode("DRIVE")
            self.best = (math.inf, s.now)
        return False
