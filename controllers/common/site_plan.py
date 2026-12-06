# Salės planas (ką robotas žino iš anksto) ir bandymų scenarijai. Metrai: x – į rytus, y – į šiaurę,
# (0, 0) – salės centras. Keičiant worlds/warehouse.wbt, reikia keisti ir šį failą.

import math

# priėmimo zona, kur atvežamos dėžės: x nuo, x iki, y nuo, y iki
RECEIVING = (-4.4, -2.6, -2.2, 2.2)
# taškai, iš kurių robotas apžvelgia priėmimo zoną, šia tvarka
LOOKOUTS = [(-1.6, 0.0), (-1.6, 1.6), (-1.6, -1.6)]
# pradžios ir stovėjimo padėtis: (x, y, kryptis rad; 0 – rytai, π – vakarai)
START = (-1.6, 0.0, math.pi)
HOME = (0.0, -3.0, math.pi / 2)

# padėjimo zonos prie stelažo: centro x, pusė dydžio, kiekvienos centro y; staging – sustojimas prieš įvažiuojant
ZONE_X = 3.9
ZONE_HALF = 0.6
ZONES = {"red": 2.4, "green": 0.8, "blue": -0.8, "check": -2.4}
STAGING_X = 2.4

# atstumas nuo roboto centro iki suimtos dėžės centro (išmatuotas bandymu)
GRIP_REACH = 0.33
# robotas išsirikiuoja tiek metrų prieš dėžę prieš galutinį artėjimą
LINE_UP = 0.75


# 4 vietos zonoje (2 × 2), kur robotas padeda dėžes.
def slots(zone):
    y = ZONES[zone]
    return [(ZONE_X + dx, y + dy) for dx in (0.3, -0.25) for dy in (-0.3, 0.3)]


# Kuriai zonai priklauso taškas (x, y), arba None.
def zone_at(x, y):
    for name, zy in ZONES.items():
        if abs(x - ZONE_X) <= ZONE_HALF and abs(y - zy) <= ZONE_HALF:
            return name
    return None


# Zona dėžei: jos spalvos, jei ten yra vietos, kitaip tikrinimo zona; None – viskas užpildyta.
def choose_zone(color, fill):
    if color in ZONES and fill.get(color, 0) < len(slots(color)):
        return color
    return "check" if fill.get("check", 0) < len(slots("check")) else None


# Ar taškas (x, y) yra priėmimo zonoje (praplėstoje per margin)?
def in_receiving(x, y, margin=0.0):
    x0, x1, y0, y1 = RECEIVING
    return x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin


# scenarijaus nustatymai: pose – „gps“ arba „odometry“, obstacles – kliūtys, pedestrian – žmogus,
# crate_yaw – iki kiek laipsnių pasuktos dėžės (griebtuvas laiko iki ~10°)
DEFAULT = {"pose": "gps", "obstacles": False,
           "pedestrian": False, "crate_yaw": 5}
# kiekvienas scenarijus keičia vieną nustatymą lyginant su baseline; demo rodo viską iš karto
SCENARIOS = {
    "demo":       {"obstacles": True, "pedestrian": True},
    "baseline":   {},
    "odometry":   {"pose": "odometry"},
    "obstacles":  {"obstacles": True},
    "pedestrian": {"pedestrian": True},
    "aligned":    {"crate_yaw": 0},
    "skewed":     {"crate_yaw": 20},
}


# Visi scenarijaus nustatymai: DEFAULT ir jo pakeitimai.
def scenario(name):
    if name not in SCENARIOS:
        raise SystemExit(f"unknown scenario {name!r}, choose one of {sorted(SCENARIOS)}")
    return {**DEFAULT, **SCENARIOS[name]}
