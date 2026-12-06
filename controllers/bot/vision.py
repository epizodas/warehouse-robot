# Kamera: spalvotos dėžės vaizde (OpenCV), jų spalva ir vieta ant grindų.

import math
from dataclasses import dataclass

import cv2
import numpy as np

# spalvų ribos OpenCV atspalvio skalėje (0..180); raudona yra abiejuose skalės galuose
HUES = {"red": [(0, 8), (172, 180)], "green": [(45, 85)], "blue": [(100, 130)]}
# pikselis skaičiuojamas tik jei pakankamai sodrus ir šviesus: pilkos grindys ir sienos atkrenta
MIN_SATURATION = 120
MIN_VALUE = 50
# mažesnės dėmės (px) – triukšmas
MIN_AREA = 30

# kameros tvirtinimas: aukštis nuo grindų (m), atstumas į priekį nuo roboto centro (m), polinkis žemyn (rad);
# turi sutapti su worlds/warehouse.wbt
CAMERA_HEIGHT = 0.4275
CAMERA_FORWARD = 0.05
CAMERA_PITCH = 0.5


@dataclass
# Viena spalvota dėmė vaizde: u – centro stulpelis, bottom – apatinė eilutė (px).
class Blob:
    u: float
    bottom: float
    area: int
    color: str
    width: int
    height: int
    fov: float

    @property
    # Kiek nutolusi nuo vaizdo vidurio: -1 – kairysis kraštas, 0 – vidurys, +1 – dešinysis.
    def offset(self):
        return (self.u - self.width / 2) / (self.width / 2)

    # Kur dėžės apatinis kraštas liečia grindis: (ahead, left) metrais nuo roboto centro.
    # None, jei tas pikselis ties horizontu ar aukščiau.
    def floor_position(self, body_pitch=0.0):
        # židinio nuotolis pikseliais, apskaičiuotas iš matymo kampo
        f = (self.width / 2) / math.tan(self.fov / 2)
        # kampas žemiau horizonto iki to pikselio; plokščių grindų prielaida,
        # 1° roboto pokrypis duoda ~10 cm paklaidą 2 m atstumu
        down = CAMERA_PITCH + body_pitch + math.atan((self.bottom - self.height / 2) / f)
        if down <= 0.05:
            return None
        ahead = CAMERA_HEIGHT / math.tan(down)
        left = -(self.u - self.width / 2) / f * math.hypot(ahead, CAMERA_HEIGHT)
        return CAMERA_FORWARD + ahead, left


# Taškas roboto atžvilgiu (ahead, left) → salės koordinatės (x, y) pagal roboto padėtį (x, y, yaw).
def to_world(x, y, yaw, ahead, left):
    return x + ahead * math.cos(yaw) - left * math.sin(yaw), y + ahead * math.sin(yaw) + left * math.cos(yaw)


# Atspalvis → „red“ / „green“ / „blue“ arba „unknown“ (tokia dėžė vežama į tikrinimo zoną).
def color_name(hue):
    for name, ranges in HUES.items():
        if any(lo <= hue <= hi for lo, hi in ranges):
            return name
    return "unknown"


# Webots kameros vaizdas (BGRA baitai) → OpenCV BGR masyvas.
def image_of(camera):
    h, w = camera.getHeight(), camera.getWidth()
    return np.frombuffer(camera.getImage(), np.uint8).reshape(h, w, 4)[:, :, :3]


# Visos spalvotos dėmės dabartiniame kadre, didžiausia pirmoji.
# Eiga: sodrumo kaukė → smulkių taškų šalinimas → kontūrai → kiekvienos spalva.
def find_crates(camera):
    bgr = image_of(camera)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = ((hsv[:, :, 1] >= MIN_SATURATION) & (hsv[:, :, 2] >= MIN_VALUE)).astype(np.uint8) * 255
    # „atvėrimas“ pašalina pavienius triukšmo pikselius
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blobs = []
    for c in contours:
        area = int(cv2.contourArea(c))
        if area < MIN_AREA:
            continue
        x, y, w, h = cv2.boundingRect(c)
        patch = hsv[y:y + h, x:x + w]
        inside = mask[y:y + h, x:x + w] > 0
        hues = patch[:, :, 0][inside]
        # raudona yra ir prie 0, ir prie 180: perstumiame, kad mediana nepakliūtų per vidurį (į žalią)
        hues = np.where(hues > 150, hues.astype(int) - 180, hues)
        hue = float(np.median(hues)) % 180
        # y + h – apatinė eilutė: šis kraštas stovi ant grindų
        blobs.append(Blob(x + w / 2, y + h, area, color_name(hue), camera.getWidth(), camera.getHeight(),
                          camera.getFov()))
    return sorted(blobs, key=lambda b: -b.area)
