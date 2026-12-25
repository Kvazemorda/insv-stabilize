"""Склейка двух объективов Insta360 X5 по заводской калибровке из самого файла и вид в нужной проекции.

Калибровка: поле 54 описания съемки (meta.py), всенаправленная модель Мэя (как cv2.omnidir):
  xi, fx, fy, cx, cy, три угла поворота объектива, смещение, k1 k2 k3 p1 p2; координаты в пикселях сенсора 5376x5376
  на объектив (второй объектив в общей картинке 10752x5376 со сдвигом 5376). Записанный кадр 2880x2880: масштаб 2880/5376.
  Проверка модели: на 100° от оси радиус 2657 px сенсора при радиусе круга 2658 в калибровке.
В зоне перекрытия объективы смешиваются плавно (blend_deg), а не режутся по шву.
Проекции вида: rect (обычная, без искажений), pannini (широкая, вертикали прямые), stereo (очень широкая, «маленькая планета» при взгляде вниз).

Как неизвестные части стыкуются (ориентация записанной картинки относительно сенсора, какой поток какой объектив) подбирается
подбором по совпадению картинок двух объективов в зоне перекрытия; для X5 значения стоят в engine.STITCH.
"""
import json, math, os, sys
import numpy as np
import cv2

SENSOR = 5376


def parse_calib(md):
    """Поле 54 -> параметры двух объективов."""
    s = next(v for fn, t, v in md if fn == 54 and t == "str").split("_")
    out = []
    i = 1
    for k in range(2):
        xi, fx, fy, cx, cy, a, b, c, tx, ty, tz, k1, k2, k3, p1, p2 = map(float, s[i:i + 16]); i += 16 + 3   # + W, H, 113
        out.append({"xi": xi, "fx": fx, "fy": fy, "cx": cx - k * SENSOR, "cy": cy, "ang": (a, b, c), "t": (tx, ty, tz), "k": (k1, k2, k3), "p": (p1, p2)})
    return out


def rx(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d)); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d)); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(d):
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def lens_to_cam(L, k, S):
    """Камера <- объектив k: базовый поворот (второй смотрит назад) и малые углы из калибровки (крупный ~90° угол учитывает ориентация картинки)."""
    a, b, c = L["ang"]
    base = np.eye(3) if k == 0 else ry(180)
    small = rz((c - 90) * S.get("use_roll", 1)) @ rx(b * S.get("ang_sign", 1)) @ ry(a * S.get("ang_sign", 1))
    return base @ small


def project(L, d):
    """Луч в осях объектива (z вдоль оси, x вправо, y вниз по сенсору) -> пиксели сенсора (модель Мэя + искажения)."""
    X, Y, Z = d[..., 0], d[..., 1], d[..., 2]
    den = Z + L["xi"]; x = X / den; y = Y / den
    r2 = x * x + y * y; k1, k2, k3 = L["k"]; p1, p2 = L["p"]
    rad = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x); yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return L["fx"] * xd + L["cx"], L["fy"] * yd + L["cy"]


def orient_img(u, v, n, rot, flip):
    """Пиксели сенсора -> пиксели записанной картинки n x n: масштаб, поворот на rot*90°, зеркало."""
    s = n / SENSOR; u, v = u * s, v * s
    for _ in range(rot % 4): u, v = n - 1 - v, u
    if flip: u = n - 1 - u
    return u, v


def view_rays(proj, fov, w, h):
    """Лучи вида (x вправо, y вверх, z вперед) для проекции rect / pannini / stereo с горизонтальным углом fov."""
    xs = (np.arange(w) - w / 2 + 0.5); ys = -(np.arange(h) - h / 2 + 0.5); X, Y = np.meshgrid(xs, ys)
    if proj == "rect":
        f = (w / 2) / math.tan(math.radians(fov) / 2); v = np.stack([X, Y, np.full_like(X, f)], -1)
    elif proj == "pannini":                                            # d = 1: x = 2 tg(λ/2), y = tg(φ) * 2 / (1 + cos λ)
        f = (w / 2) / (2 * math.tan(math.radians(fov) / 4)); x, y = X / f, Y / f
        lam = 2 * np.arctan(x / 2); phi = np.arctan(y * (1 + np.cos(lam)) / 2)
        v = np.stack([np.cos(phi) * np.sin(lam), np.sin(phi), np.cos(phi) * np.cos(lam)], -1)
    elif proj == "stereo":                                             # ρ = 2 f tg(θ/2)
        f = (w / 2) / (2 * math.tan(math.radians(fov) / 4)); rho = np.hypot(X, Y); th = 2 * np.arctan(rho / (2 * f))
        s = np.where(rho > 0, np.sin(th) / np.maximum(rho, 1e-9), 0)
        v = np.stack([X * s, Y * s, np.cos(th)], -1)
    else: raise ValueError(proj)
    return (v / np.linalg.norm(v, axis=-1, keepdims=True)).astype(np.float32)


def maps(calib, S, n, cam_rays):
    """Для лучей в осях камеры: карты выборки из картинок двух объективов и веса смешивания."""
    out = []
    ang = []
    for k in range(2):
        R = lens_to_cam(calib[k], k, S)                               # камера <- объектив
        d = cam_rays @ R                                                # в оси объектива (R^T d)
        d = d * np.array([1, -1, 1], np.float32)                        # у сенсора y вниз
        th = np.degrees(np.arccos(np.clip(d[..., 2], -1, 1)))
        u, v = project(calib[k], d)
        u, v = orient_img(u, v, n, S["rot"][k], S["flip"][k])
        out.append((u.astype(np.float32), v.astype(np.float32))); ang.append(th)
    b = S.get("blend_deg", 6.0)
    w0 = np.clip((ang[1] - ang[0]) / (2 * b) + 0.5, 0, 1).astype(np.float32)   # 1 там, где ближе к оси объектива 0
    return out, w0


def render(imgs, calib, S, cam_rays):
    """imgs: [картинка объектива 0, объектива 1] (n x n BGR) -> склеенный вид."""
    n = imgs[0].shape[0]; (m0, m1), w0 = maps(calib, S, n, cam_rays)
    a = cv2.remap(imgs[S["stream"][0]], m0[0], m0[1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
    b = cv2.remap(imgs[S["stream"][1]], m1[0], m1[1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
    w = w0[..., None]
    return (a * w + b * (1 - w)).astype(np.uint8)


def seam_error(imgs, calib, S, n_lat=180):
    """Средняя разница картинок двух объективов на полосе перекрытия (лучи под 86-94° к оси): меньше = лучше стык."""
    lon = np.radians(np.linspace(-180, 180, 1440, endpoint=False)); tilt = np.radians(np.linspace(-4, 4, 9))
    L, T = np.meshgrid(lon, tilt)
    d = np.stack([np.cos(T) * np.cos(L), np.cos(T) * np.sin(L), np.sin(T)], -1).astype(np.float32)   # кольцо вокруг оси z
    n = imgs[0].shape[0]; (m0, m1), _ = maps(calib, S, n, d)
    a = cv2.remap(imgs[S["stream"][0]], m0[0], m0[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT).astype(np.float32)
    b = cv2.remap(imgs[S["stream"][1]], m1[0], m1[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT).astype(np.float32)
    ok = (a.sum(-1) > 0) & (b.sum(-1) > 0)
    if ok.mean() < 0.5: return 999.0
    ga = cv2.Laplacian(cv2.cvtColor(a.astype(np.uint8), cv2.COLOR_BGR2GRAY), cv2.CV_32F); gb = cv2.Laplacian(cv2.cvtColor(b.astype(np.uint8), cv2.COLOR_BGR2GRAY), cv2.CV_32F)
    return float(np.abs(a - b)[ok].mean() + 0.5 * np.abs(ga - gb)[ok].mean())


def lens_axes(calib, S):
    """Оси объективов в осях камеры."""
    return [lens_to_cam(calib[k], k, S) @ np.array([0, 0, 1.0]) for k in range(2)]


def max_angle(cam_rays, axis):
    return float(np.degrees(np.arccos(np.clip((cam_rays @ axis.astype(np.float32)).min(), -1, 1))))


def render_single(imgs, calib, S, cam_rays, lens):
    """Обычный кадр из одного объектива, без склейки и смешивания."""
    n = imgs[0].shape[0]; (m, w0) = maps(calib, S, n, cam_rays)
    return cv2.remap(imgs[S["stream"][lens]], m[lens][0], m[lens][1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)


def fit_in_lens(cam_rays_fn, R_fn, yaw, pitch, axes, limit_deg, steps=40):
    """Выбор объектива, ближайшего к центру вида, и сдвиг вида к его оси, пока весь кадр не уместится в limit_deg от оси.
    cam_rays_fn(yaw, pitch) -> лучи кадра в осях камеры. Возвращает (yaw, pitch, объектив, сдвиг в градусах, макс. угол)."""
    rays = cam_rays_fn(yaw, pitch); c = rays[rays.shape[0] // 2, rays.shape[1] // 2]
    lens = int(np.argmax([float(c @ a) for a in axes])); ax = axes[lens]
    y0, p0 = yaw, pitch; mx = max_angle(rays, ax)
    for _ in range(steps):
        if mx <= limit_deg: break
        # пробуем шаги по yaw и pitch в сторону уменьшения угла и берем лучший
        best = None
        for dy, dp in ((2, 0), (-2, 0), (0, 2), (0, -2)):
            m2 = max_angle(cam_rays_fn(yaw + dy, pitch + dp), ax)
            if best is None or m2 < best[0]: best = (m2, dy, dp)
        if best[0] >= mx: break
        mx, yaw, pitch = best[0], yaw + best[1], pitch + best[2]
    return yaw, pitch, lens, float(np.hypot(yaw - y0, pitch - p0)), mx


# ---------- склейка с оптическим потоком в полосе стыка ----------
def eq_dirs(W, H):
    lon = np.radians((np.arange(W) + 0.5) / W * 360 - 180); lat = np.radians(90 - (np.arange(H) + 0.5) / H * 180)
    Lo, La = np.meshgrid(lon, lat)
    return np.stack([np.cos(La) * np.sin(Lo), np.sin(La), np.cos(La) * np.cos(Lo)], -1).astype(np.float32)


_DIRS = {}


def lens_equirects(imgs, calib, S, W, H):
    """Развертка 360 (оси камеры) отдельно из каждого объектива."""
    if (W, H) not in _DIRS: _DIRS[(W, H)] = eq_dirs(W, H)
    d = _DIRS[(W, H)]; (m0, m1), _ = maps(calib, S, imgs[0].shape[0], d)
    e0 = cv2.remap(imgs[S["stream"][0]], m0[0], m0[1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
    e1 = cv2.remap(imgs[S["stream"][1]], m1[0], m1[1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT)
    return e0, e1


def stitch_flow(imgs, calib, S, W=5760, H=2880, band_deg=12.0, flow_scale=0.5):
    """Сфера 360 без двойников на стыке: в полосах ±band_deg вокруг меридианов ±90° (шов между объективами)
    считаем оптический поток между объективами и стягиваем обе картинки навстречу (как делает склейщик Insta360)."""
    e0, e1 = lens_equirects(imgs, calib, S, W, H)
    out = e1.copy(); c90 = W // 4; c270 = 3 * W // 4; b = int(round(band_deg / 360 * W))   # колонки меридианов -90° и +90°
    out[:, c90 + b:c270 - b] = e0[:, c90 + b:c270 - b]                                     # передняя полусфера из объектива 0
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    for c, front_right in ((c270, False), (c90, True)):                                    # у +90° объектив 0 слева, у -90° справа
        a = e0[:, c - b:c + b]; bb = e1[:, c - b:c + b]
        ga = cv2.resize(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), None, fx=flow_scale, fy=flow_scale)
        gb = cv2.resize(cv2.cvtColor(bb, cv2.COLOR_BGR2GRAY), None, fx=flow_scale, fy=flow_scale)
        F = dis.calc(ga, gb, None); F = cv2.resize(F, (a.shape[1], a.shape[0])) / flow_scale   # a(x) ≈ b(x + F)
        x = np.arange(2 * b, dtype=np.float32); s = (x + 0.5) / (2 * b)
        w = 3 * s * s - 2 * s * s * s; w = (w if front_right else 1 - w)[None, :].repeat(a.shape[0], 0)   # 1 на стороне объектива 0
        X, Y = np.meshgrid(x, np.arange(a.shape[0], dtype=np.float32))
        aw = cv2.remap(a, X - (1 - w) * F[..., 0], Y - (1 - w) * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        bw = cv2.remap(bb, X + w * F[..., 0], Y + w * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        out[:, c - b:c + b] = (aw * w[..., None] + bw * (1 - w[..., None])).astype(np.uint8)
    return out


# ---------- быстрый рендер кадра с оптическим потоком на стыке (без полной сферы) ----------
class FlowViewRenderer:
    """Склейка только нужного кадра: вне полос стыка пиксели берутся прямо из объектива, ближайшего к лучу;
    в полосах ±band_deg вокруг меридианов ±90° (шов) из полосы развертки, склеенной с оптическим потоком.
    Карты полос постоянные (считаются один раз), на кадр: 4 выборки полос, 2 потока, выборки кадра."""

    def __init__(self, calib, S, n, band_deg=12.0, ppd=16.0, flow_scale=0.5):
        self.calib, self.S, self.n, self.B, self.ppd, self.fs = calib, S, n, band_deg, ppd, flow_scale
        self.bw = int(round(2 * band_deg * ppd)); self.bh = int(round(180 * ppd))
        self.bands = []
        for c in (-90.0, 90.0):
            lon = np.radians(c - band_deg + (np.arange(self.bw) + 0.5) / ppd); lat = np.radians(90 - (np.arange(self.bh) + 0.5) / ppd)
            Lo, La = np.meshgrid(lon, lat); d = np.stack([np.cos(La) * np.sin(Lo), np.sin(La), np.cos(La) * np.cos(Lo)], -1).astype(np.float32)
            (m0, m1), _ = maps(calib, S, n, d)
            s = (np.arange(self.bw) + 0.5) / self.bw; w = 3 * s * s - 2 * s * s * s
            w = (w if c < 0 else 1 - w).astype(np.float32)[None, :].repeat(self.bh, 0)        # 1 на стороне объектива 0 (ближе к долготе 0)
            self.bands.append((c, m0, m1, w))
        self.X, self.Y = np.meshgrid(np.arange(self.bw, dtype=np.float32), np.arange(self.bh, dtype=np.float32))
        self.dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)

    def band_images(self, imgs):
        out = []
        for c, m0, m1, w in self.bands:
            a = cv2.remap(imgs[self.S["stream"][0]], m0[0], m0[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            b = cv2.remap(imgs[self.S["stream"][1]], m1[0], m1[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            ga = cv2.resize(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), None, fx=self.fs, fy=self.fs); gb = cv2.resize(cv2.cvtColor(b, cv2.COLOR_BGR2GRAY), None, fx=self.fs, fy=self.fs)
            F = cv2.resize(self.dis.calc(ga, gb, None), (self.bw, self.bh)) / self.fs
            aw = cv2.remap(a, self.X - (1 - w) * F[..., 0], self.Y - (1 - w) * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            bw_ = cv2.remap(b, self.X + w * F[..., 0], self.Y + w * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            out.append((c, (aw * w[..., None] + bw_ * (1 - w[..., None])).astype(np.uint8)))
        return out

    def render(self, imgs, cam_rays):
        (m0, m1), _ = maps(self.calib, self.S, self.n, cam_rays)
        z = cam_rays[..., 2]
        img = np.where((z >= 0)[..., None],
                       cv2.remap(imgs[self.S["stream"][0]], m0[0], m0[1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT),
                       cv2.remap(imgs[self.S["stream"][1]], m1[0], m1[1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT))
        lon = np.degrees(np.arctan2(cam_rays[..., 0], cam_rays[..., 2])); lat = np.degrees(np.arcsin(np.clip(cam_rays[..., 1], -1, 1)))
        for c, band in self.band_images(imgs):
            u = ((lon - (c - self.B)) * self.ppd - 0.5).astype(np.float32); v = ((90 - lat) * self.ppd - 0.5).astype(np.float32)
            inb = (u >= 0) & (u <= self.bw - 1)
            if inb.any():
                bimg = cv2.remap(band, u, v, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
                img = np.where(inb[..., None], bimg, img)
        return img
