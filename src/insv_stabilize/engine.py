"""Stitching and stabilization engine for Insta360 X5 360 video (.insv) -> ordinary flat video.

Snapshot of the working engine (version noted in insv_stabilize/__init__.py, ENGINE_SNAPSHOT). Comments are in Russian.

Что делает:
  - сдвиг времени датчика замеряется на самом клипе (сдвиг картинки против гироскопа);
  - ориентация по всему куску вперед и назад: гироскоп 1 кГц ведет повороты, вертикаль по ускорению в мировых осях,
    усредненному окном Гаусса (lp_s) без запаздывания, за вычетом центростремительного ускорения на поворотах (speed);
  - курс: направление переднего объектива в мире, сглаженное окном Гаусса (head_s) без запаздывания;
  - кадр: карты выборки по сетке 1/8 и растяжение, работа в nv12 (без BGR);
  - шов: полосы ±band_deg у меридианов ±90° в осях камеры, оптический поток DIS со сглаживанием по времени,
    выравнивание яркости и цвета объективов у шва.

Шаги (через CLI: insv-stabilize run job.json --steps ...):
  lag     сдвиг датчика                             -> <out>/lag.json
  plan    ориентация и курс на каждый кадр          -> <out>/plan.npz, plan.json
  render  кадр вида                                 -> <out>/<view>_ours.mp4, журнал этапов <out>/<view>_ours_time.json
  align   поворот осей эталонной выгрузки к нашим   -> <out>/align.json
  studio  тот же вид из эталонной выгрузки          -> <out>/<view>_studio.mp4
Число потоков: ENG_THREADS (по умолчанию 3). Декодер и кодер: INSV_HW=cpu|qsv (insv_stabilize/_ff.py).
"""
import json, math, os, queue, sys, threading, time
from . import _ff as subprocess              # ffmpeg: путь и выбор декодера/кодера (cpu или qsv)
TH = int(os.environ.get("ENG_THREADS", "3"))
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"): os.environ[_v] = str(TH)
import numpy as np
import cv2
cv2.setNumThreads(TH)
sys.stdout.reconfigure(encoding="utf-8")
if os.name == "nt":
    import ctypes; ctypes.windll.kernel32.SetThreadExecutionState(0x80000000 | 0x00000001)
from . import meta as M, lens as ST

FF = subprocess.ffmpeg_path()
AXES = np.array([[0, 0, 1], [-1, 0, 0], [0, 1, 0]], float)        # X5: оси датчика -> оси камеры (x вправо, y вверх, z вперед)
FPS_SRC = 60000 / 1001; FPS = 30000 / 1001; N = 2880
STITCH = {"stream": (0, 1), "rot": [0, 0], "flip": [0, 0], "blend_deg": 8}   # одобрено 05.12


def _fix_rays(d, k, fix):
    """Поправка модели объективов (v5, seam.lens_fix, подбор по всей минуте отдельным скриптом): объектив 1 повернут на rot1 (градусы вокруг осей камеры
    x, y, z), центр его картинки сдвинут на pp1 (px сенсора); у обоих объективов луч уходит от оси объектива на rad * ((θ - rad_from) / (90° - rad_from))^2 при θ > rad_from (ошибка модели у края, у шва θ ≈ 90°)."""
    d = d.astype(np.float32)
    rot = fix.get("rot1", [0.0, 0.0, 0.0])
    if k == 1 and any(rot):
        w = np.radians(np.array(rot, float)); th = np.linalg.norm(w); ax = w / th
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]]); R = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K
        d = (d @ R.T).astype(np.float32)
    rad = fix.get("rad", 0.0)
    if rad:
        A = np.array([0, 0, 1 if k == 0 else -1], np.float32); c = np.clip(d @ A, -1, 1); th = np.degrees(np.arccos(c)); r0 = fix.get("rad_from", 60.0)
        dth = np.radians(rad * np.clip((th - r0) / (90.0 - r0), 0, None) ** 2)
        s_ = np.sqrt(np.maximum(1 - c * c, 1e-9)); e = (d * c[..., None] - A) / s_[..., None]
        d = (np.cos(dth)[..., None] * d + np.sin(dth)[..., None] * e).astype(np.float32)
    return d


def _one(calib, S, n, d, k):
    """Карта выборки одного объектива (как ST.maps) и угол луча к его оси."""
    R = ST.lens_to_cam(calib[k], k, S); dl = (d @ R) * np.array([1, -1, 1], np.float32)
    th = np.degrees(np.arccos(np.clip(dl[..., 2], -1, 1))); u, v = ST.project(calib[k], dl)
    pp = (S.get("fix") or {}).get("pp1")                                  # сдвиг центра картинки объектива 1, px сенсора (v5)
    if k == 1 and pp: u, v = u + pp[0], v + pp[1]
    u, v = ST.orient_img(u, v, n, S["rot"][k], S["flip"][k])
    return (u.astype(np.float32), v.astype(np.float32)), th


def _tpV(ang, idx):
    """Поворот объектива из строки калибровки, как в telemetry-parser (src/insta360/rig.rs, vendor_rotation): V = Ry(pitch + 90°)·Rz(yaw)·Rx(roll),
    у объектива с индексом 0 в строке еще ·Rz(180°); V переводит мир строки в оси объектива (OpenCV: x вправо, y вниз, z по оси)."""
    y, p, r = [math.radians(x) for x in ang]
    Rx = lambda a: np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    Ry = lambda a: np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    Rz = lambda a: np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    V = Ry(p + math.pi / 2) @ Rz(y) @ Rx(r)
    return V @ Rz(math.pi) if idx == 0 else V


def resolve_geo(geo, md):
    """geometry из job: "win": "file" берет окно сенсора из window_crop_info (поле 27: src, src, dst, dst, offx, offy), "swap": "file" берет
    порядок дорожек из pano_record_multi_track_order (поле 80: 1 = TRACK0_STREAM10, дорожка 0 это объектив 1 строки калибровки)."""
    if not geo: return geo
    g = dict(geo)
    if g.get("win") == "file":
        w = dict((fn, v) for fn, t, v in next((v for fn, t, v in md if fn == 27 and t == "msg"), []))
        g["win"] = [w[1], w[3], w.get(5, 0), w.get(6, 0)] if w else None
    if g.get("swap") == "file": g["swap"] = next((v for fn, t, v in md if fn == 80), 0) == 1
    return g


def _one_geo(calib, S, n, d, k, geo):
    """v7 (23.12.2026): объектив k (k: порядок дорожек видео, 0 = наш передний) по полной калибровке из файла, как ее читает telemetry-parser:
    swap: дорожки в обратном порядке (pano_record_multi_track_order = TRACK0_STREAM10, поле 80 = 1), дорожке 0 соответствует калибровка 1;
    win: калибровка дана на окне сенсора 5376², картинка вырезана 5312² (window_crop_info, поле 27): центр -32 px, масштаб n/5312 вместо n/5376;
    tp_rot: поворот второго объектива относительно первого по формуле telemetry-parser (V_b·V_a^-1), первый объектив повернут как в v1-v6
    (на него опирается выравнивание по гироскопу)."""
    ci = (1 - k) if geo.get("swap") else k; L = calib[ci]
    Ra = ST.lens_to_cam(calib[0], 0, S); F_ = np.array([1, -1, 1], np.float32)
    if k == 0 or not geo.get("tp_rot"): dl = (d @ (Ra if k == 0 else ST.lens_to_cam(calib[1], 1, S))) * F_
    else:
        ca = (1 - 0) if geo.get("swap") else 0; cb = 1 - ca
        M_ = (_tpV(calib[cb]["ang"], cb) @ _tpV(calib[ca]["ang"], ca).T).astype(np.float32)
        dl = ((d @ Ra) * F_) @ M_.T
    th = np.degrees(np.arccos(np.clip(dl[..., 2], -1, 1))); u, v = ST.project(L, dl)
    w = geo.get("win")                                                    # [src, dst, offx, offy]
    if w:
        cut = (w[0] - w[1]) / 2; u = (u - cut - w[2] + 0.5) * n / w[1] - 0.5; v = (v - cut - w[3] + 0.5) * n / w[1] - 0.5
    else: u, v = ST.orient_img(u, v, n, S["rot"][k], S["flip"][k])
    return (u.astype(np.float32), v.astype(np.float32)), th


def MAPS(calib, S, n, d):
    """ST.maps с поправкой модели объективов S["fix"]; без поправки ровно ST.maps (v1-v4)."""
    fix = S.get("fix"); geo = S.get("geo")
    if geo:
        (m0, t0), (m1, t1) = _one_geo(calib, S, n, d, 0, geo), _one_geo(calib, S, n, d, 1, geo); b = S.get("blend_deg", 6.0)
        return (m0, m1), np.clip((t1 - t0) / (2 * b) + 0.5, 0, 1).astype(np.float32)
    if not fix: return ST.maps(calib, S, n, d)
    (m0, t0), (m1, t1) = _one(calib, S, n, _fix_rays(d, 0, fix), 0), _one(calib, S, n, _fix_rays(d, 1, fix), 1)
    b = S.get("blend_deg", 6.0)
    return (m0, m1), np.clip((t1 - t0) / (2 * b) + 0.5, 0, 1).astype(np.float32)


def MAP1(calib, S, n, d, k):
    if S.get("geo"): return _one_geo(calib, S, n, d, k, S["geo"])[0]
    fix = S.get("fix")
    if not fix: return ST.maps(calib, S, n, d)[0][k]
    return _one(calib, S, n, _fix_rays(d, k, fix), k)[0]


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


# ---------- данные файла ----------
def load_imu(path):
    """Время (с от первого кадра по часам датчиков), ускорение (g) и угловая скорость (рад/с) в осях камеры; описание съемки."""
    ver, recs = M.records(path); md = M.pb(next(d for i, f, d in recs if i == 1)) or []
    rng = next((v for fn, t, v in md if fn == 65 and t == "msg"), []); ar = next((v for fn, t, v in rng if fn == 1), 32); gr = next((v for fn, t, v in rng if fn == 2), 2000)
    g = next(d for i, f, d in recs if i == 3)
    a = np.frombuffer(g, dtype=np.dtype([("t", "<u8"), ("v", "<u2", 6)]))
    v = a["v"].astype(np.float64) - 32768
    t0 = next((v_ for fn, ty, v_ in md if fn == 24), int(a["t"][0]))
    t = (a["t"].astype(np.int64) - int(t0)) / 1e6
    acc = (v[:, :3] / (32768 / ar)) @ AXES.T
    gyr = np.radians(v[:, 3:] / (32768 / gr)) @ (np.linalg.det(AXES) * AXES).T   # зеркальная тройка осей: угловая скорость меняет знак
    return t, acc, gyr, md


def frame_period(src):
    """Период кадра по часам датчика из записи экспозиции (id 4, по одной на кадр, первая за 6 кадров до поля 24).
    16.12, клип 014: 16,683 мс (59,9413 к/с против 59,9401 в контейнере), отклонения меньше 0,02 мс."""
    recs = M.records(src)[1]; n_, rows = M.exposure(next(d for i, f, d in recs if i == 4))
    ts = np.array([r[0] for r in rows]); return float(np.polyfit(np.arange(len(ts)), ts, 1)[0])


def frame_index(a):
    """Номер первого кадра после точной перемотки ffmpeg на a (метки контейнера 1001/60000)."""
    return math.ceil(a * FPS_SRC - 1e-6)


def first_frame_time(a):
    """Время первого кадра после точной перемотки ffmpeg на a (кадры с 0, 59,94 к/с)."""
    return math.ceil(a * FPS_SRC - 1e-6) / FPS_SRC


def gauss(x, sigma):
    """Сглаживание окном Гаусса без запаздывания по оси 0; sigma в отсчетах; края отражением."""
    if sigma <= 0: return x.copy()
    r = int(3 * sigma); k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2); k /= k.sum()
    xp = np.concatenate([x[r:0:-1], x, x[-2:-r - 2:-1]], 0) if len(x) > r + 1 else np.pad(x, [(r, r)] + [(0, 0)] * (x.ndim - 1), mode="edge")
    if x.ndim == 1: return np.convolve(xp, k, "valid")
    return np.stack([np.convolve(xp[:, j], k, "valid") for j in range(x.shape[1])], 1)


# ---------- повороты ----------
def qmul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def q2m(q):
    """Кватернионы (..., 4) -> матрицы (..., 3, 3)."""
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def m2q(R):
    w = math.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    return np.array([w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)])


def rot_between(u, v):
    """Наименьшие повороты (..., 3, 3), переводящие единичные u в v."""
    ax = np.cross(u, v); s = np.linalg.norm(ax, axis=-1, keepdims=True); c = np.sum(u * v, -1)[..., None]
    k = ax / np.maximum(s, 1e-12); K = np.zeros(u.shape[:-1] + (3, 3))
    K[..., 0, 1], K[..., 0, 2], K[..., 1, 0], K[..., 1, 2], K[..., 2, 0], K[..., 2, 1] = -k[..., 2], k[..., 1], k[..., 2], -k[..., 0], -k[..., 1], k[..., 0]
    I = np.broadcast_to(np.eye(3), K.shape)
    return I + s[..., None] * K + (1 - c)[..., None] * (K @ K)


def view_rot(yaw, pitch, roll=0.0):
    """Мир <- вид: курс yaw вправо, наклон pitch вверх, градусы."""
    cy, sy, cp, sp = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)), math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]); Rx = np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]])
    return Ry @ Rx


def rays_at(proj, fov, W, H, X, Y):
    """Лучи вида для координат пикселей X, Y (центр кадра 0, y вверх) в проекции rect / pannini, ширина fov по горизонтали."""
    if proj == "rect":
        f = (W / 2) / math.tan(math.radians(fov) / 2); v = np.stack([X, Y, np.full_like(X, f)], -1)
    elif proj == "pannini":
        f = (W / 2) / (2 * math.tan(math.radians(fov) / 4)); x, y = X / f, Y / f
        lam = 2 * np.arctan(x / 2); phi = np.arctan(y * (1 + np.cos(lam)) / 2)
        v = np.stack([np.cos(phi) * np.sin(lam), np.sin(phi), np.cos(phi) * np.cos(lam)], -1)
    else: raise ValueError(proj)
    return (v / np.linalg.norm(v, axis=-1, keepdims=True)).astype(np.float32)


def grid_rays(view, W, H, step=8):
    """Лучи вида в узлах сетки step: узел i стоит на пикселе step*i + (step-1)/2, как ожидает cv2.resize при растяжении."""
    gw, gh = W // step, H // step
    xs = np.arange(gw) * step + (step - 1) / 2 - W / 2 + 0.5; ys = -(np.arange(gh) * step + (step - 1) / 2 - H / 2 + 0.5)
    X, Y = np.meshgrid(xs.astype(np.float64), ys.astype(np.float64))
    return rays_at(view["proj"], view["fov"], W, H, X, Y)


# ---------- шаг lag: сдвиг датчика ----------
def cmd_lag(J):
    """Сдвиг в начале и в конце куска: часы датчика и кадров немного расходятся (16.12: -51 мс на 100 с клипа 014, -72 мс на 211 с),
    поэтому в plan сдвиг идет по прямой между замерами."""
    dur = J.get("lag_dur", 10.0); nw = J.get("lag_windows", 4)
    res = [lag_one(J, float(x), dur) for x in np.linspace(J["a"], J["b"] - dur, nw)]
    R = {"windows": res, "lags_ms": [r["lag_ms"] for r in res], "lag_ms": float(np.median([r["lag_ms"] for r in res])),
         "note": "ориентация для кадра во время tf берется по датчику во время tf + lag_ms; lag_ms это медиана окон. До 21.12 окна давали -66…-67 мс из-за дубля первого кадра (нет -fps_mode passthrough), верно около -50,8"}
    json.dump(R, open(os.path.join(J["out"], "lag.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); log("lag", R["lags_ms"])
    return R


def lag_one(J, a, dur):
    src = J["src"]; n_ = 720; c = 180
    pr = subprocess.Popen([FF, "-v", "error", "-hwaccel", "qsv", "-c:v", "hevc_qsv", "-ss", str(a), "-t", str(dur), "-i", src, "-map", "0:0",
                           "-filter_threads", "1", "-vf", f"hwdownload,format=nv12,scale={n_}:{n_}", "-fps_mode", "passthrough", "-f", "rawvideo", "-pix_fmt", "nv12", "-"], stdout=subprocess.PIPE)
    # -fps_mode passthrough обязателен (21.12): без него rawvideo выравнивается по частоте, и если первый кадр позже точки перемотки
    # больше чем на полкадра, ffmpeg его дублирует: все кадры сдвигаются на один, сдвиг датчика выходит на 16,7 мс меньше (-66,8 вместо -50,8)
    fr = []
    while True:
        raw = pr.stdout.read(n_ * n_ * 3 // 2)
        if len(raw) < n_ * n_ * 3 // 2: break
        fr.append(np.frombuffer(raw[:n_ * n_], np.uint8).reshape(n_, n_)[n_ // 2 - c:n_ // 2 + c, n_ // 2 - c:n_ // 2 + c].astype(np.float32))
    win = cv2.createHanningWindow((2 * c, 2 * c), cv2.CV_32F)
    d = np.array([cv2.phaseCorrelate(fr[i], fr[i + 1], win)[0] for i in range(len(fr) - 1)])
    per = frame_period(src); tf = (frame_index(a) + np.arange(len(d)) + 0.5) * per
    t, acc, gyr, md = load_imu(src)
    best = None
    for lag in np.arange(-150, 150.1, 1.0):
        tt = tf + lag / 1000
        for j in range(3):
            for k in range(2):
                r = np.corrcoef(d[:, k], np.interp(tt, t, gyr[:, j]))[0, 1]
                if best is None or abs(r) > abs(best[0]): best = (r, lag, j, k)
    pairs = {}
    for j in range(3):
        for k in range(2):
            cc = {lag: abs(np.corrcoef(d[:, k], np.interp(tf + lag / 1000, t, gyr[:, j]))[0, 1]) for lag in np.arange(-150, 150.1, 1.0)}
            lb = max(cc, key=cc.get); pairs[f"{'xy'[k]}~g{'xyz'[j]}"] = [float(lb), round(float(cc[lb]), 3)]
    log("пары", pairs)
    r0, lag0, j, k = best; cs = {}
    for lag in np.arange(lag0 - 3, lag0 + 3.01, 0.25): cs[lag] = abs(np.corrcoef(d[:, k], np.interp(tf + lag / 1000, t, gyr[:, j]))[0, 1])
    lag = max(cs, key=cs.get)
    R = {"lag_ms": round(float(lag), 2), "corr": round(float(r0), 4), "corr_at_0": round(float(np.corrcoef(d[:, k], np.interp(tf, t, gyr[:, j]))[0, 1]), 4),
         "pair": f"{'xy'[k]} картинки ~ гироскоп {'xyz'[j]}", "pairs": pairs, "frames": len(fr), "at": a, "dur": dur}
    log("lag окно", a, R["lag_ms"], R["corr"]); return R


# ---------- шаг plan: ориентация и курс ----------
def integrate(t, gyr, R0):
    """Кватернионы мир <- камера по угловой скорости в осях камеры."""
    q = m2q(R0); n = len(t); Q = np.empty((n, 4)); dt = np.diff(t, prepend=t[0] - (t[1] - t[0]))
    qw, qx, qy, qz = q
    for i in range(n):
        hx, hy, hz = 0.5 * dt[i] * gyr[i, 0], 0.5 * dt[i] * gyr[i, 1], 0.5 * dt[i] * gyr[i, 2]
        qw, qx, qy, qz = qw - qx * hx - qy * hy - qz * hz, qx + qw * hx + qy * hz - qz * hy, qy + qw * hy - qx * hz + qz * hx, qz + qw * hz + qx * hy - qy * hx
        s = 1 / math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz); qw, qx, qy, qz = qw * s, qx * s, qy * s, qz * s
        Q[i] = (qw, qx, qy, qz)
    return Q


def cmd_plan(J):
    src = J["src"]; a, b = J["a"], J["b"]; P = J.get("stab", {})
    lag = (P["lag_ms"] if "lag_ms" in P else json.load(open(os.path.join(J["out"], "lag.json"), encoding="utf-8"))["lag_ms"]) / 1000   # stab.lag_ms: задать вручную вместо замера
    lag_at = lambda x: np.full_like(np.asarray(x, float), lag)
    lp_s, head_s, speed, it_n = P.get("lp_s", 2.0), P.get("head_s", 1.0), P.get("speed", 0.0), P.get("iter", 3)
    t, acc, gyr, md = load_imu(src)
    m = (t >= a + lag - 12) & (t <= b + lag + 12); t, acc, gyr = t[m], acc[m], gyr[m]
    # 1. гироскоп: мир <- камера; старт по силе тяжести за первую секунду
    a0 = acc[:1000].mean(0); up = a0 / np.linalg.norm(a0)
    R0 = rot_between(up[None], np.array([[0.0, 1.0, 0.0]]))[0]           # мир <- камера: «вверх» камеры по датчику -> мировой y
    k = 5; n = len(t); n5 = n // k; t5 = t[:n5 * k].reshape(n5, k).mean(1); acc5 = acc[:n5 * k].reshape(n5, k, 3).mean(1); g5 = gyr[:n5 * k].reshape(n5, k, 3).mean(1)
    # смещение нуля гироскопа: при каком сдвиге вертикаль по одному гироскопу меньше всего гуляет против ускорения (Гаусс-Ньютон, 200 Гц)
    def resid(bv):
        Rg_ = q2m(integrate(t5, g5 - bv, R0)); u_ = gauss(np.einsum("nij,nj->ni", Rg_, acc5), lp_s * 200); u_ /= np.linalg.norm(u_, axis=1, keepdims=True)
        r_ = u_[:, [0, 2]]; return (r_ - r_.mean(0)).ravel()
    bias = np.zeros(3)
    for _ in range(P.get("bias_iter", 3)):
        r0 = resid(bias); Jm = np.stack([(resid(bias + e) - r0) / 1e-4 for e in np.eye(3) * 1e-4], 1)
        bias = bias - np.linalg.lstsq(Jm, r0, rcond=None)[0]
    bias_deg_s = np.degrees(bias)
    Q = integrate(t, gyr - bias, R0)
    # 2. 200 Гц для вертикали
    Rg = q2m(Q[:n5 * k:k])                                              # мир <- камера по одному гироскопу
    C = np.broadcast_to(np.eye(3), (n5, 3, 3)).copy()                    # поправка наклона: мир <- мир по гироскопу
    for _ in range(it_n):
        Rw = C @ Rg
        aw = np.einsum("nij,nj->ni", Rw, acc5)                           # ускорение в мировых осях, g (покой: (0, 1, 0))
        f = Rw[:, :, 2]; hd = np.unwrap(np.arctan2(f[:, 0], f[:, 2])); hd_s = gauss(hd, head_s * 200)
        if speed > 0:                                                    # центростремительное: v * dкурс/dt вправо от движения
            w_h = np.gradient(hd_s, t5); r_ = np.stack([np.cos(hd_s), np.zeros_like(hd_s), -np.sin(hd_s)], 1)
            aw = aw - (speed * w_h / 9.81)[:, None] * r_
        u = gauss(aw, lp_s * 200); u /= np.linalg.norm(u, axis=1, keepdims=True)
        C = rot_between(u, np.broadcast_to([0.0, 1.0, 0.0], u.shape)) @ C
    # 3. на каждый кадр
    per = frame_period(src); n_out = int(round((b - a) * FPS)); tf = (frame_index(a) + 2 * np.arange(n_out)) * per
    ti = tf + lag_at(tf)
    j = np.clip(np.searchsorted(t, ti), 1, n - 1); w = ((ti - t[j - 1]) / (t[j] - t[j - 1]))[:, None]
    q0, q1 = Q[j - 1], Q[j]; q1 = np.where((np.sum(q0 * q1, 1) < 0)[:, None], -q1, q1); qf = q0 * (1 - w) + q1 * w
    qf /= np.linalg.norm(qf, axis=1, keepdims=True); Rgf = q2m(qf)
    Cq = np.array([m2q(c) for c in C]); Cf = np.stack([np.interp(ti, t5, Cq[:, i]) for i in range(4)], 1); Cf /= np.linalg.norm(Cf, axis=1, keepdims=True)
    Rf = q2m(Cf) @ Rgf                                                   # мир <- камера на каждый кадр
    f = Rf[:, :, 2]; hd = np.unwrap(np.arctan2(f[:, 0], f[:, 2])); hd_s = gauss(hd, head_s * FPS)
    # остаток: насколько гироскоп разошелся с вертикалью (поправка C) и размах курса до и после сглаживания
    corr_deg = np.degrees(np.arccos(np.clip(np.array([c[1, 1] for c in C]), -1, 1)))
    st = {"frames": n_out, "frame_period_ms": round(per * 1000, 4), "gyro_bias_deg_s": [round(float(x), 3) for x in bias_deg_s], "lag_ms_first_last": [round(float(lag_at(tf[0]) * 1000), 1), round(float(lag_at(tf[-1]) * 1000), 1)], "tilt_fix_deg": {"median": round(float(np.median(corr_deg)), 2), "max": round(float(corr_deg.max()), 2)},
          "heading_sway_deg_p95": round(float(np.degrees(np.percentile(np.abs(hd - hd_s), 95))), 2),
          "heading_rate_deg_s_max": round(float(np.degrees(np.abs(np.gradient(hd_s, tf)).max())), 1),
          "heading_acc_deg_s2_max": round(float(np.degrees(np.abs(np.gradient(np.gradient(hd_s, tf), tf)).max())), 1)}
    np.savez(os.path.join(J["out"], "plan.npz"), tf=tf, R=Rf, head=hd_s, head_raw=hd, gyr_f=np.stack([np.interp(ti, t, gyr[:, i]) for i in range(3)], 1))
    json.dump(st, open(os.path.join(J["out"], "plan.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); log("plan", st)


def view_R(view, head):
    """Мир <- вид для кадра: курс по движению + поворот вида."""
    return view_rot(math.degrees(head) + view["yaw"], view["pitch"])


# ---------- построчное считывание ----------
def rs_maps(calib, d, om, rs):
    """Поправка построчного считывания: строка v картинки объектива снята в момент (v/N - 0,5) * readout * sign от середины кадра
    (середину учитывает сдвиг датчика). Камера за это время повернулась на om * dt (om: угловая скорость в осях камеры, рад/с),
    луч в осях камеры в момент строки: d - dt * (om x d). Одна итерация (ошибка второго порядка). Возвращает карты обоих объективов
    без поправки и с поправкой: ((m0, m1), w0), (m0r, m1r)."""
    (m0, m1), w0 = MAPS(calib, STITCH, N, d); sign, ro = rs; out = []
    for k, m in enumerate((m0, m1)):
        dt = sign * (m[1] / N - 0.5) * ro
        dk = d - dt[..., None] * np.cross(np.broadcast_to(om.astype(np.float32), d.shape), d); dk /= np.linalg.norm(dk, axis=-1, keepdims=True)
        out.append(MAP1(calib, STITCH, N, dk.astype(np.float32), k))
    return ((m0, m1), w0), out


# ---------- шов ----------
class Seam:
    """Полоса у меридиана c (±90° в осях камеры): ±B градусов по долготе, широта -85..85, ppd точек на градус (Y), вдвое меньше для UV."""

    def __init__(self, calib, c, B=10.0, ppd=12.0, fs=0.5, xonly=True, ysm=2.0, mode="blend", feather=1.0, lam=0.3, margin=2.0):
        self.c, self.B, self.ppd, self.fs = c, B, ppd, fs; self.lat0 = 85.0
        self.xonly, self.ysm = xonly, ysm                                # поток только по долготе, сглаживание по широте ysm градусов
        self.calib = calib
        self.mode, self.fe, self.lam, self.margin = mode, feather * ppd, lam, int(margin * ppd); self.path = None   # mode "cut": стык по строкам, где картинки совпадают
        self.parts = {}
        for name, p in (("y", ppd), ("uv", ppd / 2)):
            bw, bh = int(round(2 * B * p)), int(round(2 * self.lat0 * p))
            lon = np.radians(c - B + (np.arange(bw) + 0.5) / p); lat = np.radians(self.lat0 - (np.arange(bh) + 0.5) / p)
            Lo, La = np.meshgrid(lon, lat); d = np.stack([np.cos(La) * np.sin(Lo), np.sin(La), np.cos(La) * np.cos(Lo)], -1).astype(np.float32)
            (m0, m1), _ = MAPS(calib, STITCH, N, d)
            if name == "uv": m0 = ((m0[0] - 0.5) / 2, (m0[1] - 0.5) / 2); m1 = ((m1[0] - 0.5) / 2, (m1[1] - 0.5) / 2)
            s = (np.arange(bw) + 0.5) / bw; w = 3 * s * s - 2 * s * s * s; w = (w if c < 0 else 1 - w).astype(np.float32)[None, :].repeat(bh, 0)
            X, Y = np.meshgrid(np.arange(bw, dtype=np.float32), np.arange(bh, dtype=np.float32))
            self.parts[name] = dict(bw=bw, bh=bh, m0=[x.astype(np.float32) for x in m0], m1=[x.astype(np.float32) for x in m1], w=w, X=X, Y=Y)
        self.dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM); self.F = None; self.Fok = None

    def rs_delta(self, r0, r1, om, rs):
        """Поправка считывания для строк r0..r1 полосы Y: сдвиг карт объективов (dx, dy) по сетке 1/8 и растяжение до полной полосы."""
        h = r1 - r0; gh = -(-h // 8); bw = self.parts["y"]["bw"]; gw = bw // 8
        x = np.arange(gw) * 8 + 3.5; y = r0 + np.arange(gh) * 8 + 3.5
        lon = np.radians(self.c - self.B + (x + 0.5) / self.ppd); lat = np.radians(self.lat0 - (y + 0.5) / self.ppd)
        Lo, La = np.meshgrid(lon, lat); d = np.stack([np.cos(La) * np.sin(Lo), np.sin(La), np.cos(La) * np.cos(Lo)], -1).astype(np.float32)
        ((m0, m1), _), (m0r, m1r) = rs_maps(self.calib, d, om, rs); D = []
        for m, mr in ((m0, m0r), (m1, m1r)):
            D.append([cv2.resize((mr[i] - m[i]).astype(np.float32), (bw, gh * 8), interpolation=cv2.INTER_LINEAR)[:h] for i in (0, 1)])
        return D

    def band(self, L, gain, tsm, lat_lo, lat_hi, rs=None, om=None):
        """L: [(Y0, UV0), (Y1, UV1)] картинки объективов; gain: (gY0, gY1, dUV0, dUV1); tsm: доля прошлого потока (сглаживание по времени);
        считаются только строки полосы с широтой lat_lo..lat_hi (видимая часть шва). Возвращает (строка начала Y, полоса Y, полоса UV)."""
        py, pu = self.parts["y"], self.parts["uv"]
        r0 = max(0, int((self.lat0 - lat_hi) * self.ppd) // 48 * 48); r1 = min(py["bh"], int(math.ceil((self.lat0 - lat_lo) * self.ppd / 48)) * 48)   # шаг 4° по широте: размер полосы меняется реже
        if r1 - r0 < 160:                                                # DIS на мелкой полосе падает: не меньше 160 строк (13°)
            c_ = (r0 + r1) // 2; r0 = max(0, min(py["bh"] - 160, c_ - 80)) // 4 * 4; r1 = min(py["bh"], r0 + 160)
        sl = slice(r0, r1); su = slice(r0 // 2, r1 // 2)
        M0 = [py["m0"][0][sl], py["m0"][1][sl]]; M1 = [py["m1"][0][sl], py["m1"][1][sl]]
        U0 = [pu["m0"][0][su], pu["m0"][1][su]]; U1 = [pu["m1"][0][su], pu["m1"][1][su]]
        if rs is not None and rs[0] != 0:                                # поправка считывания: сдвиг карт обоих объективов
            D = self.rs_delta(r0, r1, om, rs); hu = su.stop - su.start
            M0 = [M0[i] + D[0][i] for i in (0, 1)]; M1 = [M1[i] + D[1][i] for i in (0, 1)]
            U0 = [U0[i] + cv2.resize(D[0][i], (pu["bw"], hu)) / 2 for i in (0, 1)]; U1 = [U1[i] + cv2.resize(D[1][i], (pu["bw"], hu)) / 2 for i in (0, 1)]
        a = cv2.remap(L[0][0], M0[0], M0[1], cv2.INTER_LINEAR).astype(np.float32) * gain[0]
        b = cv2.remap(L[1][0], M1[0], M1[1], cv2.INTER_LINEAR).astype(np.float32) * gain[1]
        ga = cv2.resize(np.clip(a, 0, 255).astype(np.uint8), None, fx=self.fs, fy=self.fs); gb = cv2.resize(np.clip(b, 0, 255).astype(np.uint8), None, fx=self.fs, fy=self.fs)
        if self.F is None: self.F = np.zeros((py["bh"], py["bw"], 2), np.float32); self.Fok = np.zeros(py["bh"], bool)
        prev = self.F[sl]; has = self.Fok[sl].all()
        if ga.shape != getattr(self, "dis_shape", None):                 # DIS падает, если размер картинки меняется между вызовами: новый объект
            self.dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM); self.dis_shape = ga.shape
        Fl = self.dis.calc(ga, gb, (cv2.resize(prev, (ga.shape[1], ga.shape[0])) * self.fs).copy() if has else None)
        F = cv2.resize(Fl, (py["bw"], r1 - r0)) / self.fs
        if self.xonly == "smooth":                                       # 21.12 v4: сдвиг по высоте настоящий (ограждение в 2 м расходится по высоте), но плавный: гладкий по обеим осям ysm, по долготе точный
            F[..., 1] = cv2.GaussianBlur(F[..., 1], (0, 0), sigmaX=self.ysm * self.ppd, sigmaY=self.ysm * self.ppd); F[..., 0] = cv2.GaussianBlur(F[..., 0], (0, 0), sigmaX=1, sigmaY=0.5 * self.ppd)
        elif self.xonly:                                                 # v2-v3: сдвиг по высоте обнулен (замечание на просмотре про «воду»); вышло двоение реек по всей полосе
            F[..., 1] = 0; F[..., 0] = cv2.GaussianBlur(F[..., 0], (0, 0), sigmaX=1, sigmaY=self.ysm * self.ppd)
        if has and tsm > 0: F = tsm * prev + (1 - tsm) * F
        self.F[sl] = F; self.Fok[sl] = True
        X, Y = py["X"][sl], py["Y"][:r1 - r0]
        if self.mode == "cut": return self.cut(L, U0, U1, gain, a, b, F, X, Y, r0, r1, su)
        w = py["w"][sl]
        aw = cv2.remap(a, X - (1 - w) * F[..., 0], Y - (1 - w) * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        bw_ = cv2.remap(b, X + w * F[..., 0], Y + w * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        by = aw * w + bw_ * (1 - w)
        hu = su.stop - su.start; Fu = cv2.resize(F, (pu["bw"], hu)) / 2; wu1 = pu["w"][su]; wu = wu1[..., None]; Xu, Yu = pu["X"][su], pu["Y"][:hu]
        au = cv2.remap(L[0][1], U0[0], U0[1], cv2.INTER_LINEAR).astype(np.float32) + gain[2]
        bu = cv2.remap(L[1][1], U1[0], U1[1], cv2.INTER_LINEAR).astype(np.float32) + gain[3]
        auw = cv2.remap(au, Xu - (1 - wu1) * Fu[..., 0], Yu - (1 - wu1) * Fu[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        buw = cv2.remap(bu, Xu + wu1 * Fu[..., 0], Yu + wu1 * Fu[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        return r0, by, auw * wu + buw * (1 - wu)

    def cut(self, L, U0, U1, gain, a, b, F, X, Y, r0, r1, su):
        """Стык вместо смешивания по всей полосе (замечание на просмотре 21.12: «за напарником следует полоса склейки»: плавный поток растягивал фон
        между близким напарником и дальним фоном, сглаживание по времени тянуло растяжку за ним). Объектив b подгоняется потоком к a у стыка,
        к своему краю полосы подгонка сходит на нет (с картинкой вне полосы разрыва нет). Стык: в каждой строке столбец, где |a - b подогнанный|
        меньше всего (динамическое программирование, шаг не больше 1 столбца на строку, штраф lam за уход от стыка прошлого кадра,
        у краев полосы margin стыка нет). Переход по обе стороны стыка шириной feather."""
        py, pu = self.parts["y"], self.parts["uv"]; h, bw = a.shape; right_b = self.c > 0   # при c = +90 объектив 0 (a) слева, 1 (b) справа
        bwf = cv2.remap(b, X + F[..., 0], Y + F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        C = cv2.blur(np.abs(a - bwf), (9, 9)); xs = np.arange(bw, dtype=np.float32)
        C[:, :self.margin] = 1e4; C[:, bw - self.margin:] = 1e4
        if self.path is None: self.path = np.full(py["bh"], bw / 2, np.float32)
        prev = self.path[r0:r1]; acc = C[0] + self.lam * np.abs(xs - prev[0]); back = np.zeros((h, bw), np.int8)
        for y in range(1, h):
            l = np.concatenate([[np.inf], acc[:-1]]); r = np.concatenate([acc[1:], [np.inf]]); st = np.stack([l, acc, r]); i = st.argmin(0)
            acc = C[y] + self.lam * np.abs(xs - prev[y]) + st[i, np.arange(bw)]; back[y] = i - 1
        path = np.empty(h, np.float32); x = int(acc.argmin())
        for y in range(h - 1, -1, -1): path[y] = x; x = int(np.clip(x + int(back[y, x]), 0, bw - 1))
        self.path[r0:r1] = path
        pc = path[:, None]; e = bw - 1.0
        t = np.clip((e - X) / np.maximum(e - pc, 1), 0, 1) if right_b else np.clip(X / np.maximum(pc, 1), 0, 1)   # подгонка b: 1 у стыка, 0 у края полосы со стороны b
        t = np.where((X <= pc) if right_b else (X >= pc), 1.0, t).astype(np.float32)
        bwt = cv2.remap(b, X + t * F[..., 0], Y + t * F[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        w = np.clip(0.5 - (X - pc) / (2 * self.fe), 0, 1) if right_b else np.clip(0.5 + (X - pc) / (2 * self.fe), 0, 1)   # вес a
        by = a * w + bwt * (1 - w)
        hu = su.stop - su.start; Xu, Yu = pu["X"][su], pu["Y"][:hu]
        Fu = cv2.resize(F, (pu["bw"], hu)) / 2; tu = cv2.resize(t, (pu["bw"], hu)); wu = cv2.resize(w.astype(np.float32), (pu["bw"], hu))[..., None]
        au = cv2.remap(L[0][1], U0[0], U0[1], cv2.INTER_LINEAR).astype(np.float32) + gain[2]
        bu = cv2.remap(L[1][1], U1[0], U1[1], cv2.INTER_LINEAR).astype(np.float32) + gain[3]
        buw = cv2.remap(bu, Xu + tu * Fu[..., 0], Yu + tu * Fu[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        return r0, by, au * wu + buw * (1 - wu)

    def view_maps(self, lon, lat, name, r0=0):
        p = self.parts[name]; P_ = self.ppd if name == "y" else self.ppd / 2; r0 = r0 if name == "y" else r0 // 2
        u = ((lon - (self.c - self.B)) * P_ - 0.5).astype(np.float32); v = ((self.lat0 - lat) * P_ - 0.5 - r0).astype(np.float32)
        return u, v, (u >= 0) & (u <= p["bw"] - 1)


class Seam5(Seam):
    """v5 (22.12.2026, оба варианта приняты на просмотре после разбора v4: «за напарником и перед ним (там плавает) есть искажение картинки у нас»).
    Разбор v4 (попиксельное сравнение с эталоном): лишняя нестабильность против Studio на стороне второго объектива в 4-10° от шва, там v4 тянул
    картинку b потоком с весом от линии стыка до края полосы, и растяжка менялась каждый кадр (2,2 px за кадр в среднем).
    Что иначе в v5 (режим seam.mode = "cut5", два прохода):
      1) поток считается по всей высоте полосы одного размера (DIS не пересоздается), начало от потока прошлого кадра;
      2) постоянная разница объективов S (медиана потока по всей минуте в каждой точке полосы, сглаженная по 1,5°) неподвижна во времени;
         остаток R = F - S сглаживается по времени окном Гаусса ±0,5 с вперед и назад (без запаздывания);
      3) сдвиг D = S + R делится поровну: a берется со сдвигом -D/2, b со сдвигом +D/2, вес g зависит только от места в полосе
         (1 в середине ±core, к краям полосы спадает до 0), а не от линии стыка: прыжок линии стыка больше не двигает картинку;
      4) линия стыка ищется в середине ±core по совмещенным картинкам (как в v4: строка за строкой, штраф за уход от прошлого кадра),
         затем сглаживается по времени тем же окном ±0,5 с."""

    def __init__(self, calib, c, B=10.0, core=4.0, tsig=0.25, fb=None, color=False, lowmem=False, split=0.5, split_static=None, robust=False, near=None, fbc=False, near_path=False, mb=0, near_mode="raw", **kw):
        super().__init__(calib, c, B, **kw)
        self.sa_, self.sb_ = split, 1.0 - split                            # доля сдвига (остатка потока) на объектив a (v5: поровну, 0,5); 0: весь сдвиг на b
        self.near_mode = near_mode                                          # v9: "raw" (v8: поток кадра) или "static" (на близком предмете без потока, только постоянная часть S)
        self.fbc, self.near_path, self.mb = fbc, near_path, mb               # v9: проверка потока туда-обратно, линия стыка по краю близкого предмета, смешивание по пирамиде
        self.dis_b = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM) if fbc else None; self.Fb_prev = None
        self.robust, self.near = robust, near                              # v8: устойчивое выравнивание цвета; near = [порог, ширина] px: близкие предметы (шапка) по потоку кадра
        ss = split if split_static is None else split_static; self.ssa, self.ssb = ss, 1.0 - ss   # v6: доля постоянной части S на объектив a (0: S весь на b, a у шва не растягивается)
        self.sf = self.fs / 2 if lowmem else self.fs; self.fr, self.fc = (8, 4) if lowmem else (4, 2)   # v6: хранение картинок для линии стыка и потока вдвое мельче (машина с 8 ГБ памяти)
        self.core, self.tsig = core, tsig; self.pre = None; self.k = 0; self.Fl_prev = None; self.Dk = -1
        self.fb = B if fb is None else fb; self.color = color                # v6: поток в ±fb у шва, сдвиг спадает до 0 к краю широкой полосы ±B; color: выравнивание по строкам
        x0 = int(round((B - self.fb) * self.ppd)); self.cs = slice(x0, self.parts["y"]["bw"] - x0); self.off = B - self.fb
        for name, p in (("y", self.ppd), ("uv", self.ppd / 2)):
            P_ = self.parts[name]; P_["g"] = self.gwin(P_["bw"], p); P_["gn"] = self.gwin(P_["bw"], p, 0.0, self.fb)   # v6: g для постоянной части S (до ±B), gn для остатка потока (до ±fb)
        self.margin = int(round((B - core) * self.ppd))

    def gwin(self, bw, p, off=0.0, Be=None):
        """Вес сдвига по месту в полосе: 1 в середине ±core, плавно до 0 к ±Be (по умолчанию край полосы B); off: столбец 0 отстоит от края полосы на off градусов."""
        Be = self.B if Be is None else Be
        d = np.abs(-self.B + off + (np.arange(bw) + 0.5) / p); s = np.clip((Be - d) / (Be - self.core), 0, 1)
        return np.where(d <= self.core, 1.0, s * s * (3 - 2 * s)).astype(np.float32)[None, :]

    def lens(self, L, gain, r0, r1, rs, om, uv=False, cs=slice(None)):
        py, pu = self.parts["y"], self.parts["uv"]; sl = slice(r0, r1); su = slice(r0 // 2, r1 // 2)
        cu = slice(None) if cs.start is None else slice(cs.start // 2, cs.stop // 2)
        M0 = [py["m0"][0][sl, cs], py["m0"][1][sl, cs]]; M1 = [py["m1"][0][sl, cs], py["m1"][1][sl, cs]]
        U0 = [pu["m0"][0][su, cu], pu["m0"][1][su, cu]]; U1 = [pu["m1"][0][su, cu], pu["m1"][1][su, cu]]
        if rs is not None and rs[0] != 0:
            D = self.rs_delta(r0, r1, om, rs); hu = su.stop - su.start
            M0 = [M0[i] + D[0][i][:, cs] for i in (0, 1)]; M1 = [M1[i] + D[1][i][:, cs] for i in (0, 1)]
            if uv: U0 = [U0[i] + cv2.resize(D[0][i], (pu["bw"], hu))[:, cu] / 2 for i in (0, 1)]; U1 = [U1[i] + cv2.resize(D[1][i], (pu["bw"], hu))[:, cu] / 2 for i in (0, 1)]
        a = cv2.remap(L[0][0], M0[0], M0[1], cv2.INTER_LINEAR).astype(np.float32) * gain[0]
        b = cv2.remap(L[1][0], M1[0], M1[1], cv2.INTER_LINEAR).astype(np.float32) * gain[1]
        if not uv: return a, b
        au = cv2.remap(L[0][1], U0[0], U0[1], cv2.INTER_LINEAR).astype(np.float32) + gain[2]
        bu = cv2.remap(L[1][1], U1[0], U1[1], cv2.INTER_LINEAR).astype(np.float32) + gain[3]
        return a, b, au, bu

    def pre_frame(self, k, nf, L, gain, rs, om, lat_lo, lat_hi):
        """Проход 1: полоса по всей высоте, поток DIS (начало от прошлого кадра), сглаживание по месту как в v4; хранение в уменьшенном виде."""
        py = self.parts["y"]; bh = py["bh"]; bw = self.cs.stop - self.cs.start if self.cs.start is not None else py["bw"]
        if self.color: a, b, au, bu = self.lens(L, gain, 0, bh, rs, om, uv=True, cs=self.cs)
        else: a, b = self.lens(L, gain, 0, bh, rs, om, cs=self.cs)
        ga = cv2.resize(np.clip(a, 0, 255).astype(np.uint8), None, fx=self.fs, fy=self.fs); gb = cv2.resize(np.clip(b, 0, 255).astype(np.uint8), None, fx=self.fs, fy=self.fs)
        sa_ = (int(round(bh * self.sf)), int(round(bw * self.sf)))
        if self.pre is None:
            self.pre = {"F": np.full((nf, bh // self.fr, bw // self.fc, 2), np.nan, np.float16), "A": np.zeros((nf,) + sa_, np.uint8), "B": np.zeros((nf,) + sa_, np.uint8),
                        "has": np.zeros(nf, bool), "lat": np.zeros((nf, 2), np.float32), "C": np.full((nf, bh // 2, 6), np.nan, np.float32) if self.color else None,
                        "NR": np.zeros((nf, bh // 2), np.float16) if self.near else None,
                        "CF": np.ones((nf, bh // self.fr, bw // self.fc), np.float16) if self.fbc else None}
        Fl = self.dis.calc(ga, gb, self.Fl_prev.copy() if self.Fl_prev is not None else None); self.Fl_prev = Fl
        if self.fbc:                                                     # v9: поток обратно b->a; доверие = совпадение туда-обратно (2 px уменьшенной полосы = 4 px полосы)
            Fbk = self.dis_b.calc(gb, ga, self.Fb_prev.copy() if self.Fb_prev is not None else None); self.Fb_prev = Fbk
            hh, ww = ga.shape; xx, yy = np.meshgrid(np.arange(ww, dtype=np.float32), np.arange(hh, dtype=np.float32))
            Fb2 = cv2.remap(Fbk, xx + Fl[..., 0], yy + Fl[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            cf_ = np.exp(-(np.hypot(Fl[..., 0] + Fb2[..., 0], Fl[..., 1] + Fb2[..., 1]) / 2.0) ** 2)
        F = cv2.resize(Fl, (bw, bh)) / self.fs
        if self.xonly == "smooth":
            F[..., 1] = cv2.GaussianBlur(F[..., 1], (0, 0), sigmaX=self.ysm * self.ppd, sigmaY=self.ysm * self.ppd); F[..., 0] = cv2.GaussianBlur(F[..., 0], (0, 0), sigmaX=1, sigmaY=0.5 * self.ppd)
        elif self.xonly:
            F[..., 1] = 0; F[..., 0] = cv2.GaussianBlur(F[..., 0], (0, 0), sigmaX=1, sigmaY=self.ysm * self.ppd)
        P_ = self.pre; P_["F"][k] = cv2.resize(F, (bw // self.fc, bh // self.fr), interpolation=cv2.INTER_AREA)
        if self.fbc: P_["CF"][k] = cv2.resize(cf_.astype(np.float32), (bw // self.fc, bh // self.fr), interpolation=cv2.INTER_AREA)
        P_["A"][k] = ga if ga.shape == sa_ else cv2.resize(ga, sa_[::-1], interpolation=cv2.INTER_AREA); P_["B"][k] = gb if gb.shape == sa_ else cv2.resize(gb, sa_[::-1], interpolation=cv2.INTER_AREA); P_["has"][k] = True; P_["lat"][k] = (lat_lo, lat_hi)
        if self.near:                                                    # v8: близость по строкам: 90-й процентиль модуля потока в середине ±core
            kc_ = slice(int(round((self.fb - self.core) * self.ppd)), int(round((self.fb + self.core) * self.ppd)))
            P_["NR"][k] = np.percentile(np.hypot(F[:, kc_, 0], F[:, kc_, 1]), 90, axis=1).reshape(-1, 2).max(1)
        if self.color:                                                   # v6: яркость и цвет объективов по строкам в середине ±core, картинки совмещены потоком этого кадра
            X, Y = py["X"][:, :bw], py["Y"][:, :bw]; kc = slice(int(round((self.fb - self.core) * self.ppd)), int(round((self.fb + self.core) * self.ppd)))
            aw = cv2.remap(a, X - F[..., 0] / 2, Y - F[..., 1] / 2, cv2.INTER_LINEAR)[:, kc]; bw_ = cv2.remap(b, X + F[..., 0] / 2, Y + F[..., 1] / 2, cv2.INTER_LINEAR)[:, kc]
            m = (aw > 8) & (aw < 247) & (bw_ > 8) & (bw_ < 247)
            if self.robust:                                              # v8: только точки, где картинки совпали и нет близких предметов (шапка оператора тянула синий и засвет по строкам)
                m &= (np.abs(aw - bw_) < 15) & (np.hypot(F[:, kc, 0], F[:, kc, 1]) < 8)
            n = m.sum(1).reshape(-1, 2).sum(1); sa = (aw * m).sum(1).reshape(-1, 2).sum(1); sb = (bw_ * m).sum(1).reshape(-1, 2).sum(1)
            Fu = cv2.resize(F, (bw // 2, bh // 2)) / 2
            Xu = np.ascontiguousarray(np.broadcast_to(np.arange(bw // 2, dtype=np.float32)[None, :], (bh // 2, bw // 2))); Yu = np.ascontiguousarray(np.broadcast_to(np.arange(bh // 2, dtype=np.float32)[:, None], (bh // 2, bw // 2)))
            ku = slice(kc.start // 2, kc.stop // 2); mu = m.reshape(bh // 2, 2, -1).all(1)[:, ::2][:, :ku.stop - ku.start]
            auw = cv2.remap(au, Xu - Fu[..., 0] / 2, Yu - Fu[..., 1] / 2, cv2.INTER_LINEAR)[:, ku]; buw = cv2.remap(bu, Xu + Fu[..., 0] / 2, Yu + Fu[..., 1] / 2, cv2.INTER_LINEAR)[:, ku]
            nu = np.maximum(mu.sum(1), 1)[:, None]; ua = (auw * mu[..., None]).sum(1) / nu; ub = (buw * mu[..., None]).sum(1) / nu
            Cr = np.stack([sa / np.maximum(n, 1), sb / np.maximum(n, 1), ua[:, 0], ub[:, 0], ua[:, 1], ub[:, 1]], 1).astype(np.float32); Cr[n < (60 if self.robust else 40)] = np.nan
            P_["C"][k] = Cr

    def tsmooth(self, X, v, fps):
        """Окно Гаусса по времени (ось 0) ±2 сигмы = ±0,5 с, вперед и назад, только по кадрам v; X float32."""
        sig = self.tsig * fps; rad = int(round(2 * sig)); nf = len(X); num = np.zeros_like(X); den = np.zeros(nf, np.float32); vf = v.astype(np.float32)
        Xz = np.where(v.reshape((-1,) + (1,) * (X.ndim - 1)), X, 0)
        for j in range(-rad, rad + 1):
            wj = math.exp(-0.5 * (j / sig) ** 2); lo, hi = max(0, -j), min(nf, nf - j)
            num[lo:hi] += wj * Xz[lo + j:hi + j]; den[lo:hi] += wj * vf[lo + j:hi + j]
        return num / np.maximum(den, 1e-6).reshape((-1,) + (1,) * (X.ndim - 1))

    def finish(self, fps, out_npz=None):
        """Между проходами: S, сглаживание остатка по времени, линия стыка по кадрам и ее сглаживание; замеры для приемки."""
        P_ = self.pre
        if P_ is None or not P_["has"].any(): return
        v = P_["has"]; idx = np.where(v)[0]; F = P_["F"]; nf, h4, w2 = F.shape[:3]; t0 = time.perf_counter()
        S = np.zeros((h4, w2, 2), np.float32)
        for r in range(0, h4, 32): S[r:r + 32] = np.median(F[idx, r:r + 32].astype(np.float32), 0)
        for i in (0, 1): S[..., i] = cv2.GaussianBlur(S[..., i], (0, 0), sigmaX=1.5 * self.ppd / self.fc, sigmaY=1.5 * self.ppd / self.fr)
        g4 = self.gwin(w2, self.ppd / self.fc, self.off, self.fb); dr_all = np.full(nf, np.nan, np.float32)   # сдвиг b за кадр до сглаживания по времени (по всей ширине полосы), для замера
        for k in idx[1:]:
            if v[k - 1]: dr_all[k] = float(np.nanmean(np.hypot(*(g4[..., None] * (F[k] - F[k - 1]).astype(np.float32) * self.sb_).transpose(2, 0, 1))))
        Fraw = F.copy() if self.near else None
        for r in range(0, h4, 32):
            R = self.tsmooth(F[:, r:r + 32].astype(np.float32) - S[r:r + 32], v, fps); F[:, r:r + 32] = np.where(v[:, None, None, None], S[r:r + 32] + R, np.nan)
        self.M = None
        if self.near:                                                    # v8: в строках близких предметов поток этого кадра без сглаживания по времени (параллакс шапки 14-87 px меняется быстрее 0,5 с)
            th, wd = self.near; Mr = np.clip((P_["NR"].astype(np.float32) - th) / wd, 0, 1); Mr[~v] = 0
            ker = cv2.getGaussianKernel(25, 6).astype(np.float32); Mt = Mr.copy()
            for j in (-2, -1, 1, 2): Mt = np.maximum(Mt, np.roll(Mr, j, 0))                       # по времени: максимум за ±2 кадра
            Mt = cv2.filter2D(Mt.T, -1, ker, borderType=cv2.BORDER_REPLICATE).T                  # по строкам: сглаживание ±2°
            self.M = Mt; M4 = cv2.resize(Mt, (h4, nf), interpolation=cv2.INTER_AREA)[:, :, None, None]
            for q in range(0, nf, 150):                                  # кусками по кадрам (машина с 8 ГБ памяти)
                sl_ = slice(q, q + 150); Mq = M4[sl_] * (P_["CF"][sl_].astype(np.float32)[..., None] if self.fbc else 1.0)   # v9: поток кадра только там, где он сошелся туда-обратно
                tgt = np.broadcast_to(S, F[sl_].shape) if self.near_mode == "static" else Fraw[sl_].astype(np.float32)
                F[sl_] = np.where(v[sl_, None, None, None], (1 - Mq) * F[sl_].astype(np.float32) + Mq * tgt, np.nan)
            del Fraw
        # линия стыка по совмещенным картинкам (уменьшенный масштаб fs)
        hf, wf = P_["A"].shape[1:]; Xf, Yf = np.meshgrid(np.arange(wf, dtype=np.float32), np.arange(hf, dtype=np.float32)); gf = self.gwin(wf, self.ppd * self.sf, self.off)[..., None]
        gfn = self.gwin(wf, self.ppd * self.sf, self.off, self.fb)[..., None]; Sf = cv2.resize(S, (wf, hf)) * self.sf
        marg = int(round((self.fb - self.core) * self.ppd * self.sf)); lam = self.lam / self.sf; xs = np.arange(wf, dtype=np.float32)
        paths = np.full((nf, hf), np.nan, np.float32); prev = None
        Mh = cv2.resize(self.M, (hf, nf), interpolation=cv2.INTER_AREA) if (self.near_path and getattr(self, "M", None) is not None) else None
        marg_n = int(round(1.0 * self.ppd * self.sf)); colx = np.arange(wf)[None, :]
        for k in idx:
            D = cv2.resize(F[k].astype(np.float32), (wf, hf)) * self.sf; Es = gf * Sf; Er = gfn * (D - Sf)
            EA = self.ssa * Es + self.sa_ * Er; EB = self.ssb * Es + self.sb_ * Er
            aw = cv2.remap(P_["A"][k].astype(np.float32), Xf - EA[..., 0], Yf - EA[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            bw_ = cv2.remap(P_["B"][k].astype(np.float32), Xf + EB[..., 0], Yf + EB[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            C = cv2.blur(np.abs(aw - bw_), (5, 5))
            if Mh is not None and Mh[k].max() > 0.5:                     # v9: в строках близкого предмета стык по всей полосе потока, дешевле по краям (разница / контраст)
                nr = Mh[k] > 0.5; gr = cv2.blur(np.abs(cv2.Sobel(aw, cv2.CV_32F, 1, 0)) + np.abs(cv2.Sobel(bw_, cv2.CV_32F, 1, 0)), (5, 5))
                C = np.where(nr[:, None], C / (1 + gr / 40), C); lo = np.where(nr, marg_n, marg)[:, None]
                C = np.where((colx < lo) | (colx >= wf - lo), 1e4, C)
            else: C[:, :marg] = 1e4; C[:, wf - marg:] = 1e4
            pv = prev if (prev is not None and k > 0 and v[k - 1]) else np.full(hf, wf / 2, np.float32)
            acc = C[0] + lam * np.abs(xs - pv[0]); back = np.zeros((hf, wf), np.int8)
            for y in range(1, hf):
                l_ = np.concatenate([[np.inf], acc[:-1]]); r_ = np.concatenate([acc[1:], [np.inf]]); st = np.stack([l_, acc, r_]); i_ = st.argmin(0)
                acc = C[y] + lam * np.abs(xs - pv[y]) + st[i_, np.arange(wf)]; back[y] = i_ - 1
            pth = np.empty(hf, np.float32); x = int(acc.argmin())
            for y in range(hf - 1, -1, -1): pth[y] = x; x = int(np.clip(x + int(back[y, x]), 0, wf - 1))
            paths[k] = pth; prev = pth
        paths_raw = paths.copy(); paths = np.where(v[:, None], self.tsmooth(np.nan_to_num(paths), v, fps), np.nan)
        if self.M is not None and self.near_mode != "static":            # v8: в строках близких предметов линия стыка этого кадра (обходит предмет), без сглаживания по времени
            Mf = cv2.resize(self.M, (hf, nf), interpolation=cv2.INTER_AREA); paths = np.where(v[:, None], (1 - Mf) * np.nan_to_num(paths) + Mf * np.nan_to_num(paths_raw), np.nan)
        self.paths = paths; self.S = S; self.Ccorr = None
        if self.color and P_["C"] is not None:                              # v6: поправка яркости (лог отношения) и цвета (разность U, V) по строкам, по месту ±2°, по времени ±0,5 с
            Cc = P_["C"]; X = np.stack([np.log(np.maximum(Cc[..., 0], 1) / np.maximum(Cc[..., 1], 1)), Cc[..., 2] - Cc[..., 3], Cc[..., 4] - Cc[..., 5]], -1)
            ok = ~np.isnan(X[..., 0]); X = np.where(ok[..., None], X, 0).astype(np.float32); sg = 2.0 * self.ppd / 2
            ker = cv2.getGaussianKernel(int(6 * sg) | 1, sg).astype(np.float32)
            for k in idx:
                w_ = cv2.filter2D(ok[k].astype(np.float32)[:, None], -1, ker, borderType=cv2.BORDER_REPLICATE)[:, 0]
                X[k] = cv2.filter2D(X[k] * ok[k][:, None], -1, ker, borderType=cv2.BORDER_REPLICATE) / np.maximum(w_, 1e-3)[:, None]
            self.Ccorr = self.tsmooth(X, v, fps); self.Craw = X
            if self.robust: self.Ccorr[..., 0] = np.clip(self.Ccorr[..., 0], -0.06, 0.06); self.Ccorr[..., 1:] = np.clip(self.Ccorr[..., 1:], -3, 3)
        if out_npz:                                                          # замеры: смещение картинок по кадрам и линия стыка, в точках полосы (12 на градус)
            lat4 = self.lat0 - (np.arange(h4) + 0.5) / (self.ppd / self.fr)
            pst = (paths + 0.5) / self.sf - 0.5; pst_raw = (paths_raw + 0.5) / self.sf - 0.5
            st_ = np.full((nf, 4), np.nan, np.float32)
            for k in idx[1:]:
                if not v[k - 1]: continue
                rows = (lat4 >= P_["lat"][k][0] - 3) & (lat4 <= P_["lat"][k][1] + 3)
                dd = np.hypot(*(g4[..., None] * (F[k] - F[k - 1]).astype(np.float32) * self.sb_).transpose(2, 0, 1))[rows]   # px полосы (12/°): поток хранится в этих единицах
                pc = cv2.resize(np.minimum(pst[k], pst[k - 1]).reshape(-1, 1), (1, h4))[:, 0][rows] / self.fc
                side = np.arange(w2)[None, :] > pc[:, None]
                st_[k] = (dd[side].mean(), np.percentile(dd[side], 95), dr_all[k], dd[~side].mean() if (~side).any() else np.nan)
            np.savez_compressed(out_npz, color=self.Ccorr[:, ::2].astype(np.float16) if self.Ccorr is not None else 0, color_raw=self.Craw[:, ::2].astype(np.float16) if self.Ccorr is not None else 0, off=self.off, fb=self.fb, path=pst.astype(np.float16), path_raw=pst_raw.astype(np.float16), S=S, lat=P_["lat"], has=v, warp=st_, ppd=self.ppd, fs=self.sf, B=self.B, core=self.core,
                                note="path: линия стыка, столбец полосы 12/° (строки через 2); warp: [сдвиг b за кадр за линией стыка среднее, p95, до сглаживания по времени среднее по всей полосе, сдвиг a среднее], px полосы")
        self.pre["A"] = self.pre["B"] = None; log("seam5", self.c, "между проходами", round(time.perf_counter() - t0, 1), "с")

    def band(self, L, gain, tsm, lat_lo, lat_hi, rs=None, om=None):
        py, pu = self.parts["y"], self.parts["uv"]; k = self.k; bh, bw = py["bh"], py["bw"]
        r0 = max(0, int((self.lat0 - lat_hi) * self.ppd) // 48 * 48); r1 = min(bh, int(math.ceil((self.lat0 - lat_lo) * self.ppd / 48)) * 48)
        if r1 - r0 < 160: c_ = (r0 + r1) // 2; r0 = max(0, min(bh - 160, c_ - 80)) // 4 * 4; r1 = min(bh, r0 + 160)
        a, b, au, bu = self.lens(L, gain, r0, r1, rs, om, uv=True)
        if self.Dk != k:
            Fk = self.pre["F"][k].astype(np.float32); pk = self.paths[k]
            if np.isnan(Fk).any(): Fk = np.nan_to_num(Fk)
            if np.isnan(pk).any(): pk = np.full_like(pk, self.pre["A"].shape[2] / 2 if self.pre.get("A") is not None else 60 * self.sf / self.fs)
            cw = (self.cs.stop - self.cs.start) if self.cs.start is not None else bw; x0 = self.cs.start or 0
            Dc = cv2.resize(Fk, (cw, bh)); self.Dfull = cv2.copyMakeBorder(Dc, 0, 0, x0, bw - cw - x0, cv2.BORDER_REPLICATE) if cw < bw else Dc   # за полосой потока сдвиг как на ее краю, вес g спадает к краю
            if getattr(self, "Sfull", None) is None:
                Sc = cv2.resize(self.S, (cw, bh)); self.Sfull = cv2.copyMakeBorder(Sc, 0, 0, x0, bw - cw - x0, cv2.BORDER_REPLICATE) if cw < bw else Sc
            self.Pfull = (cv2.resize(pk.reshape(-1, 1), (1, bh))[:, 0] + 0.5) / self.sf - 0.5 + x0; self.Dk = k
        D = self.Dfull[r0:r1]; g = py["g"]; X, Y = py["X"][r0:r1], py["Y"][:r1 - r0]
        Sx = self.Sfull[r0:r1]; Es = g[..., None] * Sx; Er = py["gn"][..., None] * (D - Sx)   # постоянная часть с весом g, остаток с весом gn
        EA = self.ssa * Es + self.sa_ * Er; EB = self.ssb * Es + self.sb_ * Er
        if self.Ccorr is not None:                                       # v6: яркость и цвет объективов навстречу друг другу по строкам, вес g
            cc = np.repeat(self.Ccorr[k][r0 // 2:(r1 + 1) // 2], 2, 0)[:r1 - r0]
            a = a * np.exp(-g * cc[:, 0:1] / 2); b = b * np.exp(g * cc[:, 0:1] / 2)
            cu_ = self.Ccorr[k][r0 // 2:r1 // 2]; gu_ = pu["g"]
            au = au - gu_[..., None] * cu_[:, None, 1:3] / 2; bu = bu + gu_[..., None] * cu_[:, None, 1:3] / 2
        aw = cv2.remap(a, X - EA[..., 0], Y - EA[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        bw_ = cv2.remap(b, X + EB[..., 0], Y + EB[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        pc = self.Pfull[r0:r1][:, None]
        fe = self.fe
        if getattr(self, "M", None) is not None:                         # v8: на близких предметах переход 0,3° вместо 1°: не смешивать две несовпавшие картинки
            mr = np.repeat(self.M[k][r0 // 2:(r1 + 1) // 2], 2)[:r1 - r0][:, None]; fe = self.fe * (1 - mr) + 0.3 * self.ppd * mr
        w = np.clip(0.5 - (X - pc) / (2 * fe), 0, 1) if self.c > 0 else np.clip(0.5 + (X - pc) / (2 * fe), 0, 1)   # вес a (как в v4)
        if self.mb:                                                      # v9: смешивание по пирамиде: резкий стык для мелких деталей, плавный для яркости
            ws = np.clip(0.5 - (X - pc) / (2 * 0.25 * self.ppd), 0, 1) if self.c > 0 else np.clip(0.5 + (X - pc) / (2 * 0.25 * self.ppd), 0, 1)
            by = mbblend(aw, bw_, ws.astype(np.float32), self.mb); w = ws
        else: by = aw * w + bw_ * (1 - w)
        su = slice(r0 // 2, r1 // 2); hu = su.stop - su.start; Xu, Yu = pu["X"][su], pu["Y"][:hu]; gu = pu["g"]
        DA = cv2.resize(EA, (pu["bw"], hu)) / 2; DB = cv2.resize(EB, (pu["bw"], hu)) / 2; wu = cv2.resize(w.astype(np.float32), (pu["bw"], hu))[..., None]
        auw = cv2.remap(au, Xu - DA[..., 0], Yu - DA[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        buw = cv2.remap(bu, Xu + DB[..., 0], Yu + DB[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        return r0, by, (mbblend(auw, buw, wu[..., 0], max(1, self.mb - 1)) if self.mb else auw * wu + buw * (1 - wu))


def mbblend(a, b, m, L):
    """Смешивание по пирамиде Лапласа (Burt, Adelson 1983): a и b раскладываются по частотам, каждая частота смешивается маской своего масштаба."""
    ga, gb, gm = [a.astype(np.float32)], [b.astype(np.float32)], [m.astype(np.float32)]
    for _ in range(L):
        if min(ga[-1].shape[:2]) < 8: break
        ga.append(cv2.pyrDown(ga[-1])); gb.append(cv2.pyrDown(gb[-1])); gm.append(cv2.pyrDown(gm[-1]))
    mm = lambda x: x[..., None] if ga[0].ndim == 3 else x
    out = ga[-1] * mm(gm[-1]) + gb[-1] * (1 - mm(gm[-1]))
    for i in range(len(ga) - 2, -1, -1):
        sz = (ga[i].shape[1], ga[i].shape[0])
        la = ga[i] - cv2.pyrUp(ga[i + 1], dstsize=sz); lb = gb[i] - cv2.pyrUp(gb[i + 1], dstsize=sz)
        out = cv2.pyrUp(out, dstsize=sz) + la * mm(gm[i]) + lb * (1 - mm(gm[i]))
    return out


def seam_prepass(J, view, seams, src, a, b, Rf, head, G, rs, om_f, calib, nf, B):
    """Проход 1 для Seam5: чтение всей минуты, полосы и поток у видимых швов; затем finish (S, сглаживание, линия стыка)."""
    t0 = time.perf_counter(); gain = Gain(calib)
    dec = [FF, "-v", "error", "-hwaccel", "qsv", "-c:v", "hevc_qsv", "-ss", f"{a:.3f}", "-t", f"{b - a + 0.2:.3f}", "-i", src, "-filter_threads", str(min(TH, 2)),
           "-filter_complex", "[0:0]select='not(mod(n\\,2))',hwdownload,format=nv12[x];[0:1]select='not(mod(n\\,2))',hwdownload,format=nv12[y];[x][y]vstack",
           "-fps_mode", "passthrough", "-pix_fmt", "nv12", "-f", "rawvideo", "-"]
    fb = 2 * N * N * 3 // 2; pr = subprocess.Popen(dec, stdout=subprocess.PIPE, bufsize=fb); i = 0
    try:
        while i < nf:
            raw = pr.stdout.read(fb)
            if len(raw) < fb: break
            fr = np.frombuffer(raw, np.uint8); Yp = fr[:2 * N * N].reshape(2 * N, N); UVp = fr[2 * N * N:].reshape(N, N // 2, 2)
            L = [(Yp[:N], UVp[:N // 2]), (Yp[N:], UVp[N // 2:])]; L = [L[STITCH["stream"][0]], L[STITCH["stream"][1]]]
            dc = G @ (Rf[i].T @ view_R(view, head[i])).astype(np.float32).T
            lon_g = np.degrees(np.arctan2(dc[..., 0], dc[..., 2])); lat_g = np.degrees(np.arcsin(np.clip(dc[..., 1], -1, 1)))
            gn = gain.update(L)
            for s in seams:
                near = np.abs(lon_g - s.c) < s.B + 1
                if near.any(): s.pre_frame(i, nf, L, gn, rs, om_f[i], float(lat_g[near].min()) - 3, float(lat_g[near].max()) + 3)
            i += 1
            if i % 300 == 0: log(f"seam5 проход 1: кадр {i}/{nf}, {(time.perf_counter() - t0) / i:.3f} с/кадр")
    finally:
        if pr.poll() is None: pr.kill()
    t1 = time.perf_counter()
    for s in seams: s.finish(FPS, os.path.join(J["out"], f"{J['_vname']}_seam5_c{int(s.c):+d}.npz"))
    return {"pass1_s": round(t1 - t0, 1), "between_s": round(time.perf_counter() - t1, 1), "frames": i}


class Gain:
    """Выравнивание объективов по кольцу у шва (обе стороны, ±3° от меридианов ±90°, широта -70..70): Y множителем, UV сдвигом, сглаживание по времени."""

    def __init__(self, calib, alpha=0.9):
        lon = np.radians(np.concatenate([np.linspace(-93, -87, 4), np.linspace(87, 93, 4)])); lat = np.radians(np.linspace(-70, 70, 140))
        Lo, La = np.meshgrid(lon, lat); d = np.stack([np.cos(La) * np.sin(Lo), np.sin(La), np.cos(La) * np.cos(Lo)], -1).astype(np.float32)
        (m0, m1), _ = MAPS(calib, STITCH, N, d)
        self.m = [[x.astype(np.float32) for x in m0], [x.astype(np.float32) for x in m1]]
        self.mu = [[((x - 0.5) / 2).astype(np.float32) for x in m0], [((x - 0.5) / 2).astype(np.float32) for x in m1]]
        self.alpha = alpha; self.s = None

    def update(self, L):
        y0 = cv2.remap(L[0][0], *self.m[0], cv2.INTER_LINEAR).astype(np.float32); y1 = cv2.remap(L[1][0], *self.m[1], cv2.INTER_LINEAR).astype(np.float32)
        u0 = cv2.remap(L[0][1], *self.mu[0], cv2.INTER_LINEAR).astype(np.float32); u1 = cv2.remap(L[1][1], *self.mu[1], cv2.INTER_LINEAR).astype(np.float32)
        ok = (y0 > 8) & (y0 < 247) & (y1 > 8) & (y1 < 247)
        if ok.mean() < 0.2: g = (1.0, 0.0, 0.0)
        else: g = (float(y0[ok].mean() / max(y1[ok].mean(), 1)), float(u0[ok][:, 0].mean() - u1[ok][:, 0].mean()), float(u0[ok][:, 1].mean() - u1[ok][:, 1].mean()))
        self.s = g if self.s is None else tuple(self.alpha * o + (1 - self.alpha) * x for o, x in zip(self.s, g))
        r, du, dv = self.s; sq = math.sqrt(r)
        return (1 / sq, sq, np.array([-du / 2, -dv / 2], np.float32), np.array([du / 2, dv / 2], np.float32))


# ---------- шаг render ----------
def roi(sel, step, W, H, pad=1):
    """Прямоугольник кадра (кратный 2), покрывающий узлы сетки sel (с запасом pad узлов)."""
    rr = np.where(sel.any(1))[0]; cc = np.where(sel.any(0))[0]
    if len(rr) == 0: return None
    y0 = max(0, (rr[0] - pad) * step) // 2 * 2; y1 = min(H, (rr[-1] + 1 + pad) * step); x0 = max(0, (cc[0] - pad) * step) // 2 * 2; x1 = min(W, (cc[-1] + 1 + pad) * step)
    return slice(y0, y1 + (y1 - y0) % 2), slice(x0, x1 + (x1 - x0) % 2)


def reader(cmd, fb, q_, stats):
    pr = subprocess.Popen(cmd, stdout=subprocess.PIPE, bufsize=fb)
    if "procs" in stats: stats["procs"].append(pr)
    while True:
        t0 = time.perf_counter(); raw = pr.stdout.read(fb); stats["read"] += time.perf_counter() - t0
        if len(raw) < fb: break
        q_.put(raw)
    q_.put(None); pr.wait()


def writer(proc, q_, stats):
    while True:
        b = q_.get()
        if b is None: break
        t0 = time.perf_counter(); proc.stdin.write(b); stats["write"] += time.perf_counter() - t0
    proc.stdin.close()


def cmd_render(J, vname):
    procs = []
    try: return _render(J, vname, procs)
    finally:
        for p_ in procs:
            if p_.poll() is None: p_.kill()


def _render(J, vname, procs):
    T_all = time.perf_counter(); src = J["src"]; a, b = J["a"], J["b"]; view = J["views"][vname]; W, H = J.get("w", 1920), J.get("h", 1080)
    Sx = J.get("seam", {}); B, tsm = Sx.get("band_deg", 10.0), Sx.get("flow_smooth", 0.5)
    Z = np.load(os.path.join(J["out"], "plan.npz")); Rf, head = Z["R"], Z["head"]; nf = len(Rf)
    lim = int(os.environ.get("ENG_LIMIT", "0")) or nf
    P_ = J.get("stab", {}); rs = (P_.get("rs_sign", 0), P_.get("readout_ms", 9.18) / 1000); om_f = Z["gyr_f"].astype(np.float32)   # rs_sign: 1 строки сверху вниз, -1 снизу вверх, 0 без поправки
    s0 = int(os.environ.get("ENG_START", "0"))                            # проба куска: с кадра s0 (ориентация и гироскоп сдвигаются вместе с ним)
    if s0: Rf, head, om_f = Rf[s0:], head[s0:], om_f[s0:]; a = a + s0 / FPS; nf = len(Rf); lim = int(os.environ.get("ENG_LIMIT", "0")) or nf; log("кусок с кадра", s0)
    calib = ST.parse_calib(load_imu(src)[3])
    STITCH["fix"] = J.get("seam", {}).get("lens_fix")                   # v5: поправка модели объективов (None: как v1-v4)
    STITCH["geo"] = resolve_geo(J.get("seam", {}).get("geometry"), load_imu(src)[3])   # v7: полная калибровка из файла (_one_geo); None: как v1-v6
    if STITCH["geo"]: log("геометрия", STITCH["geo"])
    T = {"setup": 0.0, "wait_decode": 0.0, "maps": 0.0, "gain": 0.0, "lenses": 0.0, "seam": 0.0, "pack": 0.0, "wait_encode_queue": 0.0}
    t0 = time.perf_counter()
    xo, ysm = Sx.get("flow_x_only", True), Sx.get("flow_y_smooth_deg", 2.0)
    sk = dict(xonly=xo, ysm=ysm, mode=Sx.get("mode", "blend"), feather=Sx.get("feather_deg", 1.0), lam=Sx.get("cut_lam", 0.3), margin=Sx.get("cut_margin_deg", 2.0))
    if sk["mode"] == "cut5":                                              # v5: два прохода (Seam5)
        k5 = dict(core=Sx.get("core_deg", 4.0), tsig=Sx.get("t_sigma_s", 0.25), fb=Sx.get("flow_band_deg"), color=Sx.get("color_rows", False), lowmem=Sx.get("low_mem", False), split=Sx.get("split_a", 0.5), split_static=Sx.get("split_static_a"), robust=Sx.get("color_robust", False), near=Sx.get("near_px"), fbc=Sx.get("fb_check", False), near_path=Sx.get("near_path", False), mb=Sx.get("multiband", 0), near_mode=Sx.get("near_mode", "raw"))
        Bs = Sx.get("band_deg_by_seam", {})                                # v6: ширина полосы для каждого шва ({"-90": 10}: шов -90 в вид right не попадает)
        seams = [Seam5(calib, -90.0, Bs.get("-90", B), **k5, **sk), Seam5(calib, 90.0, Bs.get("+90", B), **k5, **sk)]
    else: seams = [Seam(calib, -90.0, B, **sk), Seam(calib, 90.0, B, **sk)]
    gain = Gain(calib)
    G = grid_rays(view, W, H)
    T["setup"] = time.perf_counter() - t0
    pre = None
    if sk["mode"] == "cut5":
        J["_vname"] = vname; t0 = time.perf_counter(); pre = seam_prepass(J, view, seams, src, a, b, Rf, head, G, rs, om_f, calib, min(nf, lim), B); T["seam5_prepass"] = time.perf_counter() - t0
        log("seam5 проход 1", pre)
    fb = 2 * N * N * 3 // 2
    dec = [FF, "-v", "error", "-hwaccel", "qsv", "-c:v", "hevc_qsv", "-ss", f"{a:.3f}", "-t", f"{b - a + 0.2:.3f}", "-i", src, "-filter_threads", str(min(TH, 2)),
           "-filter_complex", "[0:0]select='not(mod(n\\,2))',hwdownload,format=nv12[x];[0:1]select='not(mod(n\\,2))',hwdownload,format=nv12[y];[x][y]vstack",
           "-fps_mode", "passthrough", "-pix_fmt", "nv12", "-f", "rawvideo", "-"]
    out = os.path.join(J["out"], f"{vname}_ours.mp4")
    enc = subprocess.Popen([FF, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "nv12", "-s", f"{W}x{H}", "-r", "30000/1001", "-i", "-",
                            "-ss", f"{first_frame_time(a):.4f}", "-t", f"{lim / FPS:.3f}", "-i", src, "-map", "0:v", "-map", "1:a",
                            "-c:v", "h264_qsv", "-global_quality", str(J.get("enc_q", 21)), "-look_ahead", "0", "-c:a", "aac", "-b:a", "192k", "-shortest", out], stdin=subprocess.PIPE)
    st = {"read": 0.0, "write": 0.0, "procs": procs}; qi, qo = queue.Queue(3), queue.Queue(3); procs.append(enc)
    th_r = threading.Thread(target=reader, args=(dec, fb, qi, st), daemon=True); th_r.start()
    th_w = threading.Thread(target=writer, args=(enc, qo, st), daemon=True); th_w.start()
    i = 0; T_loop = time.perf_counter(); seam_vis = 0
    while i < min(nf, lim):
        t0 = time.perf_counter(); raw = qi.get(); T["wait_decode"] += time.perf_counter() - t0
        if raw is None: break
        fr = np.frombuffer(raw, np.uint8); Yp = fr[:2 * N * N].reshape(2 * N, N); UVp = fr[2 * N * N:].reshape(N, N // 2, 2)
        L = [(Yp[:N], UVp[:N // 2]), (Yp[N:], UVp[N // 2:])]               # объективы друг под другом: каждая плоскость сплошная, OpenCV не копирует
        L = [L[STITCH["stream"][0]], L[STITCH["stream"][1]]]
        t0 = time.perf_counter()
        Rcv = (Rf[i].T @ view_R(view, head[i])).astype(np.float32)        # камера <- вид
        dc = G @ Rcv.T
        if rs[0]: ((g0, g1), w0g), (g0, g1) = rs_maps(calib, dc, om_f[i], rs)
        else: (g0, g1), w0g = MAPS(calib, STITCH, N, dc)
        lon_g = np.degrees(np.arctan2(dc[..., 0], dc[..., 2])); lat_g = np.degrees(np.arcsin(np.clip(dc[..., 1], -1, 1)))
        up = lambda m_, s_: cv2.resize(m_.astype(np.float32), s_, interpolation=cv2.INTER_LINEAR)
        mY = [(up(g0[0], (W, H)), up(g0[1], (W, H))), (up(g1[0], (W, H)), up(g1[1], (W, H)))]
        mU = [(up((g0[0] - 0.5) / 2, (W // 2, H // 2)), up((g0[1] - 0.5) / 2, (W // 2, H // 2))), (up((g1[0] - 0.5) / 2, (W // 2, H // 2)), up((g1[1] - 0.5) / 2, (W // 2, H // 2)))]
        wY = up(w0g, (W, H)); wU = up(w0g, (W // 2, H // 2))[..., None]
        T["maps"] += time.perf_counter() - t0; t0 = time.perf_counter()
        gn = gain.update(L); T["gain"] += time.perf_counter() - t0; t0 = time.perf_counter()
        Y = np.zeros((H, W), np.float32); UV = np.zeros((H // 2, W // 2, 2), np.float32)
        for li, (sel, wfun) in enumerate(((w0g > 0, lambda x: x), (w0g < 1, lambda x: 1 - x))):
            box = roi(sel, 8, W, H)
            if box is None: continue
            y_, x_ = box; yu, xu = slice(y_.start // 2, y_.stop // 2), slice(x_.start // 2, x_.stop // 2)
            yl = cv2.remap(L[li][0], mY[li][0][y_, x_], mY[li][1][y_, x_], cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
            Y[y_, x_] += cv2.multiply(yl, wfun(wY[y_, x_]) * gn[li], dtype=cv2.CV_32F)
            ul = cv2.remap(L[li][1], mU[li][0][yu, xu], mU[li][1][yu, xu], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float32) + gn[2 + li]
            UV[yu, xu] += ul * wfun(wU[yu, xu])
        T["lenses"] += time.perf_counter() - t0; t0 = time.perf_counter()
        lonY = latY = None
        for s in seams:
            near = np.abs(lon_g - s.c) < s.B + 1
            if not near.any(): s.F = None; s.path = None; continue
            seam_vis += 1; s.k = i                                         # номер кадра нужен Seam5 (данные прохода 1)
            r0, by, buv = s.band(L, gn, tsm, float(lat_g[near].min()) - 3, float(lat_g[near].max()) + 3, rs, om_f[i])
            if lonY is None: lonY, latY = up(lon_g, (W, H)), up(lat_g, (W, H)); lonU, latU = up(lon_g, (W // 2, H // 2)), up(lat_g, (W // 2, H // 2))
            y_, x_ = roi(near, 8, W, H, pad=2); yu, xu = slice(y_.start // 2, y_.stop // 2), slice(x_.start // 2, x_.stop // 2)
            u, v, m = s.view_maps(lonY[y_, x_], latY[y_, x_], "y", r0)
            Y[y_, x_] = np.where(m, cv2.remap(by, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), Y[y_, x_])
            u, v, m = s.view_maps(lonU[yu, xu], latU[yu, xu], "uv", r0)
            UV[yu, xu] = np.where(m[..., None], cv2.remap(buv, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), UV[yu, xu])
        T["seam"] += time.perf_counter() - t0; t0 = time.perf_counter()
        outb = np.concatenate([np.clip(Y, 0, 255).astype(np.uint8).ravel(), np.clip(UV, 0, 255).astype(np.uint8).ravel()]).tobytes()
        T["pack"] += time.perf_counter() - t0; t0 = time.perf_counter()
        qo.put(outb); T["wait_encode_queue"] += time.perf_counter() - t0
        i += 1
        if i % 60 == 0: log(f"{vname} кадр {i}/{nf}, {(time.perf_counter() - T_loop) / i:.3f} с/кадр")
    qo.put(None); th_w.join(); enc.wait()
    for p_ in procs[1:]:
        if p_.poll() is None: p_.kill()                                   # чтение могло прочитать на кадр-другой больше
    T_total = time.perf_counter() - T_all
    R = {"view": view, "frames": i, "video_s": round(i / FPS, 2), "total_s": round(T_total, 1), "s_per_frame": round(T_total / max(i, 1), 3),
         "stages_s": {k: round(v, 1) for k, v in T.items()}, "decoder_pipe_read_s": round(st["read"], 1), "encoder_pipe_write_s": round(st["write"], 1),
         "seam_band_frames": seam_vis, "seam5": pre, "threads": TH, "rs": list(rs), "out": out}
    json.dump(R, open(os.path.join(J["out"], f"{vname}_ours_time.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); log("render", R)


# ---------- совмещение с выгрузкой Studio ----------
def eq_unit(W, H, u, v):
    lon = (u + 0.5) / W * 2 * np.pi - np.pi; lat = np.pi / 2 - (v + 0.5) / H * np.pi
    return np.stack([np.cos(lat) * np.sin(lon), np.sin(lat), np.cos(lat) * np.cos(lon)], -1)


def kabsch(A, Bv):
    """R, при котором Bv ≈ R A (строки единичные векторы)."""
    U, S_, Vt = np.linalg.svd(Bv.T @ A); D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]); return U @ D @ Vt


def ransac_rot(A, Bv, thr_deg=0.7, it=400, rng=np.random.default_rng(0)):
    best, bi = None, None; c = math.cos(math.radians(thr_deg))
    for _ in range(it):
        s = rng.choice(len(A), 3, replace=False); R = kabsch(A[s], Bv[s]); inl = np.sum((A @ R.T) * Bv, 1) > c
        if bi is None or inl.sum() > bi.sum(): best, bi = R, inl
    return kabsch(A[bi], Bv[bi]), bi


def cmd_align(J):
    """Поворот world <- export: в K моментах наша развертка в осях камеры (склейка по калибровке) против кадра выгрузки, SIFT, RANSAC."""
    src = J["src"]; S = J["studio"]; a, b = J["a"], J["b"]; Z = np.load(os.path.join(J["out"], "plan.npz")); Rf, tf = Z["R"], Z["tf"]
    calib = ST.parse_calib(load_imu(src)[3]); EW, EH = 1536, 768
    d = eq_unit(EW, EH, *np.meshgrid(np.arange(EW, dtype=np.float32), np.arange(EH, dtype=np.float32))).astype(np.float32)
    sift = cv2.SIFT_create(4000); bf = cv2.BFMatcher(); Qs = []; rep = []
    K = J.get("align_k", 10); rate = np.linalg.norm(Z["gyr_f"], axis=1); edges = np.linspace(15, len(tf) - 15, K + 1).astype(int)
    picks = [int(e0 + np.argmin(rate[e0:e1])) for e0, e1 in zip(edges[:-1], edges[1:])]   # в каждом окне самый спокойный кадр: меньше ошибка от разницы времени кадров
    for k, idx in enumerate(picks):
        tt = (frame_index(a) + 2 * idx) / FPS_SRC                         # время по меткам контейнера (по ним сдвиг выгрузки по звуку)
        raw = subprocess.run([FF, "-v", "error", "-ss", f"{tt - 0.001:.4f}", "-i", src, "-filter_complex", "[0:0][0:1]hstack", "-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "bgr24", "-"], capture_output=True).stdout
        both = np.frombuffer(raw, np.uint8).reshape(N, 2 * N, 3); imgs = [both[:, :N], both[:, N:]]
        ours = ST.render(imgs, calib, STITCH, d)
        te = tt - S["t0"]
        raw = subprocess.run([FF, "-v", "error", "-ss", f"{te:.4f}", "-i", S["file"], "-frames:v", "1", "-vf", f"scale={EW}:{EH}", "-f", "rawvideo", "-pix_fmt", "bgr24", "-"], capture_output=True).stdout
        ex = np.frombuffer(raw, np.uint8).reshape(EH, EW, 3)
        band = lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        k1, d1 = sift.detectAndCompute(band(ours), None); k2, d2 = sift.detectAndCompute(band(ex), None)
        mm = [m for m, n_ in bf.knnMatch(d1, d2, k=2) if m.distance < 0.75 * n_.distance]
        if len(mm) < 20: rep.append({"t": round(float(tt), 2), "matches": len(mm)}); continue
        A = eq_unit(EW, EH, np.array([k1[m.queryIdx].pt[0] for m in mm]), np.array([k1[m.queryIdx].pt[1] for m in mm]))
        Bv = eq_unit(EW, EH, np.array([k2[m.trainIdx].pt[0] for m in mm]), np.array([k2[m.trainIdx].pt[1] for m in mm]))
        Mr, inl = ransac_rot(A, Bv)                                      # export <- camera
        Qk = Rf[idx] @ Mr.T                                              # world <- export
        upx = Qk @ np.array([0, 1.0, 0]); fz = Qk @ np.array([0, 0, 1.0])
        Qs.append(Qk); rep.append({"t": round(float(tt), 2), "idx": int(idx), "matches": len(mm), "inliers": int(inl.sum()),
                                   "yaw_deg": round(float(np.degrees(np.arctan2(fz[0], fz[2]))), 2), "tilt_deg": round(float(np.degrees(np.arccos(np.clip(upx[1], -1, 1)))), 2),
                                   "tilt_x_deg": round(float(np.degrees(np.arcsin(upx[0]))), 2), "tilt_z_deg": round(float(np.degrees(np.arcsin(upx[2]))), 2)})
        if k == 0: cv2.imwrite(os.path.join(J["out"], "align_pair.jpg"), np.vstack([ours, ex])[::2, ::2])
        log("align", rep[-1])
    U, _, Vt = np.linalg.svd(sum(Qs)); Qm = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    # курс выгрузки Studio ходит относительно нашего (16.12: от 3° до 31° за минуту): вид Studio берем с курсом по замерам во времени,
    # а наклон выгрузки постоянным (средним), чтобы ее собственный горизонт остался как есть
    yaws = np.unwrap(np.radians([r["yaw_deg"] for r in rep if "yaw_deg" in r])); idxs = [r["idx"] for r in rep if "yaw_deg" in r]
    Ts = [view_rot(-math.degrees(y), 0) @ q for y, q in zip(yaws, Qs)]
    U, _, Vt = np.linalg.svd(sum(Ts)); T0 = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    spread = [float(np.degrees(np.arccos(np.clip((np.trace(Qm.T @ q) - 1) / 2, -1, 1)))) for q in Qs]
    tilt = float(np.degrees(np.arccos(np.clip((Qm @ np.array([0, 1.0, 0]))[1], -1, 1))))
    R = {"Q_world_from_export": Qm.tolist(), "T0_tilt": T0.tolist(), "yaw_idx": idxs, "yaw_rad": [float(y) for y in yaws], "samples": rep, "spread_deg": [round(x, 2) for x in spread],
         "export_up_vs_our_up_deg": round(tilt, 2), "note": "spread: насколько каждый замер отличается от среднего (оси Studio против наших во времени)"}
    json.dump(R, open(os.path.join(J["out"], "align.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); log("align", {k: R[k] for k in ("spread_deg", "export_up_vs_our_up_deg")})


def cmd_studio(J, vname):
    """Тот же вид из выгрузки Studio: тот же курс и наклон в мировых осях, оси выгрузки по align.json."""
    S = J["studio"]; a, b = J["a"], J["b"]; view = J["views"][vname]; W, H = J.get("w", 1920), J.get("h", 1080)
    Z = np.load(os.path.join(J["out"], "plan.npz")); head, tf = Z["head"], Z["tf"]
    AJ = json.load(open(os.path.join(J["out"], "align.json"), encoding="utf-8")); T0 = np.array(AJ["T0_tilt"])
    EW, EH = 3840, 1920; fb = EW * EH * 3 // 2; G = grid_rays(view, W, H)
    te0 = frame_index(a) / FPS_SRC - S["t0"]; nf = len(tf); lim = int(os.environ.get("ENG_LIMIT", "0")) or nf
    dec = [FF, "-v", "error", "-hwaccel", "qsv", "-c:v", "h264_qsv", "-ss", f"{te0:.4f}", "-t", f"{nf / FPS + 0.2:.3f}", "-i", S["file"],
           "-vf", "hwdownload,format=nv12", "-fps_mode", "passthrough", "-pix_fmt", "nv12", "-f", "rawvideo", "-"]
    out = os.path.join(J["out"], f"{vname}_studio.mp4")
    enc = subprocess.Popen([FF, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "nv12", "-s", f"{W}x{H}", "-r", "30000/1001", "-i", "-",
                            "-ss", f"{te0:.4f}", "-t", f"{lim / FPS:.3f}", "-i", S["file"], "-map", "0:v", "-map", "1:a",
                            "-c:v", "h264_qsv", "-global_quality", "21", "-look_ahead", "0", "-c:a", "aac", "-b:a", "192k", "-shortest", out], stdin=subprocess.PIPE)
    st = {"read": 0.0, "write": 0.0}; qi, qo = queue.Queue(3), queue.Queue(3)
    threading.Thread(target=reader, args=(dec, fb, qi, st), daemon=True).start(); th_w = threading.Thread(target=writer, args=(enc, qo, st), daemon=True); th_w.start()
    i = 0; t_s = time.perf_counter()
    while i < min(nf, lim):
        raw = qi.get()
        if raw is None: break
        fr = np.frombuffer(raw, np.uint8); Yp = fr[:EW * EH].reshape(EH, EW); UVp = fr[EW * EH:].reshape(EH // 2, EW // 2, 2)
        Qm = view_rot(math.degrees(float(np.interp(i, AJ["yaw_idx"], AJ["yaw_rad"]))), 0) @ T0
        de = G @ (Qm.T @ view_R(view, head[i])).astype(np.float32).T      # лучи в осях выгрузки
        lon = np.arctan2(de[..., 0], de[..., 2]); lat = np.arcsin(np.clip(de[..., 1], -1, 1))
        u = (lon / (2 * np.pi) + 0.5) * EW - 0.5; v = (0.5 - lat / np.pi) * EH - 0.5
        u = np.unwrap(u * 2 * np.pi / EW, axis=1) * EW / (2 * np.pi); u = u - np.round((u[:, :1] - u[:1, :1]) / EW) * EW
        up = lambda m_, s_: cv2.resize(m_.astype(np.float32), s_, interpolation=cv2.INTER_LINEAR)
        mu, mv = up(u, (W, H)) % EW, up(v, (W, H))
        Y = cv2.remap(Yp, mu, mv, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
        cu, cv_ = (up(u, (W // 2, H // 2)) - 0.5) / 2 % (EW // 2), (up(v, (W // 2, H // 2)) - 0.5) / 2
        UV = cv2.remap(UVp, cu.astype(np.float32), cv_.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        qo.put(np.concatenate([Y.ravel(), UV.ravel()]).tobytes()); i += 1
        if i % 300 == 0: log(f"studio {vname} {i}/{nf}, {(time.perf_counter() - t_s) / i:.3f} с/кадр")
    qo.put(None); th_w.join(); enc.wait(); log("studio готово", out, i)


def main():
    step, jp = sys.argv[1], sys.argv[2]; J = json.load(open(jp, encoding="utf-8")); os.makedirs(J["out"], exist_ok=True)
    views = sys.argv[3].split(",") if len(sys.argv) > 3 else list(J["views"])
    if step == "lag": cmd_lag(J)
    elif step == "plan": cmd_plan(J)
    elif step == "render":
        for v in views: cmd_render(J, v)
    elif step == "align": cmd_align(J)
    elif step == "studio":
        for v in views: cmd_studio(J, v)
    elif step == "all":
        t0 = time.perf_counter(); cmd_lag(J); t1 = time.perf_counter(); cmd_plan(J); t2 = time.perf_counter()
        for v in views[:1]: cmd_render(J, v)
        t3 = time.perf_counter()
        R = {"lag_s": round(t1 - t0, 1), "plan_s": round(t2 - t1, 1), "render_s": round(t3 - t2, 1), "total_s": round(t3 - t0, 1), "view": views[0], "threads": TH}
        json.dump(R, open(os.path.join(J["out"], "all_time.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); log("all", R)
    else: raise SystemExit("шаг? " + step)


if __name__ == "__main__":
    import traceback
    try: main(); code = 0
    except BaseException: traceback.print_exc(); code = 1
    sys.stdout.flush(); sys.stderr.flush(); os._exit(code)                 # 21.12: после ошибки процесс висел и ел процессор, выходим жестко
