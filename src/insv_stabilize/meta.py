"""Служебные данные из файлов Insta360 (.insv, .insp, .lrv): блок в конце файла с записями телеметрии.

Формат блока описан по открытому парсеру telemetry-parser (https://github.com/AdrianEddy/telemetry-parser, src/insta360,
лицензия MIT OR Apache-2.0); код парсера не копировался, здесь своя реализация на Python по описанию формата.
В конце файла 72 байта: 32 байта, u32 размер блока, u32 версия, строка 8db42d694ccc418790edff439fe026bf; записи идут
от конца к началу, у каждой 6 байт описания после данных: u8 формат, u8 id, u32 размер (little-endian). У X5 в начале
(от конца) стоит оглавление, запись id 0: по 10 байт на запись (u8 id, u8 формат, u32 размер, u32 смещение от начала блока).

Запуск: python -m insv_stabilize.meta <out_dir> <файлы...>  (или insv-stabilize meta <файл> --dump <out_dir>)
Пишет <out_dir>/<имя файла>/summary.json (все записи, разобранные поля описания съемки, сводка по каждому ряду) и ряды:
gyro.csv (t, ускорение xyz в g, угловая скорость xyz в рад/с), exposure.csv, gps.csv, temperature.csv, aaa.csv, timestamps.csv;
неизвестные записи сохраняются как есть в raw_<id>.bin.
"""
import csv, json, math, os, struct, sys

MAGIC = b"8db42d694ccc418790edff439fe026bf"
NAMES = {0: "Offsets", 1: "Metadata", 2: "Thumbnail", 3: "Gyro", 4: "Exposure", 5: "ThumbnailExt", 6: "TimelapseTimestamp", 7: "Gps",
         8: "StarNum", 9: "AAAData", 10: "Anchors", 11: "AAASimulation", 12: "ExposureTimeVin1", 13: "Magnetic", 14: "Euler", 15: "SecGyro",
         16: "Speed", 17: "TBox", 18: "Editor", 24: "TimelapseQuat", 25: "Quaternion", 51: "OnlineQuaternion", 52: "SubStreamExposure",
         53: "SensorTemperature", 54: "SubStreamExposureTimeVin1", 128: "TimeMap"}


def records(path):
    """[(id, format, data)] из блока в конце файла; версия блока."""
    size_f = os.path.getsize(path)
    with open(path, "rb") as f:
        f.seek(-72, 2); foot = f.read(72)
        if foot[40:] != MAGIC: return None, []
        size, ver = struct.unpack_from("<II", foot, 32)
        if not 72 <= size <= size_f: return ver, []
        f.seek(size_f - size); blob = f.read(size)
    out, off = [], 72
    fmt, rid, rsz = struct.unpack_from("<BBI", blob, size - off - 6)
    if rid == 0 and off + 6 + rsz <= size:                         # оглавление: записи по 10 байт (u8 id, u8 формат, u32 размер, u32 смещение от начала блока)
        table = blob[size - off - 6 - rsz:size - off - 6]
        for k in range(0, len(table) - 9, 10):
            i2, f2, s2, o2 = struct.unpack_from("<BBII", table, k)
            if i2 and o2 + s2 <= size: out.append((i2, f2, blob[o2:o2 + s2]))
        return ver, out
    while off + 6 <= size and len(out) < 256:
        fmt, rid, rsz = struct.unpack_from("<BBI", blob, size - off - 6)
        if off + 6 + rsz > size: break
        out.append((rid, fmt, blob[size - off - 6 - rsz:size - off - 6]))
        off += 6 + rsz
    return ver, out


def pb(buf, depth=0):
    """Разбор protobuf без схемы: [(номер поля, тип, значение)]; вложенные сообщения разбираются, если похожи на protobuf."""
    out, i = [], 0
    def varint(j):
        r = s = 0
        while True:
            b = buf[j]; r |= (b & 0x7F) << s; j += 1; s += 7
            if b < 0x80: return r, j
    try:
        while i < len(buf):
            key, i = varint(i); fn, wt = key >> 3, key & 7
            if fn == 0: raise ValueError
            if wt == 0: v, i = varint(i); out.append((fn, "int", v))
            elif wt == 1: out.append((fn, "f64", struct.unpack_from("<d", buf, i)[0])); i += 8
            elif wt == 5: out.append((fn, "f32", struct.unpack_from("<f", buf, i)[0])); i += 4
            elif wt == 2:
                n, i = varint(i); b = buf[i:i + n]; i += n
                if i > len(buf): raise ValueError
                txt = None
                try:
                    t = b.decode("utf-8")
                    if all(c.isprintable() or c in "\r\n\t" for c in t): txt = t
                except UnicodeDecodeError: pass
                sub = pb(b, depth + 1) if txt is None and depth < 3 and n > 1 else None
                if txt is not None and len(b) > 0: out.append((fn, "str", txt))
                elif sub: out.append((fn, "msg", sub))
                else: out.append((fn, "bytes", f"{n} байт"))
            else: raise ValueError
    except (ValueError, IndexError, struct.error):
        return None if depth else out
    return out


def per(data, n):
    return [data[k:k + n] for k in range(0, len(data) - n + 1, n)]


def gyro(data, acc_range=16, gyro_range=2000):
    """Акселерометр и гироскоп: 56 байт (u64 мкс + 6 f64: ускорение g, угловая скорость рад/с) или 20 байт (u64 мкс + 6 u16 сырых:
    сначала ускорение, потом угловая скорость; диапазоны из описания съемки, поле 65: у X5 ±32 g и ±2000 °/с). Проверено:
    медиана |ускорения| у X5 1,03 g в видео и 1,00 g на фото только при таком порядке."""
    for n in (56, 20):
        if len(data) % n: continue
        rows = []
        for s in per(data, n):
            t = struct.unpack_from("<Q", s)[0] / 1e6
            if n == 56: ax, ay, az, gx, gy, gz = struct.unpack_from("<6d", s, 8)
            else:
                r = [v - 32768 for v in struct.unpack_from("<6H", s, 8)]
                ax, ay, az = [v / (32768 / acc_range) for v in r[:3]]; gx, gy, gz = [math.radians(v / (32768 / gyro_range)) for v in r[3:]]
            rows.append([t, ax, ay, az, gx, gy, gz])
        try: g = [math.hypot(r[1], r[2], r[3]) for r in rows]
        except (OverflowError, ValueError): continue
        g = [x for x in g if math.isfinite(x)]
        if len(g) > len(rows) * 0.9 and 0.5 < sorted(g)[len(g) // 2] < 1.5: return n, rows   # медиана |ускорения| около 1 g: формат угадан
    return None, []


def exposure(data):
    for n in (16, 18):
        if len(data) % n: continue
        rows = []
        for s in per(data, n):
            t = struct.unpack_from("<Q", s)[0]; e = struct.unpack_from("<d", s, 8)[0]
            rows.append([t / 1e6, e] + ([struct.unpack_from("<H", s, 16)[0]] if n == 18 else []))   # время в мкс, как у гироскопа
        if rows and all(b[0] >= a[0] for a, b in zip(rows, rows[1:])) and all(0 < r[1] < 2 for r in rows if math.isfinite(r[1])):
            return n, rows
    return None, []


def gps(data):
    rows = []
    for s in per(data, 53):
        ts, ms = struct.unpack_from("<QH", s); fix = chr(s[10]); lat = struct.unpack_from("<d", s, 11)[0]; ns = chr(s[19])
        lon = struct.unpack_from("<d", s, 20)[0]; ew = chr(s[28]); spd, trk, alt = struct.unpack_from("<3d", s, 29)
        rows.append([ts + ms / 1000, fix, -lat if ns == "S" else lat, -lon if ew == "W" else lon, spd, trk, alt])
    return rows


def stats(rows, cols):
    if not rows: return {}
    t = [r[0] for r in rows]; d = {"n": len(rows), "t0": t[0], "t1": t[-1]}
    if len(t) > 1 and t[-1] > t[0]: d["hz"] = round((len(t) - 1) / (t[-1] - t[0]), 2)
    for k, c in enumerate(cols, 1):
        v = [r[k] for r in rows if isinstance(r[k], (int, float)) and math.isfinite(r[k])]
        if v: d[c] = [round(min(v), 4), round(sorted(v)[len(v) // 2], 4), round(max(v), 4)]
    return d


def wcsv(p, head, rows):
    with open(p, "w", newline="") as f:
        w = csv.writer(f); w.writerow(head); w.writerows(rows)


def main():
    out = sys.argv[1]
    for path in sys.argv[2:]:
        name = os.path.basename(path); od = os.path.join(out, name); os.makedirs(od, exist_ok=True)
        ver, recs = records(path)
        S = {"file": name, "size": os.path.getsize(path), "trailer_version": ver, "records": [], "series": {}}
        md = next((pb(d) for i, f, d in recs if i == 1), None) or []
        rng = next((v for fn, t, v in md if fn == 65 and t == "msg"), [])
        ar = next((v for fn, t, v in rng if fn == 1), 16); gr = next((v for fn, t, v in rng if fn == 2), 2000)
        for rid, fmt, data in recs:
            nm = NAMES.get(rid, f"id{rid}"); r = {"id": rid, "name": nm, "format": fmt, "bytes": len(data)}
            if rid == 1: r["fields"] = pb(data)
            elif rid == 3:
                n, rows = gyro(data, ar, gr); r["sample_bytes"] = n; r["ranges"] = {"acc_g": ar, "gyro_dps": gr}
                if rows: wcsv(os.path.join(od, "gyro.csv"), ["t_s", "acc_x_g", "acc_y_g", "acc_z_g", "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s"], rows)
                S["series"]["gyro"] = stats(rows, ["acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z"])
            elif rid in (4, 12):
                n, rows = exposure(data); r["sample_bytes"] = n
                if rows: wcsv(os.path.join(od, f"exposure_{rid}.csv"), ["t_s", "shutter_s", "af"][:len(rows[0])], rows)
                S["series"][f"exposure_{rid}"] = stats(rows, ["shutter_s"])
            elif rid == 7:
                rows = gps(data); wcsv(os.path.join(od, "gps.csv"), ["unix_s", "fix", "lat", "lon", "speed_ms", "track", "alt_m"], rows)
                S["series"]["gps"] = stats(rows, ["fix", "lat", "lon", "speed", "track", "alt"]); S["series"]["gps"]["fix_A"] = sum(1 for x in rows if x[1] == "A")
            elif rid == 53:
                rows = [[struct.unpack_from("<Q", s)[0] / 1e6, struct.unpack_from("<f", s, 8)[0] / 1000] for s in per(data, 12)]
                wcsv(os.path.join(od, "temperature.csv"), ["t_s", "temp_c"], rows); S["series"]["temperature"] = stats(rows, ["temp_c"])
            elif rid == 9:
                rows = [[struct.unpack_from("<I", s)[0] / 1e3] + list(struct.unpack_from("<ffI", s, 4)) for s in per(data, 48)]   # время в мс
                wcsv(os.path.join(od, "aaa.csv"), ["t", "ev_target", "exp_time", "data_stat"], rows); S["series"]["aaa"] = stats(rows, ["ev_target", "exp_time"])
            elif rid == 6:
                rows = [[struct.unpack_from("<Q", s)[0] / 1e6] for s in per(data, 8)]
                wcsv(os.path.join(od, "timestamps.csv"), ["t_s"], rows); S["series"]["timestamps"] = stats(rows, [])
            elif rid in (2, 5):
                open(os.path.join(od, f"thumb_{rid}.h264"), "wb").write(data)
            elif rid != 0:
                open(os.path.join(od, f"raw_{rid}.bin"), "wb").write(data)
            S["records"].append(r)
        json.dump(S, open(os.path.join(od, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
        print(name, "trailer", ver, "records", [(r["name"], r["bytes"]) for r in S["records"]], flush=True)


if __name__ == "__main__":
    main()
