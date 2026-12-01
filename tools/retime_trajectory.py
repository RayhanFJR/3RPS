#!/usr/bin/env python3
"""
Retime trajektori agar kecepatan setpoint tiap joint <= batas motor.

Hanya segmen yang terlalu cepat yang diperlambat (retiming tidak seragam),
bentuk lintasan tetap sama. Output = folder baru dengan format file identik
(pos*.txt N+2 baris, velo/fc/grafik N baris) yang bisa langsung dibaca
TrajectoryManager.

Contoh:
    python tools/retime_trajectory.py data/data_1 data/data_1_retimed --vmax 4.0

Setelah itu sesuaikan JUMLAH_TITIK_T1 / GRAFIK_END_INDEX_T1 / GAIT_END_INDEX_T1
di include/Config.h dengan N yang dicetak script, dan ganti isi folder data_1
(TrajectoryManager membaca path "data/data_1/" secara hardcode).
"""
import argparse
import bisect
import os


def read_col(path):
    with open(path) as f:
        return [float(x) for x in f.read().split()]


def read_grafik(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                a, b = line.split(",")[:2]
                rows.append((float(a), float(b)))
    return rows


def interp(xs, ys, x):
    """Interpolasi linear ys(xs) di x (xs naik monoton), clamp di ujung."""
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = bisect.bisect_right(xs, x) - 1
    x0, x1 = xs[i], xs[i + 1]
    t = (x - x0) / (x1 - x0) if x1 > x0 else 0.0
    return ys[i] + t * (ys[i + 1] - ys[i])


def fmt(v):
    s = f"{v:.2f}"
    return "0" if s in ("0.00", "-0.00") else s.rstrip("0").rstrip(".")


def write_col(path, vals):
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(fmt(v) for v in vals) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src", help="folder trajektori asli (mis. data/data_1)")
    ap.add_argument("dst", help="folder output (akan dibuat)")
    ap.add_argument("--vmax", type=float, default=4.0,
                    help="batas kecepatan setpoint mm/s (default 4.0; motor max ~5)")
    ap.add_argument("--dt", type=float, default=0.1,
                    help="periode kirim titik detik (JEDA_KONTROLER_MS, default 0.1)")
    args = ap.parse_args()

    if os.path.abspath(args.src) == os.path.abspath(args.dst):
        ap.error("dst tidak boleh sama dengan src")

    pos = [read_col(os.path.join(args.src, f"pos{j}.txt")) for j in (1, 2, 3)]
    velo = [read_col(os.path.join(args.src, f"velo{j}.txt")) for j in (1, 2, 3)]
    fc = [read_col(os.path.join(args.src, f"fc{j}.txt")) for j in (1, 2, 3)]
    grafik = read_grafik(os.path.join(args.src, "grafik.txt"))

    n_pos = len(pos[0])
    n = len(fc[0])
    assert all(len(p) == n_pos for p in pos), "panjang pos1-3 berbeda"
    assert all(len(c) == n for c in fc + velo) and len(grafik) == n, "panjang velo/fc/grafik berbeda"
    assert n_pos in (n, n + 2), f"pos harus N atau N+2 baris (pos={n_pos}, N={n})"

    # --- Waktu baru tiap sampel asli: segmen diperlambat kalau melebihi vmax ---
    tau = [0.0]
    for i in range(1, n_pos):
        dmax = max(abs(p[i] - p[i - 1]) for p in pos)
        tau.append(tau[-1] + max(args.dt, dmax / args.vmax))
    idx = list(range(n_pos))  # indeks asli (pecahan) sebagai fungsi waktu baru

    # --- Resample posisi pada grid waktu seragam dt ---
    t_end = tau[-1]
    m_pos = int(round(t_end / args.dt)) + 1
    t_new = [k * args.dt for k in range(m_pos)]
    t_new[-1] = min(t_new[-1], t_end)
    new_pos = [[interp(tau, p, t) for t in t_new] for p in pos]

    # Struktur sama dengan aslinya: pos punya 2 sampel ekstra di akhir
    extra = n_pos - n
    n_new = m_pos - extra

    # --- velo: turunan posisi baru (mm/s), central difference ---
    def deriv(p):
        out = []
        for k in range(n_new):
            a, b = max(k - 1, 0), min(k + 1, m_pos - 1)
            out.append((p[b] - p[a]) / ((b - a) * args.dt))
        return out
    new_velo = [deriv(p) for p in new_pos]

    # --- fc & grafik: interpolasi berdasarkan indeks asli pecahan ---
    s_new = [interp(tau, idx, t) for t in t_new[:n_new]]
    src_i = list(range(n))
    new_fc = [[interp(src_i, c, s) for s in s_new] for c in fc]
    gx = [g[0] for g in grafik]
    gy = [g[1] for g in grafik]
    new_grafik = [(interp(src_i, gx, s), interp(src_i, gy, s)) for s in s_new]

    # --- Tulis output ---
    os.makedirs(args.dst, exist_ok=True)
    for j in range(3):
        write_col(os.path.join(args.dst, f"pos{j+1}.txt"), new_pos[j])
        write_col(os.path.join(args.dst, f"velo{j+1}.txt"), new_velo[j])
        write_col(os.path.join(args.dst, f"fc{j+1}.txt"), new_fc[j])
    with open(os.path.join(args.dst, "grafik.txt"), "w", newline="\n") as f:
        f.write("\n".join(f"{x:.1f},{y:.2f}" for x, y in new_grafik) + "\n")

    # --- Laporan ---
    def vmax_of(p):
        return max(abs(p[i] - p[i - 1]) / args.dt for i in range(1, len(p)))
    print(f"Sumber   : {args.src}  (N={n}, durasi {(n_pos - 1) * args.dt:.1f} s)")
    print(f"Output   : {args.dst}  (N={n_new}, durasi {(m_pos - 1) * args.dt:.1f} s)")
    print(f"Batas    : {args.vmax} mm/s")
    for j in range(3):
        print(f"  J{j+1}: v_max asli {vmax_of(pos[j]):5.2f} -> baru {vmax_of(new_pos[j]):5.2f} mm/s")
    print("\nUpdate include/Config.h:")
    print(f"  JUMLAH_TITIK_T1 = {n_new};  GRAFIK_END_INDEX_T1 = {n_new};  GAIT_END_INDEX_T1 = {n_new};")
    print(f"  (MAX_TITIK harus >= {n_new})")


if __name__ == "__main__":
    main()
