#!/usr/bin/env python3
"""analyze_experiment.py - bandingkan run FIFO vs optimal dari CSV metrics_logger (task #29).

Masukan: dua pasang CSV buatan metrics_logger untuk tiap run:
    <prefix>.csv            (satu baris per kunjungan meja)
    <prefix>_batches.csv    (satu baris per batch)

Pemakaian:
    # perbandingan dua mode
    python3 analyze_experiment.py \
        --fifo    ~/resto_metrics/fifo_seed42 \
        --optimal ~/resto_metrics/optimal_seed42

    # hanya satu run (mis. baseline FIFO)
    python3 analyze_experiment.py --fifo ~/resto_metrics/fifo_seed42

Opsi:
    --out DIR     folder keluaran (default: folder run FIFO)
    --name NAMA   awalan nama file keluaran (default: hasil)

Keluaran (di folder --out):
    <name>_per_batch.csv   perbandingan per batch
    <name>_summary.csv     ringkasan total dan rata-rata
    <name>_batches.png     grafik jarak dan durasi per batch
    <name>_summary.png     grafik total jarak, total durasi, rata-rata waktu tunggu

Metrik:
    jarak            total_distance per batch (m), termasuk perjalanan pulang ke dapur
    durasi           t_done - t_start per batch (detik, waktu simulasi)
    waktu tunggu     t_arrive - t_order per meja (detik); dirata-rata per batch
                     (hanya meja yang berhasil dicapai)

Skrip ini memeriksa kesahihan perbandingan dan memberi PERINGATAN bila:
  - isi batch kedua run berbeda (seed atau parameter beda),
  - ada meja yang dilewati,
  - urutan kunjungan optimal IDENTIK dengan FIFO di semua batch (mode optimal
    kemungkinan belum aktif, jadi selisihnya tidak bermakna).
"""

import argparse
import csv
import os
import sys

import matplotlib

matplotlib.use('Agg')  # tanpa jendela, aman di WSL / headless
import matplotlib.pyplot as plt  # noqa: E402


# ---------------------------------------------------------------------------
# Membaca data
# ---------------------------------------------------------------------------
def _read(path):
    if not os.path.isfile(path):
        sys.exit(f'File tidak ditemukan: {path}')
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def _f(x):
    """float dari sel CSV; kosong -> None."""
    x = (x or '').strip()
    return float(x) if x else None


def load_run(prefix, label):
    prefix = os.path.expanduser(prefix)
    batches_raw = _read(prefix + '_batches.csv')
    visits_raw = _read(prefix + '.csv')

    waits = {}  # batch -> [waktu tunggu per meja]
    for v in visits_raw:
        t_order, t_arrive = _f(v['t_order']), _f(v['t_arrive'])
        if t_order is not None and t_arrive is not None:
            waits.setdefault(int(v['batch']), []).append(t_arrive - t_order)

    batches = {}
    for b in batches_raw:
        bid = int(b['batch'])
        w = waits.get(bid, [])
        batches[bid] = {
            'route': b['route'],
            'tables': sorted(b['route'].split('-')),
            'n_skipped': int(b['n_skipped']),
            'duration': _f(b['duration']),
            'distance': _f(b['total_distance']),
            'avg_wait': sum(w) / len(w) if w else None,
            'mode': b['mode'],
        }
    if not batches:
        sys.exit(f'{prefix}_batches.csv tidak berisi batch.')
    return {'label': label, 'prefix': prefix, 'batches': batches}


# ---------------------------------------------------------------------------
# Hitung
# ---------------------------------------------------------------------------
def _mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else None


def _pct(base, new):
    """Penghematan (%) terhadap base; positif = new lebih kecil/lebih baik."""
    if base in (None, 0) or new is None:
        return None
    return (base - new) / base * 100.0


def totals(run, ids):
    b = run['batches']
    return {
        'jarak_total_m': sum(b[i]['distance'] for i in ids),
        'durasi_total_s': sum(b[i]['duration'] for i in ids),
        'waktu_tunggu_rata2_s': _mean([b[i]['avg_wait'] for i in ids]),
        'jarak_rata2_per_batch_m': _mean([b[i]['distance'] for i in ids]),
        'durasi_rata2_per_batch_s': _mean([b[i]['duration'] for i in ids]),
        'meja_dilewati': sum(b[i]['n_skipped'] for i in ids),
    }


def check(runs, ids):
    """Kembalikan daftar peringatan kesahihan."""
    warns = []
    for r in runs:
        skipped = sum(r['batches'][i]['n_skipped'] for i in ids)
        if skipped:
            warns.append(f'{r["label"]}: {skipped} meja dilewati (navigasi gagal); '
                         'angka jarak/durasi kurang adil untuk dibandingkan.')
    if len(runs) == 2:
        a, b = runs
        diff = [i for i in ids if a['batches'][i]['tables'] != b['batches'][i]['tables']]
        if diff:
            warns.append('Isi batch BERBEDA antara dua run pada batch '
                         f'{diff}. Pastikan seed dan parameter send_batches sama.')
        same_route = all(a['batches'][i]['route'] == b['batches'][i]['route'] for i in ids)
        if same_route:
            warns.append('Urutan kunjungan optimal IDENTIK dengan FIFO di semua batch. '
                         'Mode optimal kemungkinan belum aktif, jadi selisih di bawah '
                         'hanya derau simulasi dan TIDAK bermakna.')
    return warns


# ---------------------------------------------------------------------------
# Keluaran
# ---------------------------------------------------------------------------
def fmt(x, nd=2):
    if x is None:
        return '-'
    if isinstance(x, int):
        return str(x)
    return f'{x:.{nd}f}'


def write_per_batch(path, runs, ids):
    two = len(runs) == 2
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        if two:
            w.writerow(['batch', 'route_fifo', 'route_optimal',
                        'jarak_fifo_m', 'jarak_optimal_m', 'hemat_jarak_persen',
                        'durasi_fifo_s', 'durasi_optimal_s', 'hemat_durasi_persen',
                        'tunggu_fifo_s', 'tunggu_optimal_s'])
            a, b = runs
            for i in ids:
                x, y = a['batches'][i], b['batches'][i]
                w.writerow([i, x['route'], y['route'],
                            fmt(x['distance'], 3), fmt(y['distance'], 3),
                            fmt(_pct(x['distance'], y['distance']), 1),
                            fmt(x['duration']), fmt(y['duration']),
                            fmt(_pct(x['duration'], y['duration']), 1),
                            fmt(x['avg_wait']), fmt(y['avg_wait'])])
        else:
            r = runs[0]
            w.writerow(['batch', 'route', 'jarak_m', 'durasi_s', 'tunggu_rata2_s'])
            for i in ids:
                x = r['batches'][i]
                w.writerow([i, x['route'], fmt(x['distance'], 3),
                            fmt(x['duration']), fmt(x['avg_wait'])])


def write_summary(path, runs, ids):
    stats = [totals(r, ids) for r in runs]
    keys = list(stats[0].keys())
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        if len(runs) == 2:
            w.writerow(['metrik', 'fifo', 'optimal', 'hemat_persen'])
            for k in keys:
                a, b = stats[0][k], stats[1][k]
                w.writerow([k, fmt(a, 3), fmt(b, 3), fmt(_pct(a, b), 1)])
        else:
            w.writerow(['metrik', runs[0]['label'].lower()])
            for k in keys:
                w.writerow([k, fmt(stats[0][k], 3)])
    return stats, keys


def print_report(runs, ids, stats, keys, warns):
    print(f'\nBatch dianalisis: {len(ids)}  ({ids[0]}..{ids[-1]})')
    names = {
        'jarak_total_m': 'Jarak total (m)',
        'durasi_total_s': 'Durasi total (s)',
        'waktu_tunggu_rata2_s': 'Waktu tunggu rata-rata (s)',
        'jarak_rata2_per_batch_m': 'Jarak rata-rata / batch (m)',
        'durasi_rata2_per_batch_s': 'Durasi rata-rata / batch (s)',
        'meja_dilewati': 'Meja dilewati',
    }
    if len(runs) == 2:
        print(f'\n{"Metrik":<30}{"FIFO":>12}{"Optimal":>12}{"Hemat":>10}')
        for k in keys:
            a, b = stats[0][k], stats[1][k]
            p = _pct(a, b)
            print(f'{names[k]:<30}{fmt(a):>12}{fmt(b):>12}{(fmt(p, 1) + "%") if p is not None else "-":>10}')
    else:
        print(f'\n{"Metrik":<30}{runs[0]["label"]:>12}')
        for k in keys:
            print(f'{names[k]:<30}{fmt(stats[0][k]):>12}')
    for w in warns:
        print(f'\n[PERINGATAN] {w}')
    print()


COLORS = {'FIFO': '#8a8f98', 'Optimal': '#2b7de9'}


def plot_batches(path, runs, ids):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    n = len(runs)
    width = 0.8 / n
    for ax, key, title, unit in (
            (axes[0], 'distance', 'Jarak tempuh per batch', 'meter'),
            (axes[1], 'duration', 'Durasi per batch', 'detik (waktu simulasi)')):
        for j, r in enumerate(runs):
            xs = [k + (j - (n - 1) / 2) * width for k in range(len(ids))]
            ax.bar(xs, [r['batches'][i][key] for i in ids], width,
                   label=r['label'], color=COLORS.get(r['label'], None))
        ax.set_xticks(range(len(ids)))
        ax.set_xticklabels([str(i) for i in ids])
        ax.set_xlabel('Batch')
        ax.set_ylabel(unit)
        ax.set_title(title)
        ax.grid(axis='y', alpha=0.3)
        if n > 1:
            ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_summary(path, runs, stats):
    items = (('jarak_total_m', 'Jarak total (m)'),
             ('durasi_total_s', 'Durasi total (s)'),
             ('waktu_tunggu_rata2_s', 'Waktu tunggu rata-rata (s)'))
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
    for ax, (k, title) in zip(axes, items):
        vals = [s[k] or 0 for s in stats]
        bars = ax.bar([r['label'] for r in runs], vals,
                      color=[COLORS.get(r['label'], None) for r in runs])
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, v, f'{v:.1f}',
                    ha='center', va='bottom', fontsize=9)
        ax.set_title(title)
        ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--fifo', required=True, help='awalan file run FIFO (tanpa .csv)')
    p.add_argument('--optimal', help='awalan file run optimal (opsional)')
    p.add_argument('--out', help='folder keluaran (default: folder run FIFO)')
    p.add_argument('--name', default='hasil', help='awalan nama file keluaran')
    a = p.parse_args()

    runs = [load_run(a.fifo, 'FIFO')]
    if a.optimal:
        runs.append(load_run(a.optimal, 'Optimal'))

    ids = sorted(set.intersection(*[set(r['batches']) for r in runs]))
    if not ids:
        sys.exit('Tidak ada nomor batch yang sama di kedua run.')
    for r in runs:
        extra = sorted(set(r['batches']) - set(ids))
        if extra:
            print(f'[INFO] {r["label"]}: batch {extra} tidak dipakai (tidak ada di run lain).')

    out = os.path.expanduser(a.out) if a.out else os.path.dirname(os.path.abspath(runs[0]['prefix']))
    os.makedirs(out, exist_ok=True)
    base = os.path.join(out, a.name)

    write_per_batch(base + '_per_batch.csv', runs, ids)
    stats, keys = write_summary(base + '_summary.csv', runs, ids)
    plot_batches(base + '_batches.png', runs, ids)
    plot_summary(base + '_summary.png', runs, stats)

    print_report(runs, ids, stats, keys, check(runs, ids))
    print('Tersimpan:')
    for suffix in ('_per_batch.csv', '_summary.csv', '_batches.png', '_summary.png'):
        print(f'  {base}{suffix}')


if __name__ == '__main__':
    main()
