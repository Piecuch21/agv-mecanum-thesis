#!/usr/bin/env python3
"""
Analiza logów telemetrycznych CSV z aplikacji agv_joystick.py oraz generowanie
wykresów wektorowych PDF pod pracę inżynierską (LaTeX, Rozdział 6).

Przykłady użycia (z katalogu pc_app/):
  1) Przegląd wszystkich logów w pc_app/logs/:
     python analyze_logs.py --summary

  2) Porównanie nastaw PID (odpowiedź skokowa -> wykres_pid_predkosc.pdf):
     python analyze_logs.py --pid-compare ^
       "Sam feedforward=logs/pid_ff.csv" ^
       "Zachowawczy=logs/pid_low.csv" ^
       "Docelowy (0.18/0.90/0.012)=logs/pid_ok.csv" ^
       "Agresywny=logs/pid_high.csv"

  3) Synchronizacja 4 kół i zmiana kierunku (-> wykres_cztery_kola.pdf):
     python analyze_logs.py --four-wheels logs/pid_ok.csv

  4) Porównanie stabilizacji kursu Yaw PID OFF vs ON (-> wykres_yaw_pid.pdf):
     python analyze_logs.py --yaw-compare --yaw-off logs/prosto_off.csv --yaw-on logs/prosto_on.csv

  5) Trajektorie 2D z odometrii (-> wykres_trajektorie_xy.pdf):
     python analyze_logs.py --trajectories ^
       "Jazda na wprost=logs/prosto_on.csv" ^
       "Jazda bokiem=logs/bok.csv" ^
       "Skos 45°=logs/skos.csv"

  6) Stabilność odstępów telemetrii UDP (-> wykres_opoznienia_udp.pdf):
     python analyze_logs.py --timing logs/prosto_on.csv logs/bok.csv
"""

from __future__ import annotations

import argparse
import glob
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Stałe zgodne z firmware/src/main.cpp
MAX_TICKS_PER_SEC = 660.0
DEADBAND_CMD = 8
WHEEL_COLS = ("lp", "lt", "pp", "pt")
WHEEL_LABELS = {
    "lp": "Lewy przedni (LP)",
    "lt": "Lewy tylny (LT)",
    "pp": "Prawy przedni (PP)",
    "pt": "Prawy tylny (PT)",
}
PALETTE = ["#1d4ed8", "#dc2626", "#15803d", "#d97706", "#7c3aed", "#0891b2"]


def configure_plot_style() -> None:
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.labelsize": 10,
        "legend.fontsize": 9,
        "xtick.labelsize": 9,
        "ytick.labelsize": 9,
        "axes.grid": True,
        "grid.linestyle": "--",
        "grid.alpha": 0.45,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "figure.dpi": 150,
        "savefig.dpi": 300,
    })


def load_log(path: str | Path) -> pd.DataFrame:
    df = pd.read_csv(path, encoding="utf-8")
    required = {
        "t_sec", "x_m", "y_m", "theta_deg",
        "cmd_lp", "cmd_lt", "cmd_pp", "cmd_pt",
        "fg_lp", "fg_lt", "fg_pp", "fg_pt",
    }
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"Plik {path} nie ma wymaganych kolumn: {sorted(missing)}")

    df = df.copy()
    dt = df["t_sec"].diff()
    valid_dt = (dt > 0.01) & (dt < 1.0)

    for w in WHEEL_COLS:
        cmd = df[f"cmd_{w}"].astype(float)
        # Komendy w strefie martwej (-7..+7) są traktowane na ESP32 jako STOP
        eff_cmd = np.where(np.abs(cmd) < DEADBAND_CMD, 0.0, cmd)
        df[f"target_tps_{w}"] = (eff_cmd / 255.0) * MAX_TICKS_PER_SEC
        df[f"target_abs_tps_{w}"] = np.abs(df[f"target_tps_{w}"])

        dfg = df[f"fg_{w}"].diff()
        tps = np.where(valid_dt, dfg / dt, np.nan)
        df[f"tps_{w}"] = tps
        df[f"abs_tps_{w}"] = np.abs(tps)

    df["dt_ms"] = np.where(valid_dt, dt * 1000.0, np.nan)
    df["any_cmd"] = (
        (df["cmd_lp"].abs() >= DEADBAND_CMD)
        | (df["cmd_lt"].abs() >= DEADBAND_CMD)
        | (df["cmd_pp"].abs() >= DEADBAND_CMD)
        | (df["cmd_pt"].abs() >= DEADBAND_CMD)
    )
    df["mean_target_abs_tps"] = df[[f"target_abs_tps_{w}" for w in WHEEL_COLS]].mean(axis=1)
    df["mean_meas_abs_tps"] = df[[f"abs_tps_{w}" for w in WHEEL_COLS]].mean(axis=1)
    return df


def has_live_telemetry(df: pd.DataFrame) -> bool:
    fg_nonzero = any((df[f"fg_{w}"].abs() > 0).any() for w in WHEEL_COLS)
    odo_nonzero = (
        (df["x_m"].abs() > 1e-6).any()
        or (df["y_m"].abs() > 1e-6).any()
        or (df["theta_deg"].abs() > 1e-4).any()
    )
    return bool(fg_nonzero or odo_nonzero)


def extract_primary_motion_segment(df: pd.DataFrame, pad_before: float = 0.3, pad_after: float = 0.5) -> pd.DataFrame:
    """Wyodrębnia najdłuższy ciągły odcinek ruchu (lub cały log, jeśli brak komend)."""
    active = df["any_cmd"].to_numpy()
    if not active.any():
        return df.copy()

    best_start, best_end, best_len = 0, 0, -1
    i, n = 0, len(active)
    while i < n:
        if not active[i]:
            i += 1
            continue
        j = i
        while j < n and active[j]:
            j += 1
        if (j - i) > best_len:
            best_start, best_end, best_len = i, j - 1, j - i
        i = j

    t_start = float(df["t_sec"].iloc[best_start])
    t_end = float(df["t_sec"].iloc[best_end])
    seg = df[(df["t_sec"] >= t_start - pad_before) & (df["t_sec"] <= t_end + pad_after)].copy()
    seg["t_rel"] = seg["t_sec"] - t_start
    return seg


@dataclass
class StepMetrics:
    label: str
    target_tps: float
    settling_time_s: Optional[float]
    overshoot_pct: float
    steady_mae_tps: float
    steady_rmse_tps: float
    wheel_spread_tps: float


def compute_step_metrics(seg: pd.DataFrame, label: str) -> StepMetrics:
    """Oblicza metryki odpowiedzi skokowej dla aktywnego odcinka ruchu."""
    moving = seg[seg["any_cmd"] & seg["mean_meas_abs_tps"].notna()].copy()
    if moving.empty:
        return StepMetrics(label, 0.0, None, 0.0, float("nan"), float("nan"), float("nan"))

    # Wartość zadana ustalona (mediana z drugiej połowy ruchu)
    half_idx = len(moving) // 2
    steady_ref = moving.iloc[half_idx:]
    target = float(steady_ref["mean_target_abs_tps"].median())
    if target <= 1.0:
        return StepMetrics(label, 0.0, None, 0.0, float("nan"), float("nan"), float("nan"))

    meas = moving["mean_meas_abs_tps"].to_numpy()
    t_rel = moving["t_rel"].to_numpy()

    # Maksymalne przeregulowanie [%]
    peak = float(np.nanmax(meas))
    overshoot_pct = max(0.0, (peak - target) / target * 100.0)

    # Czas ustalania: ostatni moment wyjścia poza pasmo ±5% wartości zadanej
    band = 0.05 * target
    out_of_band = np.where(np.abs(meas - target) > band)[0]
    if len(out_of_band) == 0:
        settling_s = float(max(0.0, t_rel[0]))
    elif out_of_band[-1] < len(t_rel) - 1:
        settling_s = float(max(0.0, t_rel[out_of_band[-1] + 1]))
    else:
        settling_s = None  # nie ustaliło się w paśmie ±5% do końca próby

    # Błąd ustalony (MAE i RMSE w drugiej połowie jazdy)
    err = steady_ref["mean_target_abs_tps"] - steady_ref["mean_meas_abs_tps"]
    steady_mae = float(np.nanmean(np.abs(err)))
    steady_rmse = float(np.sqrt(np.nanmean(err ** 2)))

    # Średni rozrzut między 4 kołami (max - min) w stanie ustalonym
    w_vals = steady_ref[[f"abs_tps_{w}" for w in WHEEL_COLS]].to_numpy()
    spread = float(np.nanmean(np.nanmax(w_vals, axis=1) - np.nanmin(w_vals, axis=1)))

    return StepMetrics(label, target, settling_s, overshoot_pct, steady_mae, steady_rmse, spread)


def parse_labeled_args(items: List[str]) -> List[Tuple[str, Path]]:
    parsed: List[Tuple[str, Path]] = []
    for raw in items:
        if "=" in raw:
            lbl, p = raw.split("=", 1)
            parsed.append((lbl.strip(), Path(p.strip())))
        else:
            p = Path(raw.strip())
            parsed.append((p.stem, p))
    return parsed


def save_figure(fig: plt.Figure, out_dir: Path, stem: str, also_png: bool) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    pdf_path = out_dir / f"{stem}.pdf"
    fig.savefig(pdf_path, bbox_inches="tight")
    print(f"[OK] Zapisano wykres: {pdf_path}")
    if also_png:
        png_path = out_dir / f"{stem}.png"
        fig.savefig(png_path, bbox_inches="tight", dpi=300)
        print(f"[OK] Zapisano podgląd PNG: {png_path}")
    plt.close(fig)


def cmd_summary(logs_dir: Path) -> None:
    files = sorted(glob.glob(str(logs_dir / "*.csv")))
    if not files:
        print(f"Brak plików CSV w katalogu: {logs_dir}")
        return
    print(f"=== Podsumowanie logów CSV ({logs_dir}) ===")
    for fpath in files:
        df = load_log(fpath)
        dur = float(df["t_sec"].iloc[-1] - df["t_sec"].iloc[0]) if len(df) > 1 else 0.0
        moving_n = int(df["any_cmd"].sum())
        live = has_live_telemetry(df)
        dt_med = float(df["dt_ms"].median()) if df["dt_ms"].notna().any() else float("nan")
        end_x = float(df["x_m"].iloc[-1])
        end_y = float(df["y_m"].iloc[-1])
        end_th = float(df["theta_deg"].iloc[-1])
        events = sorted(set(str(e) for e in df.get("event", []).dropna() if str(e).strip()))
        status = "LIVE TELEMETRIA" if live else "BRAK TELEMETRII (offline / zera)"
        print(
            f"- {Path(fpath).name}: próbki={len(df)}, czas={dur:.1f} s, ruch={moving_n} próbek, "
            f"mediana dt={dt_med:.1f} ms | {status}"
        )
        print(
            f"    koniec odo: x={end_x:.3f} m, y={end_y:.3f} m, theta={end_th:.1f} deg | zdarzenia={events}"
        )


def cmd_pid_compare(entries: List[Tuple[str, Path]], out_dir: Path, also_png: bool) -> None:
    fig, ax = plt.subplots(figsize=(7.6, 4.3))
    ref_plotted = False
    metrics_list: List[StepMetrics] = []

    for idx, (label, path) in enumerate(entries):
        df = load_log(path)
        if not has_live_telemetry(df):
            print(f"[UWAGA] Plik {path} nie zawiera telemetrii FG — pomijam ostrzegawczo lub wartości będą zerowe.")
        seg = extract_primary_motion_segment(df)
        m = compute_step_metrics(seg, label)
        metrics_list.append(m)

        if not ref_plotted:
            ax.plot(
                seg["t_rel"], seg["mean_target_abs_tps"],
                linestyle="--", color="#111827", linewidth=1.6, label="Prędkość zadana"
            )
            ref_plotted = True

        ax.plot(
            seg["t_rel"], seg["mean_meas_abs_tps"],
            color=PALETTE[idx % len(PALETTE)], linewidth=1.8, label=label
        )

    ax.set_xlabel("Czas od rozpoczęcia manewru $t$ [s]")
    ax.set_ylabel("Średnia prędkość kół [imp./s]")
    ax.set_title("Porównanie odpowiedzi skokowej prędkości kół dla różnych nastaw PID")
    ax.legend(frameon=True, facecolor="white", framealpha=0.9)
    save_figure(fig, out_dir, "wykres_pid_predkosc", also_png)

    print("\n=== Metryki do Tabeli 6.1 (Rozdział 6.2) ===")
    print(f"{'Wariant':<30} | {'Zad. [TPS]':>10} | {'t_ust [s]':>9} | {'Przereg. [%]':>12} | {'MAE [TPS]':>9} | {'RMSE [TPS]':>10} | {'Rozrzut 4 kół':>13}")
    print("-" * 108)
    for m in metrics_list:
        t_str = f"{m.settling_time_s:.2f}" if m.settling_time_s is not None else "> końca"
        print(
            f"{m.label:<30} | {m.target_tps:>10.1f} | {t_str:>9} | {m.overshoot_pct:>12.1f} | "
            f"{m.steady_mae_tps:>9.1f} | {m.steady_rmse_tps:>10.1f} | {m.wheel_spread_tps:>13.1f}"
        )


def cmd_four_wheels(path: Path, out_dir: Path, also_png: bool) -> None:
    df = load_log(path)
    seg = extract_primary_motion_segment(df, pad_before=0.4, pad_after=0.6)

    fig, ax = plt.subplots(figsize=(7.6, 4.3))
    ax.plot(
        seg["t_rel"], seg["target_tps_lp"],
        linestyle="--", color="#111827", linewidth=1.5, label="Prędkość zadana (LP)"
    )
    for idx, w in enumerate(WHEEL_COLS):
        ax.plot(
            seg["t_rel"], seg[f"tps_{w}"],
            color=PALETTE[idx], linewidth=1.6, label=WHEEL_LABELS[w]
        )

    ax.axhline(0.0, color="#6b7280", linewidth=0.8)
    ax.set_xlabel("Czas od rozpoczęcia manewru $t$ [s]")
    ax.set_ylabel("Prędkość obrotowa koła [imp./s]")
    ax.set_title("Synchronizacja prędkości czterech kół (LP, LT, PP, PT)")
    ax.legend(ncol=2, frameon=True, facecolor="white", framealpha=0.9)
    save_figure(fig, out_dir, "wykres_cztery_kola", also_png)


def cmd_yaw_compare(off_path: Path, on_path: Path, out_dir: Path, also_png: bool) -> None:
    df_off = extract_primary_motion_segment(load_log(off_path))
    df_on = extract_primary_motion_segment(load_log(on_path))

    th_off = df_off["theta_deg"] - float(df_off["theta_deg"].iloc[0])
    th_on = df_on["theta_deg"] - float(df_on["theta_deg"].iloc[0])

    fig, ax = plt.subplots(figsize=(7.4, 4.1))
    ax.axhline(0.0, color="#6b7280", linestyle=":", linewidth=1.0, label="Kąt zadany ($0^\\circ$)")
    ax.plot(df_off["t_rel"], th_off, color="#dc2626", linewidth=1.9, label="Yaw PID wyłączony (OFF)")
    ax.plot(df_on["t_rel"], th_on, color="#15803d", linewidth=1.9, label="Yaw PID włączony (ON)")

    ax.set_xlabel("Czas od rozpoczęcia manewru $t$ [s]")
    ax.set_ylabel("Odchyłka kąta kursu $\\Delta\\theta$ [$^\\circ$]")
    ax.set_title("Porównanie dryftu kąta kursu podczas jazdy na wprost")
    ax.legend(frameon=True, facecolor="white", framealpha=0.9)
    save_figure(fig, out_dir, "wykres_yaw_pid", also_png)

    print("\n=== Porównanie Yaw PID (Rozdział 6.3) ===")
    print(f"Yaw PID OFF: maks. |Δθ| = {th_off.abs().max():.2f}°, końcowe Δθ = {th_off.iloc[-1]:.2f}°")
    print(f"Yaw PID ON : maks. |Δθ| = {th_on.abs().max():.2f}°, końcowe Δθ = {th_on.iloc[-1]:.2f}°")


def cmd_trajectories(entries: List[Tuple[str, Path]], out_dir: Path, also_png: bool) -> None:
    fig, ax = plt.subplots(figsize=(6.6, 6.0))
    print("\n=== Podsumowanie trajektorii odometrycznych (Tabela 6.2) ===")
    print(f"{'Manewr':<24} | {'Δx [m]':>8} | {'Δy [m]':>8} | {'Dystans [m]':>11} | {'Δθ [deg]':>9}")
    print("-" * 72)

    for idx, (label, path) in enumerate(entries):
        seg = extract_primary_motion_segment(load_log(path), pad_before=0.1, pad_after=0.3)
        x = seg["x_m"] - float(seg["x_m"].iloc[0])
        y = seg["y_m"] - float(seg["y_m"].iloc[0])
        th = float(seg["theta_deg"].iloc[-1] - seg["theta_deg"].iloc[0])
        dx, dy = float(x.iloc[-1]), float(y.iloc[-1])
        dist = float(np.hypot(dx, dy))
        print(f"{label:<24} | {dx:>8.3f} | {dy:>8.3f} | {dist:>11.3f} | {th:>9.2f}")

        color = PALETTE[idx % len(PALETTE)]
        ax.plot(x, y, color=color, linewidth=2.0, label=label)
        ax.scatter([dx], [dy], color=color, s=36, zorder=5)

    ax.scatter([0.0], [0.0], color="#111827", marker="x", s=60, zorder=6, label="Punkt startowy (0, 0)")
    ax.set_xlabel("Położenie poprzeczne $X$ [m]")
    ax.set_ylabel("Położenie wzdłużne $Y$ [m]")
    ax.set_title("Zarejestrowane trajektorie odometryczne na płaszczyźnie $(X, Y)$")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(frameon=True, facecolor="white", framealpha=0.9)
    save_figure(fig, out_dir, "wykres_trajektorie_xy", also_png)


def cmd_timing(paths: List[Path], out_dir: Path, also_png: bool) -> None:
    all_dt: List[np.ndarray] = []
    for p in paths:
        df = load_log(p)
        dt_vals = df["dt_ms"].dropna().to_numpy()
        # Pomijamy skrajne pauzy > 400 ms (np. wstrzymanie/usypianie okna)
        dt_vals = dt_vals[dt_vals < 400.0]
        all_dt.append(dt_vals)

    combined = np.concatenate(all_dt) if all_dt else np.array([])
    if combined.size == 0:
        print("[UWAGA] Brak poprawnych próbek odstępów czasowych dt.")
        return

    mean_ms = float(np.mean(combined))
    med_ms = float(np.median(combined))
    std_ms = float(np.std(combined))
    p95_ms = float(np.percentile(combined, 95))
    p99_ms = float(np.percentile(combined, 99))

    print("\n=== Statystyki odstępów rejestracji telemetrii (Tabela 6.3) ===")
    print(
        f"Liczba próbek={combined.size} | średnia={mean_ms:.2f} ms | mediana={med_ms:.2f} ms | "
        f"odch. std={std_ms:.2f} ms | p95={p95_ms:.2f} ms | p99={p99_ms:.2f} ms"
    )

    fig, ax = plt.subplots(figsize=(7.2, 4.0))
    ax.hist(combined, bins=30, color="#1d4ed8", alpha=0.82, edgecolor="white")
    ax.axvline(100.0, color="#dc2626", linestyle="--", linewidth=1.6, label="Okres nominalny ($100\\,\\mathrm{ms}$)")
    ax.axvline(mean_ms, color="#15803d", linestyle="-.", linewidth=1.6, label=f"Średnia ({mean_ms:.1f} ms)")
    ax.set_xlabel("Odstęp między kolejnymi zapisami telemetrii $\\Delta t$ [ms]")
    ax.set_ylabel("Liczba próbek")
    ax.set_title("Rozkład odstępów czasowych rejestracji telemetrii UDP")
    ax.legend(frameon=True, facecolor="white", framealpha=0.9)
    save_figure(fig, out_dir, "wykres_opoznienia_udp", also_png)


def build_parser() -> argparse.ArgumentParser:
    default_out = Path(__file__).resolve().parent.parent / "thesis" / "rysunki"
    default_logs = Path(__file__).resolve().parent / "logs"

    p = argparse.ArgumentParser(
        description="Analiza logów CSV z agv_joystick.py i generowanie wykresów PDF pod LaTeX."
    )
    p.add_argument("--logs-dir", type=Path, default=default_logs, help="Katalog z logami CSV (domyślnie pc_app/logs)")
    p.add_argument("--out-dir", type=Path, default=default_out, help="Katalog docelowy wykresów (domyślnie thesis/rysunki)")
    p.add_argument("--png", action="store_true", help="Zapisz dodatkowo podgląd .png obok wektorowego .pdf")
    p.add_argument("--summary", action="store_true", help="Wypisz podsumowanie wszystkich plików CSV w --logs-dir")
    p.add_argument("--pid-compare", nargs="+", metavar="ETYKIETA=PLIK", help="Porównanie wariantów PID -> wykres_pid_predkosc.pdf")
    p.add_argument("--four-wheels", type=Path, metavar="PLIK", help="Przebieg prędkości 4 kół -> wykres_cztery_kola.pdf")
    p.add_argument("--yaw-compare", action="store_true", help="Porównanie Yaw PID OFF vs ON -> wykres_yaw_pid.pdf")
    p.add_argument("--yaw-off", type=Path, metavar="PLIK", help="Log jazdy na wprost z Yaw PID OFF")
    p.add_argument("--yaw-on", type=Path, metavar="PLIK", help="Log jazdy na wprost z Yaw PID ON")
    p.add_argument("--trajectories", nargs="+", metavar="ETYKIETA=PLIK", help="Trajektorie 2D (X, Y) -> wykres_trajektorie_xy.pdf")
    p.add_argument("--timing", nargs="+", type=Path, metavar="PLIK", help="Analiza odstępów dt -> wykres_opoznienia_udp.pdf")
    return p


def main() -> None:
    configure_plot_style()
    args = build_parser().parse_args()

    ran_any = False
    if args.summary:
        cmd_summary(args.logs_dir)
        ran_any = True
    if args.pid_compare:
        cmd_pid_compare(parse_labeled_args(args.pid_compare), args.out_dir, args.png)
        ran_any = True
    if args.four_wheels:
        cmd_four_wheels(args.four_wheels, args.out_dir, args.png)
        ran_any = True
    if args.yaw_compare:
        if not args.yaw_off or not args.yaw_on:
            raise SystemExit("Dla --yaw-compare wymagane są argumenty --yaw-off oraz --yaw-on.")
        cmd_yaw_compare(args.yaw_off, args.yaw_on, args.out_dir, args.png)
        ran_any = True
    if args.trajectories:
        cmd_trajectories(parse_labeled_args(args.trajectories), args.out_dir, args.png)
        ran_any = True
    if args.timing:
        cmd_timing(args.timing, args.out_dir, args.png)
        ran_any = True

    if not ran_any:
        cmd_summary(args.logs_dir)


if __name__ == "__main__":
    main()
