#!/usr/bin/env python3
"""
plot_pwm.py — trace les caractéristiques temps réel du module PWM.

  python3 plot_pwm.py mesures.csv
  python3 plot_pwm.py mesures.csv --cyclictest mesures_cyclictest.txt
  python3 plot_pwm.py sans_rt.csv avec_rt.csv          # comparaison de plusieurs essais
  python3 plot_pwm.py mesures.csv --ppr 20              # vitesse en tr/min (20 impulsions/tour)

Génère <nom>_graphes.png et affiche les statistiques dans le terminal.
Dépendances : numpy, matplotlib  (pip3 install numpy matplotlib)
"""
import argparse
import os
import numpy as np
import matplotlib
import matplotlib.pyplot as plt


PPR = 1   # impulsions par tour (modifié par --ppr)


def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True, dtype=np.int64)
    d = d[d["period_ns"] > 0]                  # le 1er point après un reset n'a pas de période
    t = (d["t_ns"] - d["t_ns"][0]) / 1e9       # s
    return {
        "name": os.path.splitext(os.path.basename(path))[0],
        "t": t,
        "lat": d["lat_ns"] / 1e3,              # µs
        "period": d["period_ns"] / 1e3,        # µs
        "exec": d["exec_ns"] / 1e3,            # µs
        "adc": d["adc"],
        "duty": d["duty"] / 100.0,             # %
        "speed": (d["speed_mhz"] / 1000.0 if "speed_mhz" in d.dtype.names
                  else np.zeros(len(d))),      # Hz (impulsions/s)
        "setpoint": (d["setpoint_mhz"] / 1000.0 if "setpoint_mhz" in d.dtype.names
                     else np.zeros(len(d))),   # Hz, consigne (mode PI)
    }


def stats(x):
    return dict(min=np.min(x), moy=np.mean(x), max=np.max(x),
                ecart=np.std(x), p99=np.percentile(x, 99))


def print_stats(r):
    nominal = np.median(r["period"])
    jitter = r["period"] - nominal
    print(f"\n=== {r['name']} : {len(r['t'])} échantillons sur {r['t'][-1]:.1f} s ===")
    print(f"Période nominale estimée : {nominal:.1f} µs  ({1e6 / nominal:.1f} Hz)")
    print(f"{'(µs)':<20}{'min':>9}{'moy':>9}{'max':>9}{'écart-t':>9}{'p99':>9}")
    for label, x in [("Latence de réveil", r["lat"]),
                     ("Gigue de période", jitter),
                     ("Temps d'exécution", r["exec"])]:
        s = stats(x)
        print(f"{label:<20}{s['min']:9.1f}{s['moy']:9.1f}{s['max']:9.1f}{s['ecart']:9.1f}{s['p99']:9.1f}")
    if has_speed(r):
        rpm = r["speed"] * 60 / PPR
        print(f"Vitesse : min {rpm.min():.1f}  moy {rpm.mean():.1f}  max {rpm.max():.1f} tr/min "
              f"(max {r['speed'].max():.1f} Hz, ppr={PPR})")
        if np.any(r["setpoint"] > 0):
            err = (r["setpoint"] - r["speed"]) * 60 / PPR
            print(f"Correcteur PI : erreur moyenne {np.mean(np.abs(err)):.1f} tr/min, "
                  f"max {np.max(np.abs(err)):.1f} tr/min")
    else:
        print("Vitesse : aucune impulsion reçue sur P9_11")
    return nominal, jitter


def has_speed(r):
    return np.any(r["speed"] > 0)


def plot_run(r, out_png):
    nominal, jitter = print_stats(r)
    speed = has_speed(r)
    fig, ax = plt.subplots(4 if speed else 3, 2, figsize=(14, 15 if speed else 11))
    fig.suptitle(f"Caractéristiques temps réel — {r['name']}", fontsize=14, weight="bold")

    # 1. latence dans le temps
    a = ax[0, 0]
    a.plot(r["t"], r["lat"], lw=0.6)
    a.axhline(np.mean(r["lat"]), color="tab:orange", ls="--", label=f"moyenne {np.mean(r['lat']):.1f} µs")
    a.axhline(np.max(r["lat"]), color="tab:red", ls=":", label=f"max {np.max(r['lat']):.1f} µs")
    a.set(title="Latence de réveil", xlabel="temps (s)", ylabel="latence (µs)")
    a.legend(); a.grid(alpha=.3)

    # 2. histogramme de latence (échelle log : on voit les pires cas)
    a = ax[0, 1]
    a.hist(r["lat"], bins=100, log=True)
    a.axvline(np.percentile(r["lat"], 99), color="tab:red", ls="--",
              label=f"99e centile {np.percentile(r['lat'], 99):.1f} µs")
    a.set(title="Distribution de la latence", xlabel="latence (µs)", ylabel="nombre (log)")
    a.legend(); a.grid(alpha=.3)

    # 3. période réelle vs nominale (gigue)
    a = ax[1, 0]
    a.plot(r["t"], r["period"], lw=0.6)
    a.axhline(nominal, color="tab:orange", ls="--", label=f"nominale {nominal:.1f} µs")
    a.set(title=f"Période de la boucle (gigue max ±{np.max(np.abs(jitter)):.1f} µs)",
          xlabel="temps (s)", ylabel="période (µs)")
    a.legend(); a.grid(alpha=.3)

    # 4. temps d'exécution
    a = ax[1, 1]
    a.hist(r["exec"], bins=100, log=True, color="tab:green")
    a.set(title=f"Temps d'exécution (moy {np.mean(r['exec']):.1f} µs, max {np.max(r['exec']):.1f} µs)",
          xlabel="durée (µs)", ylabel="nombre (log)")
    a.grid(alpha=.3)

    # 5. potentiomètre et rapport cyclique dans le temps
    a = ax[2, 0]
    a.plot(r["t"], r["adc"], lw=0.8, label="ADC (potentiomètre)")
    a.set(title="Consigne et commande", xlabel="temps (s)", ylabel="ADC (0–4095)")
    a2 = a.twinx()
    a2.plot(r["t"], r["duty"], lw=0.8, color="tab:red", label="rapport cyclique")
    a2.set_ylabel("rapport cyclique (%)", color="tab:red")
    a.legend(loc="upper left"); a2.legend(loc="upper right"); a.grid(alpha=.3)

    # 6. caractéristique de transfert ADC -> rapport cyclique
    a = ax[2, 1]
    a.scatter(r["adc"], r["duty"], s=3, alpha=.4)
    a.set(title="Caractéristique de transfert", xlabel="ADC (0–4095)", ylabel="rapport cyclique (%)")
    a.grid(alpha=.3)

    if speed:
        rpm = r["speed"] * 60 / PPR

        # 7. vitesse (et consigne en mode PI) et rapport cyclique dans le temps
        a = ax[3, 0]
        pi_mode = np.any(r["setpoint"] > 0)
        if pi_mode:
            a.plot(r["t"], r["setpoint"] * 60 / PPR, lw=1.2, ls="--", color="black", label="consigne")
        a.plot(r["t"], rpm, lw=0.8, color="tab:purple", label="vitesse mesurée")
        a.set(title="Vitesse du moteur" + (" — correcteur PI" if pi_mode else " — boucle ouverte"),
              xlabel="temps (s)", ylabel="vitesse (tr/min)")
        a2 = a.twinx()
        a2.plot(r["t"], r["duty"], lw=0.8, color="tab:red", alpha=.6, label="rapport cyclique")
        a2.set_ylabel("rapport cyclique (%)", color="tab:red")
        a.legend(loc="upper left"); a2.legend(loc="upper right"); a.grid(alpha=.3)

        # 8. caractéristique statique vitesse = f(rapport cyclique), en régime établi :
        #    on garde les points où le rapport cyclique n'a pas bougé depuis 0,7 s
        a = ax[3, 1]
        w = max(int(0.7e6 / nominal), 2)
        steady = np.zeros(len(rpm), dtype=bool)
        if len(rpm) > w:
            win = np.lib.stride_tricks.sliding_window_view(r["duty"], w)
            steady[w - 1:] = (win.max(axis=1) - win.min(axis=1)) < 2.0
        if steady.sum() < 10:
            steady[:] = True                     # pas assez de paliers : on garde tout
        dx, dy = r["duty"][steady], rpm[steady]
        a.scatter(dx, dy, s=3, alpha=.3, color="tab:purple", label="régime établi")
        bins = np.linspace(0, 100, 21)
        idx = np.digitize(np.minimum(dx, 99.999), bins)
        mx = [dx[idx == i].mean() for i in range(1, len(bins)) if np.any(idx == i)]
        my = [dy[idx == i].mean() for i in range(1, len(bins)) if np.any(idx == i)]
        a.plot(mx, my, "o-", color="black", ms=4, label="moyenne par tranche de 5 %")
        a.set(title="Caractéristique statique vitesse / rapport cyclique",
              xlabel="rapport cyclique (%)", ylabel="vitesse (tr/min)", xlim=(-2, 102))
        a.legend(); a.grid(alpha=.3)

    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    print(f"-> {out_png}")


def plot_compare(runs, out_png):
    fig, ax = plt.subplots(1, 2, figsize=(14, 5))
    fig.suptitle("Comparaison des essais", fontsize=14, weight="bold")
    hi = max(np.percentile(r["lat"], 99.9) for r in runs)
    bins = np.linspace(min(np.min(r["lat"]) for r in runs), hi, 120)
    for r in runs:
        ax[0].hist(r["lat"], bins=bins, log=True, histtype="step", lw=1.5,
                   label=f"{r['name']} (max {np.max(r['lat']):.1f} µs)")
    ax[0].set(title="Latence de réveil", xlabel="latence (µs)", ylabel="nombre (log)")
    ax[0].legend(); ax[0].grid(alpha=.3)
    ax[1].boxplot([r["lat"] for r in runs], showfliers=True)
    ax[1].set_xticks(range(1, len(runs) + 1), [r["name"] for r in runs])
    ax[1].set(title="Latence (boîte à moustaches)", ylabel="latence (µs)")
    ax[1].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    print(f"-> {out_png}")


def plot_cyclictest(path, out_png):
    lat, cnt = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            parts = line.split()
            lat.append(int(parts[0])); cnt.append(int(parts[1]))
    lat, cnt = np.array(lat), np.array(cnt)
    nz = cnt > 0
    fig, a = plt.subplots(figsize=(9, 5))
    a.bar(lat[nz], cnt[nz], width=1.0)
    a.set_yscale("log")
    a.set(title=f"cyclictest — latence max {lat[nz].max()} µs",
          xlabel="latence (µs)", ylabel="nombre (log)")
    a.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    print(f"-> {out_png}")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="Graphes de latence du module PWM")
    p.add_argument("csv", nargs="+", help="fichier(s) CSV produits par collect.sh")
    p.add_argument("--cyclictest", help="fichier histogramme de cyclictest (-h)")
    p.add_argument("--ppr", type=int, default=1, help="impulsions par tour du capteur (défaut 1)")
    p.add_argument("--no-show", action="store_true", help="ne pas ouvrir la fenêtre")
    args = p.parse_args()
    PPR = max(args.ppr, 1)

    if args.no_show:
        matplotlib.use("Agg")

    runs = [load(c) for c in args.csv]
    for c, r in zip(args.csv, runs):
        plot_run(r, os.path.splitext(c)[0] + "_graphes.png")
    if len(runs) > 1:
        plot_compare(runs, "comparaison_graphes.png")
    if args.cyclictest:
        plot_cyclictest(args.cyclictest, os.path.splitext(args.cyclictest)[0] + ".png")
    if not args.no_show:
        plt.show()
