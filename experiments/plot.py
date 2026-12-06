"""Iš experiments/results/*.csv nubraižo grafikus e1–e3 ir summary.md."""

import os

import matplotlib
import pandas as pd

matplotlib.use("Agg")
import matplotlib.pyplot as plt

RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
BLUE, ORANGE, GREY, DOTS, TEXT = "#257de0", "#f47230", "#666666", "#3a3a3a", "#191919"
LABELS = {"baseline": "įprastas", "odometry": "odometrija\n(be GPS)", "obstacles": "dėžės\nkelyje",
          "pedestrian": "einantis\ndarbuotojas", "demo": "dėžės +\ndarbuotojas",
          "aligned": "tiesiai\n(0°)", "skewed": "pasuktos\n(iki ±20°)"}
# pavadinimas, scenarijai, stulpelis, y ašis, ženklų pakeitimai šiam grafikui
EXPERIMENTS = {
    "e1_placement": ("E1  Padėjimo paklaida: GPS ir ratų odometrija", ["baseline", "odometry"],
                     "error_cm", "atstumas nuo vietos centro (cm)", {}),
    "e3_grasp": ("E3  Griebimo sėkmė pagal dėžių pasukimą", ["aligned", "baseline", "skewed"],
                 "grasp_pct", "sėkmingi griebimo bandymai (%)", {"baseline": "įprastas\n(iki ±5°)"}),
}


def per_run():
    runs = pd.read_csv(os.path.join(RESULTS, "runs.csv")).drop_duplicates("run", keep="last")
    crates = pd.read_csv(os.path.join(RESULTS, "crates.csv")).drop_duplicates(["run", "crate"], keep="last")
    placed = crates.dropna(subset=["placed_at"]).groupby("run")["placed_at"].agg(["max", "count"])
    runs = runs.join(placed, on="run")
    runs["correct_pct"] = 100 * runs["correct"] / runs["crates"]
    runs["time_per_crate"] = runs["max"] / runs["count"]
    runs["grasp_pct"] = 100 * runs["grasps"] / (runs["grasps"] + runs["misses"]).clip(lower=1)
    runs["error_cm"] = runs["run"].map(crates.groupby("run")["error_m"].mean() * 100)
    return runs


# lyginame tik sėklas, kurias turi visi grafiko scenarijai: tas pats dėžių išdėstymas
def same_seeds(runs, scenarios):
    present = [s for s in scenarios if (runs["scenario"] == s).any()]
    seeds = set.intersection(*(set(runs.loc[runs["scenario"] == s, "seed"]) for s in present)) if present else set()
    return runs[runs["scenario"].isin(present) & runs["seed"].isin(seeds)]


# vidurkis – stulpelis, kiekvienas paleidimas – taškas: matosi, kiek skiriasi sėklos
def bar_chart(name, title, scenarios, column, ylabel, labels, runs):
    runs = same_seeds(runs, scenarios)
    groups = [(s, runs.loc[runs["scenario"] == s, column].dropna()) for s in scenarios]
    groups = [(s, v) for s, v in groups if len(v)]
    if not groups:
        return
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    for i, (s, values) in enumerate(groups):
        ax.bar(i, values.mean(), width=0.55, color=BLUE)
        spread = [i + 0.12 * (k - (len(values) - 1) / 2) / max(len(values) - 1, 1) for k in range(len(values))]
        ax.scatter(spread, values, s=14, color=DOTS, zorder=3, linewidths=0)
        ax.annotate(f"{values.mean():.1f}", (i, max(values.mean(), values.max())), xytext=(0, 5),
                    textcoords="offset points", ha="center", va="bottom", color=TEXT, fontsize=9)
    names = {**LABELS, **labels}
    ax.set_xticks(range(len(groups)), [f"{names.get(s, s)}\nn={len(v)}" for s, v in groups])
    finish(ax, fig, name, title, ylabel, note="stulpelis – vidurkis, taškas – vienas paleidimas")


# E2: ne laikas (jį nustelbia sėklų skirtumai), o elgesys – kiek kartų laukė ir kiek apvažiavo
def reactions_chart(runs):
    runs = same_seeds(runs, ["baseline", "obstacles", "pedestrian", "demo"])
    scenarios = [s for s in ("baseline", "obstacles", "pedestrian", "demo") if (runs["scenario"] == s).any()]
    if not scenarios:
        return
    data = runs[runs["scenario"].isin(scenarios)].groupby("scenario")[["waits", "avoids"]].mean().reindex(scenarios)
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    width = 0.36
    for k, (column, color, label) in enumerate((("waits", BLUE, "sustojo ir laukė"),
                                                ("avoids", ORANGE, "apvažiavo kliūtį"))):
        x = [i + (k - 0.5) * (width + 0.02) for i in range(len(scenarios))]
        ax.bar(x, data[column], width=width, color=color, label=label)
        for xi, value in zip(x, data[column]):
            ax.annotate(f"{value:.1f}", (xi, value), xytext=(0, 3), textcoords="offset points", ha="center",
                        va="bottom", color=TEXT, fontsize=9)
    counts = runs["scenario"].value_counts()
    ax.set_xticks(range(len(scenarios)), [f"{LABELS[s]}\nn={counts[s]}" for s in scenarios])
    ax.legend(frameon=False, loc="upper left", labelcolor=TEXT)
    finish(ax, fig, "e2_obstacles", "E2  Reakcija į kliūtis ir einantį darbuotoją", "kartų per paleidimą (vidurkis)")


def drift_chart(runs):
    drift = pd.read_csv(os.path.join(RESULTS, "drift.csv")).drop_duplicates(["run", "t"], keep="last")
    drift = drift[drift["run"].isin(same_seeds(runs, ["baseline", "odometry"])["run"])]
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    for scenario, color, label in (("baseline", BLUE, "GPS"), ("odometry", ORANGE, "odometrija")):
        mean = drift[drift["scenario"] == scenario].groupby("t")["error_m"].mean() * 100
        if not mean.empty:
            ax.plot(mean.index, mean.values, color=color, lw=2, label=label)
            ax.annotate(label, (mean.index[-1], mean.values[-1]), xytext=(4, 0),
                        textcoords="offset points", color=TEXT, fontsize=9, va="center")
    ax.legend(frameon=False, loc="upper left", labelcolor=TEXT)
    ax.set_xlabel("simuliacijos laikas (s)", color=TEXT)
    finish(ax, fig, "e1_drift", "E1  Roboto apskaičiuotos padėties paklaida", "paklaida nuo tikros padėties (cm)")


def finish(ax, fig, name, title, ylabel, note=None):
    ax.set_title(title, loc="left", color=TEXT, fontsize=11)
    ax.set_ylabel(ylabel, color=TEXT)
    ax.set_ylim(top=ax.get_ylim()[1] * 1.08)
    ax.grid(axis="y", color="#e5e5e5", lw=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.tick_params(colors=GREY)
    if note:
        fig.text(0.99, 0.01, note, ha="right", va="bottom", color=GREY, fontsize=7.5)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, f"{name}.png"), dpi=150)
    plt.close(fig)


def summary(runs):
    columns = {"correct_pct": "right zone %", "time_per_crate": "s / crate", "error_cm": "error cm",
               "grasp_pct": "grasp success %", "drops": "drops", "waits": "waits", "avoids": "avoids",
               "recoveries": "recoveries", "skipped": "skipped"}
    table = runs.groupby("scenario")[list(columns)].mean().rename(columns=columns).round(1)
    table.insert(0, "runs", runs.groupby("scenario").size())
    with open(os.path.join(RESULTS, "summary.md"), "w") as f:
        f.write("Mean per scenario (7 crates per run).\n\n```\n" + table.to_string() + "\n```\n")
    print(table.to_string())


if __name__ == "__main__":
    runs = per_run()
    for name, (title, scenarios, column, ylabel, labels) in EXPERIMENTS.items():
        bar_chart(name, title, scenarios, column, ylabel, labels, runs)
    reactions_chart(runs)
    drift_chart(runs)
    summary(runs)
