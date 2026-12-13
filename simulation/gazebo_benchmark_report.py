"""Summaries for one or more repeated Paradise Advanced flights."""

import csv
import os
from dataclasses import dataclass
from pathlib import Path
from statistics import mean, median, pstdev

from simulation.analyze_gazebo_trace import Flight, save_results


@dataclass
class Trial:
    profile: str
    number: int
    status: str
    reason: str
    directory: Path
    trace: Path | None = None
    result: Flight | None = None
    analysis_error: str = ""

    @property
    def valid(self):
        return self.status == "validé" and self.result is not None

    @property
    def category(self):
        return "incomplet" if self.status == "validé" and self.result is None else self.status

    @property
    def label(self):
        suffix = "" if self.valid else f" ({self.status})"
        return f"{self.profile} #{self.number}{suffix}"

    @property
    def metrics(self):
        return self.result.metrics if self.result else {}


def summary(profile, trials):
    valid = [trial.metrics for trial in trials if trial.valid]
    times = [row["temps_s"] for row in valid]
    wheel_margins = [row["dlz_marge_roues_m"] for row in valid]
    return dict(
        profil=profile,
        essais=len(trials),
        valides=len(valid),
        rejetes=sum(trial.status == "rejeté" for trial in trials),
        erreurs=sum(trial.status == "erreur" for trial in trials),
        incomplets=sum(trial.category == "incomplet" for trial in trials),
        sans_mesure=sum(trial.result is None for trial in trials),
        reussite_pct=100 * len(valid) / len(trials),
        temps_moyen_s=mean(times) if times else None,
        temps_median_s=median(times) if times else None,
        temps_ecart_type_s=pstdev(times) if times else None,
        temps_min_s=min(times, default=None),
        temps_max_s=max(times, default=None),
        distance_moyenne_m=mean(row["distance_horizontale_m"] for row in valid) if valid else None,
        ecart_dlz_moyen_m=mean(row["dlz_ecart_centre_m"] for row in valid) if valid else None,
        marge_roues_dlz_moyenne_m=mean(wheel_margins) if wheel_margins else None,
        marge_roues_dlz_min_m=min(wheel_margins, default=None),
        cap_roulage_max_deg=max((row["cap_roulage_retour_ecart_max_deg"] for row in valid), default=None),
        valides_sous_4_min=sum(value < 240 for value in times),
    )


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def plot_summary(groups, output):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    from matplotlib.ticker import PercentFormatter

    colors = {"validé": "#087f73", "rejeté": "#c44938", "incomplet": "#d59018", "erreur": "#64748b"}
    fig, axes = plt.subplot_mosaic(
        [["rates", "rates"], ["duration", "heading"], ["center", "wheels"]],
        figsize=(13, 7 + len(groups)),
        layout="constrained",
    )
    fig.suptitle("Paradise Advanced   ·   Bilan des essais", fontsize=17, fontweight="bold", color="#173353")
    rates = axes["rates"]
    for axis in axes.values():
        axis.set_ylim(len(groups) - 0.5, -0.5)
        axis.set_yticks(range(len(groups)), list(groups))
        axis.spines[:].set_visible(False)
        axis.tick_params(length=0, colors="#334155", pad=8)
        axis.set_axisbelow(True)
        axis.grid(axis="x", color="#dde5ec", lw=0.8)

    rates.set_title("Essais validés sur l’ensemble des vols", loc="left", fontweight="bold")
    rates.set_xlim(0, 1.15)
    rates.set_xticks([0, 0.25, 0.5, 0.75, 1])
    rates.xaxis.set_major_formatter(PercentFormatter(1))
    for i, group in enumerate(groups.values()):
        left = 0
        for status, color in colors.items():
            count = sum(trial.category == status for trial in group)
            rates.barh(i, count / len(group), left=left, color=color, height=0.44)
            left += count / len(group)
        rates.text(1.02, i, f"{sum(t.valid for t in group)}/{len(group)}", va="center", fontweight="bold")
    rates.legend(
        handles=[Patch(color=color, label=status.capitalize()) for status, color in colors.items()],
        loc="upper center",
        bbox_to_anchor=(0.5, -0.15),
        ncol=4,
        frameon=False,
        fontsize=9,
    )

    metrics = (
        ("duration", "temps_s", "Durée de la mission", 240, "s"),
        ("heading", "cap_roulage_retour_ecart_max_deg", "Écart de cap maximal au roulage retour", 20, "°"),
        ("center", "dlz_ecart_centre_m", "DLZ · Distance au centre à l’arrêt", 1, "m"),
        ("wheels", "dlz_marge_roues_m", "DLZ · Marge des roues à l’arrêt", 0, "m"),
    )
    for panel, field, title, limit, unit in metrics:
        axis = axes[panel]
        axis.set_title(f"{title} ({unit})", loc="left", fontweight="bold")
        if not any(t.result for group in groups.values() for t in group):
            axis.set_xticks([])
            axis.text(0.5, 0.5, "Aucune trace exploitable", ha="center", transform=axis.transAxes)
            continue
        axis.axvline(limit, color="#8797aa", ls="--", lw=1)
        labels = []
        precision = 3 if unit == "m" else 2
        for i, (profile, group) in enumerate(groups.items()):
            values = [trial.metrics[field] for trial in group if trial.valid]
            med = f"{median(values):.{precision}f}".replace(".", ",") if values else None
            labels.append(f"{profile}\nMéd. {med} {unit}" if values else profile)
            for j, trial in enumerate(group):
                if trial.result:
                    y = i + 0.5 * ((j + 0.5) / len(group) - 0.5)
                    axis.scatter(
                        trial.metrics[field],
                        y,
                        color=colors[trial.category],
                        s=55,
                        marker="o" if trial.valid else "X",
                        edgecolors="white",
                        linewidths=0.5,
                    )
        axis.set_yticklabels(labels)
        reference = "0 m au bord, négatif à l’extérieur" if panel == "wheels" else f"Repère à {limit} {unit}"
        axis.set_xlabel(f"Médiane des essais validés   ·   {reference}", fontsize=9)
        if panel in ("center", "heading"):
            axis.set_xlim(left=-0.03 * axis.get_xlim()[1])
    fig.savefig(output / "synthese.png", dpi=160)
    plt.close(fig)


def write_report(trials, output):
    groups = {}
    rows = []
    for trial in trials:
        groups.setdefault(trial.profile, []).append(trial)
        rows.append(
            dict(
                profil=trial.profile,
                essai=trial.number,
                test=trial.status,
                bilan=trial.category,
                temps_s=trial.metrics.get("temps_s"),
                distance_horizontale_m=trial.metrics.get("distance_horizontale_m"),
                dlz_ecart_centre_m=trial.metrics.get("dlz_ecart_centre_m"),
                dlz_marge_roues_m=trial.metrics.get("dlz_marge_roues_m"),
                cap_roulage_max_deg=trial.metrics.get("cap_roulage_retour_ecart_max_deg"),
                motif=trial.reason,
                erreur_analyse=trial.analysis_error,
                journal=os.path.relpath(trial.directory / "pytest.log", output),
                trace=os.path.relpath(trial.trace, output) if trial.trace else None,
            )
        )
    write_csv(output / "essais.csv", rows)
    summaries = [summary(profile, group) for profile, group in groups.items()]
    baseline = summaries[0]["temps_median_s"]
    for row in summaries:
        duration = row["temps_median_s"]
        row["ecart_mediane_vs_premier_s"] = duration - baseline if baseline and duration else None
        print(f"{row['profil']} · {row['valides']}/{row['essais']} validés", end="")
        if row["valides"]:
            print(f" · médiane {row['temps_median_s']:.2f} s · moyenne {row['temps_moyen_s']:.2f} s", end="")
        if baseline and duration and row is not summaries[0]:
            print(f" · {duration - baseline:+.2f} s par rapport au premier profil", end="")
        print()
    write_csv(output / "synthese.csv", summaries)
    plot_summary(groups, output)
    results = {trial.label: trial.result for trial in trials if trial.result}
    if results:
        save_results(results, output)
