import csv
import re
import matplotlib.pyplot as plt
import matplotlib.patches as patches

COULEURS = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b"]


def detecter_nb_vehicules(fieldnames):
    indices = set()
    for nom in fieldnames:
        m = re.match(r"car(\d+)_x", nom)
        if m:
            indices.add(int(m.group(1)))
    return sorted(indices)


def visualiser_accident(fichier_csv, obstacles_config=None, largeur_voie=3.0):
    """
    obstacles_config (optionnel) : liste de dicts {"pos": (x, y), "label": "Poteau"}
    à fournir manuellement si la simulation en comportait, car les obstacles fixes
    ne sont pas journalisés dans le CSV (ils ne bougent jamais).
    """
    if obstacles_config is None:
        obstacles_config = []

    with open(fichier_csv, "r") as f:
        rows = list(csv.DictReader(f))

    indices_vehicules = detecter_nb_vehicules(rows[0].keys())
    meteo = rows[0]["meteo"]

    trajectoires = {}
    for idx in indices_vehicules:
        xs = [float(r[f"car{idx}_x"]) for r in rows]
        ys = [float(r[f"car{idx}_y"]) for r in rows]
        trajectoires[idx] = (xs, ys)

    collision_step = None
    impact_x, impact_y = None, None
    collision_a, collision_b = None, None
    for i, row in enumerate(rows):
        if row["collision"] == "True":
            collision_step = i
            impact_x = float(row["impact_x"])
            impact_y = float(row["impact_y"])
            collision_a = row.get("collision_a", "")
            collision_b = row.get("collision_b", "")
            break

    longueur, largeur = 0.8, 0.4

    plt.style.use("seaborn-v0_8-whitegrid")
    fig, ax = plt.subplots(figsize=(9, 9))
    fig.patch.set_facecolor("white")

    # Zone d'intersection (repère visuel générique)
    ax.add_patch(patches.Rectangle((-largeur_voie / 2, -largeur_voie / 2), largeur_voie, largeur_voie,
                 color="lightgray", alpha=0.35, zorder=0, label="Zone du carrefour"))

    # Trajectoires de tous les véhicules détectés
    for n, idx in enumerate(indices_vehicules):
        couleur = COULEURS[n % len(COULEURS)]
        xs, ys = trajectoires[idx]
        ax.plot(xs, ys, color=couleur, linewidth=2.2, label=f"Trajectoire Véhicule {idx-1}", zorder=2)
        ax.scatter(xs[0], ys[0], color=couleur, marker="o", s=90, edgecolor="black", linewidth=1.2, zorder=5)
        ax.scatter(xs[-1], ys[-1], color=couleur, marker="s", s=80, edgecolor="black", linewidth=1, zorder=5)

        # Silhouette réelle au moment du choc, uniquement pour les véhicules impliqués
        if collision_step is not None:
            impliques = str(collision_a) in (str(idx - 1), f"obstacle_{idx-1}") or str(collision_b) in (str(idx - 1), f"obstacle_{idx-1}")
            cx, cy = xs[collision_step], ys[collision_step]
            rect = patches.Rectangle((cx - longueur / 2, cy - largeur / 2), longueur, largeur,
                                       linewidth=1.3, edgecolor="black", facecolor=couleur, alpha=0.55, zorder=4)
            ax.add_patch(rect)

    # Obstacles fixes (fournis manuellement, car absents du CSV)
    for obs in obstacles_config:
        ox, oy = obs["pos"]
        ax.scatter(ox, oy, color="black", marker="^", s=200, zorder=6, label=obs.get("label", "Obstacle"))

    # Point d'impact réel
    if collision_step is not None:
        ax.scatter(impact_x, impact_y, color="#ff7f0e", marker="X", s=280,
                   edgecolor="black", linewidth=1.5, zorder=7, label="Point d'impact réel")

    ax.set_xlabel("Position X (m)", fontsize=12)
    ax.set_ylabel("Position Y (m)", fontsize=12)
    titre_type = "collision multi-véhicules" if len(indices_vehicules) > 2 else "reconstruction d'accident"
    ax.set_title(f"Simulation — {titre_type} (météo : {meteo})", fontsize=14, fontweight="bold", pad=15)

    handles, labels = ax.get_legend_handles_labels()
    # dédoublonne la légende (les points départ/arrêt ne sont pas labellisés pour rester lisible)
    seen = set()
    handles_u, labels_u = [], []
    for h, l in zip(handles, labels):
        if l not in seen:
            seen.add(l)
            handles_u.append(h)
            labels_u.append(l)
    ax.legend(handles_u, labels_u, loc="upper left", fontsize=9, framealpha=0.95)

    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)

    if collision_step is not None:
        marge = 2.5
        tous_x = [x for idx in indices_vehicules for x in trajectoires[idx][0]] + [o["pos"][0] for o in obstacles_config]
        tous_y = [y for idx in indices_vehicules for y in trajectoires[idx][1]] + [o["pos"][1] for o in obstacles_config]
        ax.set_xlim(min(tous_x) - marge, max(tous_x) + marge)
        ax.set_ylim(min(tous_y) - marge, max(tous_y) + marge)

    nom_sortie = fichier_csv.replace(".csv", "_visualisation.png")
    plt.tight_layout()
    plt.savefig(nom_sortie, dpi=150, bbox_inches="tight")
    print(f"Visualisation sauvegardée dans {nom_sortie}")
    plt.show()


if __name__ == "__main__":
    import os

    meteo = "sec"
    if os.path.exists("parametres_simulation.txt"):
        with open("parametres_simulation.txt", "r") as f:
            lignes = f.read().splitlines()
            meteo = lignes[2]

    # Si ta simulation comportait un obstacle, décris-le ici pour qu'il apparaisse
    # sur le graphique (adapte les coordonnées à ton scénario) :
    obstacles = [
        # {"pos": (2, 0), "label": "Poteau électrique"},
    ]

    visualiser_accident(f"accident_data_{meteo}.csv", obstacles_config=obstacles)