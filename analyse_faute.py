import csv
import math
import re

REGLES_PAR_DEFAUT = {
    "priorite": {"actif": True, "poids": 50},
    "vitesse_excessive": {"actif": True, "poids": 15, "vitesse_limite": 5.0},
    "freinage_insuffisant": {"actif": True, "poids": 35},
    "infrastructure": {"actif": False, "poids": 20},
}


def demander_regles():
    print("=== Configuration des règles ===")
    choix = input("Utiliser les règles par défaut ? (o/n) : ").strip().lower()
    if choix == "o":
        return REGLES_PAR_DEFAUT, None

    regles = {}
    for nom in ["priorite", "vitesse_excessive", "freinage_insuffisant", "infrastructure"]:
        actif = input(f"Activer la règle '{nom}' ? (o/n) : ").strip().lower() == "o"
        poids = int(input(f"Poids pour '{nom}' (0-100) : ")) if actif else 0
        regles[nom] = {"actif": actif, "poids": poids}
        if nom == "vitesse_excessive" and actif:
            regles[nom]["vitesse_limite"] = float(input("Vitesse limite (m/s) : "))

    condition_infra = None
    if regles["infrastructure"]["actif"]:
        condition_infra = input("Décrire le problème d'infrastructure : ").strip()

    return regles, condition_infra


def detecter_nb_vehicules(fieldnames):
    """Détecte automatiquement combien de véhicules sont présents dans le CSV
    en cherchant les colonnes carN_x."""
    indices = set()
    for nom in fieldnames:
        m = re.match(r"car(\d+)_x", nom)
        if m:
            indices.add(int(m.group(1)))
    return sorted(indices)


def analyser_accident(fichier_csv, regles=None, condition_infrastructure=None, g=9.8):
    if regles is None:
        regles = REGLES_PAR_DEFAUT

    with open(fichier_csv, "r") as f:
        rows = list(csv.DictReader(f))

    indices_vehicules = detecter_nb_vehicules(rows[0].keys())
    nb_vehicules = len(indices_vehicules)

    collision_step = None
    for i, row in enumerate(rows):
        if row["collision"] == "True":
            collision_step = i
            break

    if collision_step is None:
        print(f"Aucune collision détectée dans {fichier_csv}")
        return

    avant_choc = rows[collision_step - 1] if collision_step > 0 else rows[0]
    meteo = avant_choc["meteo"]
    friction_map = {"sec": 0.9, "pluie": 0.4, "verglas": 0.1}
    friction = friction_map.get(meteo, 0.7)

    # Identifie les deux entités réellement impliquées dans CE choc précis
    # (indices de véhicules, ou "obstacle_N")
    a_brut = rows[collision_step].get("collision_a", "")
    b_brut = rows[collision_step].get("collision_b", "")

    def est_obstacle(val):
        return isinstance(val, str) and val.startswith("obstacle")

    est_choc_contre_obstacle = est_obstacle(str(a_brut)) or est_obstacle(str(b_brut))

    # Point de conflit = le vrai point d'impact (généralise le cas où ce n'était
    # pas forcément (0,0), ex : choc arrière, obstacle hors intersection)
    impact_x = float(rows[collision_step]["impact_x"])
    impact_y = float(rows[collision_step]["impact_y"])
    point_conflit = (impact_x, impact_y)

    print(f"\n=== ANALYSE: {fichier_csv} (météo: {meteo}, friction: {friction}) ===")
    print(f"Véhicules détectés dans la simulation : {nb_vehicules}")
    print(f"Collision au step {collision_step} — point d'impact ({impact_x:.2f}, {impact_y:.2f})")

    # ---- Cas 1 : collision entre deux véhicules ----
    if not est_choc_contre_obstacle:
        idx_a = int(a_brut)
        idx_b = int(b_brut)

        def infos_vehicule(idx):
            vx = float(avant_choc[f"car{idx+1}_vx"])
            vy = float(avant_choc[f"car{idx+1}_vy"])
            x = float(avant_choc[f"car{idx+1}_x"])
            y = float(avant_choc[f"car{idx+1}_y"])
            v = abs(vx) + abs(vy)
            dist = math.dist((x, y), point_conflit)
            freinage = (v ** 2) / (2 * friction * g)
            return v, dist, freinage

        v_a, dist_a, freinage_a = infos_vehicule(idx_a)
        v_b, dist_b, freinage_b = infos_vehicule(idx_b)

        print(f"Véhicule {idx_a} — vitesse: {v_a:.2f} m/s, distance à l'impact: {dist_a:.2f} m, freinage nécessaire: {freinage_a:.2f} m")
        print(f"Véhicule {idx_b} — vitesse: {v_b:.2f} m/s, distance à l'impact: {dist_b:.2f} m, freinage nécessaire: {freinage_b:.2f} m")

        score_a, score_b, score_infra = 0, 0, 0
        raisons = []

        if regles["priorite"]["actif"]:
            poids = regles["priorite"]["poids"]
            # Cette règle est pertinente pour un scénario d'intersection (trajectoires
            # sécantes) : le véhicule arrivé en second au point de conflit est en tort.
            # Pour un choc arrière ou frontal, il est recommandé de désactiver cette
            # règle et de s'appuyer sur les critères de vitesse/freinage ci-dessous.
            if dist_a < dist_b:
                score_b += poids
                raisons.append(f"Véhicule {idx_b} arrive après véhicule {idx_a} (non-respect priorité, poids {poids})")
            else:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} arrive après véhicule {idx_b} (non-respect priorité, poids {poids})")

        if regles["vitesse_excessive"]["actif"]:
            poids = regles["vitesse_excessive"]["poids"]
            limite = regles["vitesse_excessive"].get("vitesse_limite", 5.0)
            if v_a > limite:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} dépasse la limite de vitesse (poids {poids})")
            if v_b > limite:
                score_b += poids
                raisons.append(f"Véhicule {idx_b} dépasse la limite de vitesse (poids {poids})")

        if regles["freinage_insuffisant"]["actif"]:
            poids = regles["freinage_insuffisant"]["poids"]
            if freinage_a > dist_a:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} : distance de freinage insuffisante (poids {poids})")
            if freinage_b > dist_b:
                score_b += poids
                raisons.append(f"Véhicule {idx_b} : distance de freinage insuffisante (poids {poids})")

        if regles["infrastructure"]["actif"] and condition_infrastructure:
            poids = regles["infrastructure"]["poids"]
            score_infra += poids
            raisons.append(f"Infrastructure : {condition_infrastructure} (poids {poids})")

        total = max(score_a + score_b + score_infra, 1)
        pct_a = (score_a / total) * 100
        pct_b = (score_b / total) * 100
        pct_infra = (score_infra / total) * 100

        print("\nFacteurs retenus :")
        for r in raisons:
            print(f"  - {r}")
        print(f"\nResponsabilité Véhicule {idx_a} : {pct_a:.1f}%")
        print(f"Responsabilité Véhicule {idx_b} : {pct_b:.1f}%")
        if pct_infra > 0:
            print(f"Responsabilité Infrastructure/Environnement : {pct_infra:.1f}%")

    # ---- Cas 2 : collision véhicule contre obstacle fixe ----
    else:
        idx_vehicule = int(a_brut) if not est_obstacle(str(a_brut)) else int(b_brut)
        vx = float(avant_choc[f"car{idx_vehicule+1}_vx"])
        vy = float(avant_choc[f"car{idx_vehicule+1}_vy"])
        x = float(avant_choc[f"car{idx_vehicule+1}_x"])
        y = float(avant_choc[f"car{idx_vehicule+1}_y"])
        v = abs(vx) + abs(vy)
        dist = math.dist((x, y), point_conflit)
        freinage = (v ** 2) / (2 * friction * g)

        print(f"Véhicule {idx_vehicule} (seul impliqué) — vitesse: {v:.2f} m/s, distance à l'obstacle: {dist:.2f} m, freinage nécessaire: {freinage:.2f} m")

        score_vehicule, score_infra = 0, 0
        raisons = []

        if regles["vitesse_excessive"]["actif"]:
            poids = regles["vitesse_excessive"]["poids"]
            limite = regles["vitesse_excessive"].get("vitesse_limite", 5.0)
            if v > limite:
                score_vehicule += poids
                raisons.append(f"Véhicule {idx_vehicule} dépasse la limite de vitesse (poids {poids})")

        if regles["freinage_insuffisant"]["actif"]:
            poids = regles["freinage_insuffisant"]["poids"]
            if freinage > dist:
                score_vehicule += poids
                raisons.append(f"Véhicule {idx_vehicule} : distance de freinage insuffisante (poids {poids})")

        if regles["infrastructure"]["actif"] and condition_infrastructure:
            poids = regles["infrastructure"]["poids"]
            score_infra += poids
            raisons.append(f"Infrastructure : {condition_infrastructure} (poids {poids})")

        # Sans autre véhicule en cause, le solde de responsabilité non attribué
        # à un facteur externe explicite revient par défaut au conducteur (perte
        # de contrôle), sauf si un poids infrastructure a été explicitement retenu.
        total = max(score_vehicule + score_infra, 1)
        pct_vehicule = (score_vehicule / total) * 100 if score_vehicule + score_infra > 0 else 100.0
        pct_infra = (score_infra / total) * 100 if score_vehicule + score_infra > 0 else 0.0

        print("\nFacteurs retenus :")
        if raisons:
            for r in raisons:
                print(f"  - {r}")
        else:
            print("  - Aucun facteur aggravant identifié (vitesse et freinage conformes)")
        print(f"\nResponsabilité Véhicule {idx_vehicule} : {pct_vehicule:.1f}%")
        if pct_infra > 0:
            print(f"Responsabilité Infrastructure/Environnement : {pct_infra:.1f}%")

    print()


if __name__ == "__main__":
    import os

    meteo = "sec"
    if os.path.exists("parametres_simulation.txt"):
        with open("parametres_simulation.txt", "r") as f:
            lignes = f.read().splitlines()
            meteo = lignes[2]

    regles_choisies, condition_infra = demander_regles()
    analyser_accident(f"accident_data_{meteo}.csv", regles_choisies, condition_infra)