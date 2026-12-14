import streamlit as st
import subprocess
import csv
import math
import os
import random

st.set_page_config(page_title="Reconstruction d'Accident", layout="wide")
st.title("🚗 Système de Reconstruction d'Accident")

# ==== 1. NOMBRE DE VÉHICULES ET CONFIGURATION ====
st.header("1. Scénario")

nb_vehicules = st.radio("Nombre de véhicules impliqués", [1, 2, 3], index=1, horizontal=True)

vehicules_saisie = []
cols = st.columns(nb_vehicules)
for n in range(nb_vehicules):
    with cols[n]:
        st.markdown(f"**Véhicule {n}**")
        px = st.number_input(f"Position X initiale (m)", value=-3.0 if n == 0 else 0.0, key=f"px{n}")
        py = st.number_input(f"Position Y initiale (m)", value=0.0 if n == 0 else -3.0, key=f"py{n}")
        angle = st.number_input(f"Angle de trajectoire (°, 0=Est, 90=Nord)", value=0.0 if n == 0 else 90.0, key=f"angle{n}")
        vitesse = st.number_input(f"Vitesse (m/s)", min_value=0.0, max_value=30.0, value=3.0, step=0.5, key=f"v{n}")
        vehicules_saisie.append({"pos": (px, py), "angle": angle, "vitesse": vitesse})

avec_obstacle = st.checkbox("Ajouter un obstacle fixe (poteau, arbre, mur...)")
obstacle_pos = None
obstacle_label = ""
if avec_obstacle:
    col_o1, col_o2, col_o3 = st.columns(3)
    with col_o1:
        ox = st.number_input("Position X de l'obstacle (m)", value=2.0)
    with col_o2:
        oy = st.number_input("Position Y de l'obstacle (m)", value=0.0)
    with col_o3:
        obstacle_label = st.text_input("Description de l'obstacle", value="Poteau")
    obstacle_pos = (ox, oy)

meteo = st.selectbox("Météo", ["sec", "pluie", "verglas"])
friction_map = {"sec": 0.9, "pluie": 0.4, "verglas": 0.1}
friction = friction_map[meteo]

restitution = st.slider("Coefficient de restitution (absorption d'énergie au choc)", 0.0, 1.0, 0.2, 0.05)

probleme_env = st.checkbox("Problème d'infrastructure/environnement ?")
description_env = ""
if probleme_env:
    description_env = st.text_input("Décrire le problème")

st.divider()

# ==== 2. CONFIGURATION DES RÈGLES DE FAUTE ====
st.header("2. Règles de détermination de la faute")

with st.expander("Configurer les règles et leurs poids"):
    col_r1, col_r2 = st.columns(2)
    with col_r1:
        actif_priorite = st.checkbox(
            "Règle : Priorité au point de conflit",
            value=(nb_vehicules == 2 and not avec_obstacle),
            help="Pertinente pour une intersection à trajectoires sécantes. À désactiver pour un choc arrière/frontal ou un obstacle fixe.")
        poids_priorite = st.number_input("Poids priorité", 0, 100, 50, disabled=not actif_priorite)

        actif_vitesse = st.checkbox("Règle : Vitesse excessive", value=True)
        poids_vitesse = st.number_input("Poids vitesse", 0, 100, 15, disabled=not actif_vitesse)
        vitesse_limite = st.number_input("Vitesse limite légale (m/s)", 0.0, 50.0, 5.0, disabled=not actif_vitesse)

    with col_r2:
        actif_freinage = st.checkbox("Règle : Freinage insuffisant", value=True)
        poids_freinage = st.number_input("Poids freinage", 0, 100, 35, disabled=not actif_freinage)

        actif_infra = st.checkbox("Règle : Infrastructure", value=probleme_env)
        poids_infra = st.number_input("Poids infrastructure", 0, 100, 20, disabled=not actif_infra)

regles = {
    "priorite": {"actif": actif_priorite, "poids": poids_priorite},
    "vitesse": {"actif": actif_vitesse, "poids": poids_vitesse, "limite": vitesse_limite},
    "freinage": {"actif": actif_freinage, "poids": poids_freinage},
    "infra": {"actif": actif_infra, "poids": poids_infra},
}

st.divider()

# ==== 3. ACTIONS ====
st.header("3. Actions")

col_a, col_b, col_c, col_d = st.columns(4)
with col_a:
    lancer_sim = st.button("🎬 Lancer simulation (calcul)")
with col_b:
    voir_3d = st.button("👁️ Voir en 3D")
with col_c:
    monte_carlo_btn = st.button("🎲 Monte Carlo")
with col_d:
    visualiser_btn = st.button("📊 Visualisation 2D")

st.divider()
st.header("4. Résultats")


def sauvegarder_parametres():
    # Transmet la configuration complète (N véhicules + obstacle) à test_pybullet.py
    # via un fichier JSON, pour que la vue 3D reste cohérente avec le calcul headless.
    import json
    config = {
        "meteo": meteo,
        "restitution": restitution,
        "description_env": description_env,
        "vehicules": vehicules_saisie,
        "obstacle": {"pos": obstacle_pos, "label": obstacle_label} if avec_obstacle else None,
    }
    with open("parametres_simulation.json", "w", encoding="utf-8") as f:
        json.dump(config, f)


def vitesse_depuis_angle(vitesse, angle_degres):
    rad = math.radians(angle_degres)
    return vitesse * math.cos(rad), vitesse * math.sin(rad)


def simuler_accident_headless(vehicules, obstacle, friction, restitution, nb_steps=1500):
    import pybullet as p
    import pybullet_data

    physicsClient = p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.8)
    planeId = p.loadURDF("plane.urdf")
    p.changeDynamics(planeId, -1, lateralFriction=friction)

    def create_car(x, y):
        halfExtents = [0.4, 0.2, 0.15]
        collisionShape = p.createCollisionShape(p.GEOM_BOX, halfExtents=halfExtents)
        visualShape = p.createVisualShape(p.GEOM_BOX, halfExtents=halfExtents)
        carId = p.createMultiBody(baseMass=1, baseCollisionShapeIndex=collisionShape,
                                   baseVisualShapeIndex=visualShape, basePosition=[x, y, 0.15])
        p.changeDynamics(carId, -1, lateralFriction=friction, restitution=restitution)
        return carId

    def create_obstacle(x, y):
        halfExtents = [0.15, 0.15, 0.5]
        collisionShape = p.createCollisionShape(p.GEOM_BOX, halfExtents=halfExtents)
        visualShape = p.createVisualShape(p.GEOM_BOX, halfExtents=halfExtents)
        return p.createMultiBody(baseMass=0, baseCollisionShapeIndex=collisionShape,
                                  baseVisualShapeIndex=visualShape, basePosition=[x, y, 0.5])

    corps = []
    for v in vehicules:
        vx, vy = vitesse_depuis_angle(v["vitesse"], v["angle"])
        carId = create_car(v["pos"][0], v["pos"][1])
        p.resetBaseVelocity(carId, linearVelocity=[vx, vy, 0])
        corps.append({"id": carId, "vx": vx, "vy": vy})

    obstacle_id = None
    if obstacle is not None:
        obstacle_id = create_obstacle(obstacle[0], obstacle[1])

    collision_info = None  # (type, a, b, pos1, vel1, pos2, vel2, impact_point)

    for i in range(nb_steps):
        p.stepSimulation()
        if collision_info is None:
            for v in corps:
                p.resetBaseVelocity(v["id"], linearVelocity=[v["vx"], v["vy"], 0])

        if collision_info is None:
            for a in range(len(corps)):
                for b in range(a + 1, len(corps)):
                    contacts = p.getContactPoints(corps[a]["id"], corps[b]["id"])
                    if contacts:
                        pos_a, _ = p.getBasePositionAndOrientation(corps[a]["id"])
                        vel_a, _ = p.getBaseVelocity(corps[a]["id"])
                        pos_b, _ = p.getBasePositionAndOrientation(corps[b]["id"])
                        vel_b, _ = p.getBaseVelocity(corps[b]["id"])
                        collision_info = ("vehicule_vehicule", a, b, pos_a, vel_a, pos_b, vel_b, contacts[0][5])
            if collision_info is None and obstacle_id is not None:
                for a in range(len(corps)):
                    contacts = p.getContactPoints(corps[a]["id"], obstacle_id)
                    if contacts:
                        pos_a, _ = p.getBasePositionAndOrientation(corps[a]["id"])
                        vel_a, _ = p.getBaseVelocity(corps[a]["id"])
                        collision_info = ("vehicule_obstacle", a, None, pos_a, vel_a, None, None, contacts[0][5])

    p.disconnect()
    return collision_info


def analyser_faute(collision_info, friction, regles, condition_infra, g=9.8):
    if collision_info is None:
        return None

    type_choc, idx_a, idx_b, pos_a, vel_a, pos_b, vel_b, impact_point = collision_info
    point_conflit = (impact_point[0], impact_point[1])

    v_a = abs(vel_a[0]) + abs(vel_a[1])
    dist_a = math.dist((pos_a[0], pos_a[1]), point_conflit)
    freinage_a = (v_a ** 2) / (2 * friction * g)

    raisons = []
    score_a, score_infra = 0, 0

    if type_choc == "vehicule_vehicule":
        v_b = abs(vel_b[0]) + abs(vel_b[1])
        dist_b = math.dist((pos_b[0], pos_b[1]), point_conflit)
        freinage_b = (v_b ** 2) / (2 * friction * g)
        score_b = 0

        if regles["priorite"]["actif"]:
            poids = regles["priorite"]["poids"]
            if dist_a < dist_b:
                score_b += poids
                raisons.append(f"Véhicule {idx_b} arrive après véhicule {idx_a} (non-respect priorité, poids {poids})")
            else:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} arrive après véhicule {idx_b} (non-respect priorité, poids {poids})")

        if regles["vitesse"]["actif"]:
            poids = regles["vitesse"]["poids"]
            limite = regles["vitesse"]["limite"]
            if v_a > limite:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} dépasse la limite de vitesse (poids {poids})")
            if v_b > limite:
                score_b += poids
                raisons.append(f"Véhicule {idx_b} dépasse la limite de vitesse (poids {poids})")

        if regles["freinage"]["actif"]:
            poids = regles["freinage"]["poids"]
            if freinage_a > dist_a:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} : distance de freinage insuffisante (poids {poids})")
            if freinage_b > dist_b:
                score_b += poids
                raisons.append(f"Véhicule {idx_b} : distance de freinage insuffisante (poids {poids})")

        if regles["infra"]["actif"] and condition_infra:
            poids = regles["infra"]["poids"]
            score_infra += poids
            raisons.append(f"Infrastructure : {condition_infra} (poids {poids})")

        total = max(score_a + score_b + score_infra, 1)
        return {
            "type": type_choc, "idx_a": idx_a, "idx_b": idx_b,
            "v_a": v_a, "v_b": v_b, "dist_a": dist_a, "dist_b": dist_b,
            "freinage_a": freinage_a, "freinage_b": freinage_b,
            "pct_a": (score_a / total) * 100, "pct_b": (score_b / total) * 100,
            "pct_infra": (score_infra / total) * 100, "raisons": raisons,
        }

    else:  # vehicule_obstacle
        if regles["vitesse"]["actif"]:
            poids = regles["vitesse"]["poids"]
            limite = regles["vitesse"]["limite"]
            if v_a > limite:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} dépasse la limite de vitesse (poids {poids})")

        if regles["freinage"]["actif"]:
            poids = regles["freinage"]["poids"]
            if freinage_a > dist_a:
                score_a += poids
                raisons.append(f"Véhicule {idx_a} : distance de freinage insuffisante (poids {poids})")

        if regles["infra"]["actif"] and condition_infra:
            poids = regles["infra"]["poids"]
            score_infra += poids
            raisons.append(f"Infrastructure : {condition_infra} (poids {poids})")

        total = score_a + score_infra
        pct_a = (score_a / total * 100) if total > 0 else 100.0
        pct_infra = (score_infra / total * 100) if total > 0 else 0.0
        if not raisons:
            raisons.append("Aucun facteur aggravant identifié (vitesse et freinage conformes)")

        return {
            "type": type_choc, "idx_a": idx_a, "idx_b": None,
            "v_a": v_a, "v_b": None, "dist_a": dist_a, "dist_b": None,
            "freinage_a": freinage_a, "freinage_b": None,
            "pct_a": pct_a, "pct_b": None, "pct_infra": pct_infra, "raisons": raisons,
        }


def generer_rapport_detaille(resultat, meteo, friction, restitution, condition_infra):
    r = f"""
=================================================================
RAPPORT DE RECONSTRUCTION D'ACCIDENT
=================================================================

1. CONDITIONS DE LA SIMULATION
-------------------------------
Météo : {meteo}
Coefficient de friction : {friction}
Coefficient de restitution : {restitution}
Type de choc : {resultat['type']}
Problème d'infrastructure signalé : {condition_infra if condition_infra else "Aucun"}

2. DONNÉES AU MOMENT DE LA COLLISION
-------------------------------------
Véhicule {resultat['idx_a']} :
  - Vitesse à l'impact : {resultat['v_a']:.2f} m/s
  - Distance au point d'impact : {resultat['dist_a']:.2f} m
  - Distance de freinage nécessaire : {resultat['freinage_a']:.2f} m
"""
    if resultat["type"] == "vehicule_vehicule":
        r += f"""
Véhicule {resultat['idx_b']} :
  - Vitesse à l'impact : {resultat['v_b']:.2f} m/s
  - Distance au point d'impact : {resultat['dist_b']:.2f} m
  - Distance de freinage nécessaire : {resultat['freinage_b']:.2f} m
"""
    r += "\n3. FACTEURS DE RESPONSABILITÉ RETENUS\n---------------------------------------\n"
    for raison in resultat["raisons"]:
        r += f"  - {raison}\n"

    r += f"\n4. VERDICT FINAL\n-----------------\nResponsabilité Véhicule {resultat['idx_a']} : {resultat['pct_a']:.1f}%\n"
    if resultat["type"] == "vehicule_vehicule":
        r += f"Responsabilité Véhicule {resultat['idx_b']} : {resultat['pct_b']:.1f}%\n"
    if resultat["pct_infra"] > 0:
        r += f"Responsabilité Infrastructure/Environnement : {resultat['pct_infra']:.1f}%\n"
    r += "\n=================================================================\n"
    return r


def generer_excel(resultat, meteo):
    nom_fichier = "rapport_accident.csv"
    with open(nom_fichier, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f, delimiter=";")
        writer.writerow(["Paramètre", "Valeur"])
        writer.writerow(["Météo", meteo])
        writer.writerow(["Type de choc", resultat["type"]])
        writer.writerow([f"Vitesse à l'impact V{resultat['idx_a']} (m/s)", f"{resultat['v_a']:.2f}"])
        writer.writerow([f"Freinage nécessaire V{resultat['idx_a']} (m)", f"{resultat['freinage_a']:.2f}"])
        writer.writerow([f"Responsabilité V{resultat['idx_a']} (%)", f"{resultat['pct_a']:.1f}"])
        if resultat["type"] == "vehicule_vehicule":
            writer.writerow([f"Vitesse à l'impact V{resultat['idx_b']} (m/s)", f"{resultat['v_b']:.2f}"])
            writer.writerow([f"Freinage nécessaire V{resultat['idx_b']} (m)", f"{resultat['freinage_b']:.2f}"])
            writer.writerow([f"Responsabilité V{resultat['idx_b']} (%)", f"{resultat['pct_b']:.1f}"])
        writer.writerow(["Responsabilité Infrastructure (%)", f"{resultat['pct_infra']:.1f}"])
        writer.writerow([])
        writer.writerow(["Facteurs retenus"])
        for r in resultat["raisons"]:
            writer.writerow([r])
    return nom_fichier


if lancer_sim:
    sauvegarder_parametres()
    obstacle_tuple = obstacle_pos if avec_obstacle else None

    with st.spinner("Simulation et analyse en cours..."):
        collision_info = simuler_accident_headless(vehicules_saisie, obstacle_tuple, friction, restitution)
        resultat = analyser_faute(collision_info, friction, regles, description_env)

    if resultat is None:
        st.warning("Aucune collision détectée avec ces paramètres.")
    else:
        st.success("Analyse terminée")
        if resultat["type"] == "vehicule_vehicule":
            col_res1, col_res2 = st.columns(2)
            with col_res1:
                st.metric(f"Responsabilité Véhicule {resultat['idx_a']}", f"{resultat['pct_a']:.1f}%")
                st.write(f"Vitesse à l'impact : {resultat['v_a']:.2f} m/s")
                st.write(f"Freinage nécessaire : {resultat['freinage_a']:.2f} m (dispo : {resultat['dist_a']:.2f} m)")
            with col_res2:
                st.metric(f"Responsabilité Véhicule {resultat['idx_b']}", f"{resultat['pct_b']:.1f}%")
                st.write(f"Vitesse à l'impact : {resultat['v_b']:.2f} m/s")
                st.write(f"Freinage nécessaire : {resultat['freinage_b']:.2f} m (dispo : {resultat['dist_b']:.2f} m)")
        else:
            st.metric(f"Responsabilité Véhicule {resultat['idx_a']} (choc contre obstacle)", f"{resultat['pct_a']:.1f}%")
            st.write(f"Vitesse à l'impact : {resultat['v_a']:.2f} m/s")
            st.write(f"Freinage nécessaire : {resultat['freinage_a']:.2f} m (dispo : {resultat['dist_a']:.2f} m)")

        if resultat["pct_infra"] > 0:
            st.metric("Responsabilité Infrastructure", f"{resultat['pct_infra']:.1f}%")

        st.write("**Facteurs retenus :**")
        for r in resultat["raisons"]:
            st.write(f"- {r}")

        rapport_txt = generer_rapport_detaille(resultat, meteo, friction, restitution, description_env)
        fichier_excel = generer_excel(resultat, meteo)

        col_dl1, col_dl2 = st.columns(2)
        with col_dl1:
            st.download_button("📄 Télécharger le rapport détaillé (TXT)", rapport_txt, file_name="rapport_accident.txt")
        with col_dl2:
            with open(fichier_excel, "rb") as f:
                st.download_button("📊 Télécharger le fichier Excel/CSV", f, file_name="rapport_accident.csv")

if voir_3d:
    sauvegarder_parametres()
    script_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_pybullet.py")
    dossier_travail = os.path.dirname(script_path)
    try:
        processus = subprocess.Popen(
            ["py", "-3.12", script_path],
            cwd=dossier_travail,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        st.info("Ouverture de la fenêtre 3D en cours (regarde ta barre des tâches Windows)...")
        # Vérifie très vite si le processus a déjà planté au démarrage
        import time as _time
        _time.sleep(1.5)
        if processus.poll() is not None:
            sortie_erreur = processus.stderr.read().decode(errors="ignore")
            st.error("La fenêtre 3D n'a pas pu s'ouvrir. Détail de l'erreur :")
            st.code(sortie_erreur or "Aucun message d'erreur renvoyé.")
    except FileNotFoundError as e:
        st.error(f"Impossible de lancer py -3.12 ou de trouver test_pybullet.py : {e}")

if monte_carlo_btn:
    obstacle_tuple = obstacle_pos if avec_obstacle else None
    st.write("Lancement de 30 simulations Monte Carlo...")
    progress = st.progress(0)
    pcts_a, pcts_b = [], []
    nb_collisions = 0
    nb_sim = 30

    for i in range(nb_sim):
        vehicules_variantes = []
        for v in vehicules_saisie:
            v2 = dict(v)
            v2["vitesse"] = v["vitesse"] * random.uniform(0.95, 1.05)
            vehicules_variantes.append(v2)

        collision_info = simuler_accident_headless(vehicules_variantes, obstacle_tuple, friction, restitution)
        resultat = analyser_faute(collision_info, friction, regles, description_env)
        if resultat is not None:
            nb_collisions += 1
            pcts_a.append(resultat["pct_a"])
            if resultat["pct_b"] is not None:
                pcts_b.append(resultat["pct_b"])
        progress.progress((i + 1) / nb_sim)

    st.success(f"Terminé : {nb_collisions}/{nb_sim} simulations avec collision ({nb_collisions/nb_sim*100:.0f}%)")
    if pcts_a:
        st.write(f"**Moyenne responsabilité véhicule {0} :** {sum(pcts_a)/len(pcts_a):.1f}%")
    if pcts_b:
        st.write(f"**Moyenne responsabilité véhicule {1} :** {sum(pcts_b)/len(pcts_b):.1f}%")

if visualiser_btn:
    nom_csv = f"accident_data_{meteo}.csv"
    if os.path.exists(nom_csv):
        subprocess.run(["py", "-3.12", "visualisation.py"])
        nom_image = f"accident_data_{meteo}_visualisation.png"
        if os.path.exists(nom_image):
            st.image(nom_image)
    else:
        st.warning("Aucune donnée trouvée. Clique d'abord sur 'Voir en 3D' pour générer les données (2 véhicules uniquement).")