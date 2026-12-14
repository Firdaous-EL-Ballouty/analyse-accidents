import pybullet as p
import pybullet_data
import time
import csv
import math
import os
import json

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.8)

chemin_sedan = r"C:\Firdaous\Study\EnsaT\stage pfa\work\assets\car_kit\Models\OBJ format\sedan.obj"
chemin_suv = r"C:\Firdaous\Study\EnsaT\stage pfa\work\assets\car_kit\Models\OBJ format\suv.obj"

# ==== PARAMÈTRES DE SCÉNARIO ====
if os.path.exists("parametres_simulation.json"):
    with open("parametres_simulation.json", "r", encoding="utf-8") as f:
        config = json.load(f)
    meteo = config["meteo"]
    restitution = config["restitution"]
    description_env = config["description_env"]
    vehicules_config_json = [
        {"pos": tuple(v["pos"]), "angle": v["angle"], "vitesse": v["vitesse"],
         "modele": chemin_sedan if i % 2 == 0 else chemin_suv}
        for i, v in enumerate(config["vehicules"])
    ]
    obstacle_json = config["obstacle"]  # None, ou {"pos": [x, y], "label": "..."}
else:
    meteo = "sec"
    restitution = 0.2
    description_env = ""
    vehicules_config_json = None
    obstacle_json = None

friction_map = {"sec": 0.9, "pluie": 0.4, "verglas": 0.1}
friction = friction_map[meteo]

# ==== FONCTION UTILITAIRE : VITESSE (vx, vy) À PARTIR D'UN ANGLE ====
def vitesse_depuis_angle(vitesse, angle_degres):
    rad = math.radians(angle_degres)
    return vitesse * math.cos(rad), vitesse * math.sin(rad)

# ==== SCÈNE 3D ====
planeId = p.loadURDF("plane.urdf")
p.changeDynamics(planeId, -1, lateralFriction=friction)
p.changeVisualShape(planeId, -1, rgbaColor=[0.3, 0.3, 0.3, 1])

def create_objet_statique(x, y, chemin_obj, echelle=1.0, rotation=[0, 0, 0], z=0):
    orientation = p.getQuaternionFromEuler(rotation)
    visualShapeId = p.createVisualShape(
        shapeType=p.GEOM_MESH,
        fileName=chemin_obj,
        meshScale=[echelle, echelle, echelle]
    )
    collisionShapeId = p.createCollisionShape(
        shapeType=p.GEOM_MESH,
        fileName=chemin_obj,
        meshScale=[echelle, echelle, echelle]
    )
    objId = p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=collisionShapeId,
        baseVisualShapeIndex=visualShapeId,
        basePosition=[x, y, z],
        baseOrientation=orientation
    )
    return objId

dossier_routes = r"C:\Firdaous\Study\EnsaT\stage pfa\work\assets\city_kit\Models\OBJ format"
dossier_batiments = r"C:\Firdaous\Study\EnsaT\stage pfa\work\assets\city_kit_commercial\Models\OBJ format"

route_croisement = dossier_routes + r"\road-crossroad.obj"
route_droite = dossier_routes + r"\road-side.obj"
poteau = dossier_routes + r"\electricity-pole.obj"

batiments = [
    dossier_batiments + r"\building-j.obj",
    dossier_batiments + r"\building-h.obj",
    dossier_batiments + r"\building-l.obj",
    dossier_batiments + r"\building-i.obj",
]

echelle_route = 3.0
taille_case = 3.0
correction_base = [math.pi/2, 0, 0]

create_objet_statique(0, 0, route_croisement, echelle=echelle_route+0.5, rotation=correction_base)

for i in range(1, 4):
    create_objet_statique(i * taille_case, 0, route_droite, echelle=echelle_route,
                           rotation=[math.pi/2, 0, 0])
    create_objet_statique(-i * taille_case, 0, route_droite, echelle=echelle_route,
                           rotation=[math.pi/2, 0, 0])
    create_objet_statique(0, i * taille_case, route_droite, echelle=echelle_route,
                           rotation=[math.pi/2, 0, math.pi/2])
    create_objet_statique(0, -i * taille_case, route_droite, echelle=echelle_route,
                           rotation=[math.pi/2, 0, math.pi/2])

decalage_batiment = 5.0
create_objet_statique(decalage_batiment, decalage_batiment, batiments[0], echelle=4.0, rotation=correction_base)
create_objet_statique(-decalage_batiment, decalage_batiment, batiments[1], echelle=4.0, rotation=correction_base)
create_objet_statique(decalage_batiment, -decalage_batiment, batiments[2], echelle=4.0, rotation=correction_base)
create_objet_statique(-decalage_batiment, -decalage_batiment, batiments[3], echelle=4.0, rotation=correction_base)

create_objet_statique(4.5, 4.5, poteau, echelle=3.0, rotation=correction_base)
create_objet_statique(-4.5, 4.5, poteau, echelle=3.0, rotation=correction_base)

def create_car(x, y, chemin_obj, friction, restitution, echelle=0.5, rotation_correction=[0, 0, 0]):
    orientation = p.getQuaternionFromEuler(rotation_correction)
    visualShapeId = p.createVisualShape(
        shapeType=p.GEOM_MESH,
        fileName=chemin_obj,
        meshScale=[echelle, echelle, echelle]
    )
    collisionShapeId = p.createCollisionShape(
        shapeType=p.GEOM_MESH,
        fileName=chemin_obj,
        meshScale=[echelle, echelle, echelle]
    )
    carId = p.createMultiBody(
        baseMass=1,
        baseCollisionShapeIndex=collisionShapeId,
        baseVisualShapeIndex=visualShapeId,
        basePosition=[x, y, 0.05],
        baseOrientation=orientation
    )
    p.changeDynamics(carId, -1, lateralFriction=friction, restitution=restitution)
    return carId

# ============================================================
# ==== NIVEAU 2 : CONFIGURATION DES VÉHICULES (1, 2, ou N) ====
# ============================================================
# Si l'interface Streamlit a fourni une configuration (JSON), on l'utilise.
# Sinon, on retombe sur ce scénario par défaut : modifie-le pour tes tests manuels.
if vehicules_config_json is not None:
    vehicules_config = vehicules_config_json
else:
    vehicules_config = [
        {"pos": (-3, 0), "angle": 0,  "vitesse": 3, "modele": chemin_sedan},
        {"pos": (0, -3), "angle": 90, "vitesse": 3, "modele": chemin_suv},
    ]

vehicules = []  # chaque élément : {"id", "vx", "vy"}
for cfg in vehicules_config:
    vx, vy = vitesse_depuis_angle(cfg["vitesse"], cfg["angle"])
    carId = create_car(cfg["pos"][0], cfg["pos"][1], cfg["modele"], friction, restitution,
                        rotation_correction=[math.pi/2, 0, math.radians(cfg["angle"]) + math.pi/2])
    p.resetBaseVelocity(carId, linearVelocity=[vx, vy, 0])
    vehicules.append({"id": carId, "vx": vx, "vy": vy})

# ============================================================
# ==== NIVEAU 3 : OBSTACLES FIXES (optionnel) ====
# ============================================================
if obstacle_json is not None:
    obstacles_config = [
        {"pos": tuple(obstacle_json["pos"]), "chemin": poteau, "echelle": 3.0}
    ]
else:
    obstacles_config = [
        # {"pos": (2, 2), "chemin": poteau, "echelle": 3.0},
    ]

obstacles = []
for obs in obstacles_config:
    obsId = create_objet_statique(obs["pos"][0], obs["pos"][1], obs["chemin"],
                                   echelle=obs.get("echelle", 1.0), rotation=correction_base)
    obstacles.append(obsId)

p.resetDebugVisualizerCamera(cameraDistance=10, cameraYaw=45, cameraPitch=-40, cameraTargetPosition=[0, 0, 0])

# ==== EXTRACTION DE DONNÉES ====
data_log = []
collision_detected = False
paires_en_collision = []  # liste de (indice_a, indice_b_ou_'obstacle_N', point_impact)

for i in range(2000):
    p.stepSimulation()

    if not collision_detected:
        for v in vehicules:
            p.resetBaseVelocity(v["id"], linearVelocity=[v["vx"], v["vy"], 0])

    # ---- Détection des collisions véhicule <-> véhicule ----
    for a in range(len(vehicules)):
        for b in range(a + 1, len(vehicules)):
            deja_enregistree = any(pc[0] == a and pc[1] == b for pc in paires_en_collision)
            if not deja_enregistree:
                contacts = p.getContactPoints(vehicules[a]["id"], vehicules[b]["id"])
                if contacts:
                    collision_detected = True
                    impact_point = contacts[0][5]
                    paires_en_collision.append((a, b, impact_point))
                    print(f"COLLISION véhicule {a} <-> véhicule {b} au step {i}, point {impact_point}")

    # ---- Détection des collisions véhicule <-> obstacle ----
    for a in range(len(vehicules)):
        for obs_index, obs_id in enumerate(obstacles):
            deja_enregistree = any(pc[0] == a and pc[1] == f"obstacle_{obs_index}" for pc in paires_en_collision)
            if not deja_enregistree:
                contacts = p.getContactPoints(vehicules[a]["id"], obs_id)
                if contacts:
                    collision_detected = True
                    impact_point = contacts[0][5]
                    paires_en_collision.append((a, f"obstacle_{obs_index}", impact_point))
                    print(f"COLLISION véhicule {a} <-> obstacle {obs_index} au step {i}, point {impact_point}")

    # ---- Enregistrement des données de chaque véhicule à ce pas ----
    ligne = {"step": i, "meteo": meteo, "collision": collision_detected}
    for idx, v in enumerate(vehicules):
        pos, _ = p.getBasePositionAndOrientation(v["id"])
        vel, _ = p.getBaseVelocity(v["id"])
        ligne[f"car{idx+1}_x"] = pos[0]
        ligne[f"car{idx+1}_y"] = pos[1]
        ligne[f"car{idx+1}_vx"] = vel[0]
        ligne[f"car{idx+1}_vy"] = vel[1]

    if paires_en_collision:
        ligne["impact_x"] = paires_en_collision[0][2][0]
        ligne["impact_y"] = paires_en_collision[0][2][1]
        ligne["collision_a"] = paires_en_collision[0][0]
        ligne["collision_b"] = paires_en_collision[0][1]
    else:
        ligne["impact_x"] = ""
        ligne["impact_y"] = ""
        ligne["collision_a"] = ""
        ligne["collision_b"] = ""

    data_log.append(ligne)
    time.sleep(1. / 240.)

nom_fichier = f"accident_data_{meteo}.csv"
with open(nom_fichier, "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=data_log[0].keys())
    writer.writeheader()
    writer.writerows(data_log)

print(f"Données sauvegardées dans {nom_fichier}")
if not paires_en_collision:
    print("Aucune collision détectée pendant la simulation.")
input("Appuie sur Entrée pour fermer...")
p.disconnect()