import pybullet as p
import pybullet_data
import csv
import math
import random

def simuler_accident(vitesse1, vitesse2, friction, nb_steps=1500):
    physicsClient = p.connect(p.DIRECT)  # mode headless, pas de fenêtre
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
        p.changeDynamics(carId, -1, lateralFriction=friction)
        return carId

    car1Id = create_car(-3, 0)
    car2Id = create_car(0, -3)

    p.resetBaseVelocity(car1Id, linearVelocity=[vitesse1, 0, 0])
    p.resetBaseVelocity(car2Id, linearVelocity=[0, vitesse2, 0])

    collision_detected = False
    donnees_avant_choc = None

    for i in range(nb_steps):
        p.stepSimulation()

        if not collision_detected:
            p.resetBaseVelocity(car1Id, linearVelocity=[vitesse1, 0, 0])
            p.resetBaseVelocity(car2Id, linearVelocity=[0, vitesse2, 0])

        pos1, _ = p.getBasePositionAndOrientation(car1Id)
        vel1, _ = p.getBaseVelocity(car1Id)
        pos2, _ = p.getBasePositionAndOrientation(car2Id)
        vel2, _ = p.getBaseVelocity(car2Id)

        contacts = p.getContactPoints(car1Id, car2Id)
        if contacts and not collision_detected:
            collision_detected = True
            donnees_avant_choc = {
                "pos1": pos1, "vel1": vel1, "pos2": pos2, "vel2": vel2
            }

    p.disconnect()
    return donnees_avant_choc


def determiner_verdict(donnees, friction, g=9.8, vitesse_limite=5.0):
    if donnees is None:
        return "pas_de_collision", 0, 0

    v1 = abs(donnees["vel1"][0]) + abs(donnees["vel1"][1])
    v2 = abs(donnees["vel2"][0]) + abs(donnees["vel2"][1])
    pos1 = (donnees["pos1"][0], donnees["pos1"][1])
    pos2 = (donnees["pos2"][0], donnees["pos2"][1])
    point_conflit = (0.0, 0.0)
    dist1 = math.dist(pos1, point_conflit)
    dist2 = math.dist(pos2, point_conflit)
    freinage1 = (v1 ** 2) / (2 * friction * g)
    freinage2 = (v2 ** 2) / (2 * friction * g)

    score_v1, score_v2 = 0, 0

    if dist1 < dist2:
        score_v2 += 50
    else:
        score_v1 += 50

    if v1 > vitesse_limite:
        score_v1 += 15
    if v2 > vitesse_limite:
        score_v2 += 15

    if freinage1 > dist1:
        score_v1 += 35
    if freinage2 > dist2:
        score_v2 += 35

    total = max(score_v1 + score_v2, 1)
    pct1 = (score_v1 / total) * 100
    pct2 = (score_v2 / total) * 100

    if pct1 >= 70:
        categorie = "voiture1_principale"
    elif pct2 >= 70:
        categorie = "voiture2_principale"
    else:
        categorie = "responsabilite_partagee"

    return categorie, pct1, pct2


# ==== MONTE CARLO ====
nb_simulations = 50
vitesse1_base = 3.0
vitesse2_base = 4.5
friction_base = 0.9
incertitude_vitesse = 0.05

resultats = {"voiture1_principale": 0, "voiture2_principale": 0,
             "responsabilite_partagee": 0, "pas_de_collision": 0}

pcts1_avec_collision = []
pcts2_avec_collision = []

print(f"Lancement de {nb_simulations} simulations Monte Carlo...")

for i in range(nb_simulations):
    v1 = vitesse1_base * random.uniform(1 - incertitude_vitesse, 1 + incertitude_vitesse)
    v2 = vitesse2_base * random.uniform(1 - incertitude_vitesse, 1 + incertitude_vitesse)

    donnees = simuler_accident(v1, v2, friction_base)
    categorie, pct1, pct2 = determiner_verdict(donnees, friction_base)
    resultats[categorie] += 1

    if categorie != "pas_de_collision":
        pcts1_avec_collision.append(pct1)
        pcts2_avec_collision.append(pct2)

    if (i + 1) % 10 == 0:
        print(f"  {i + 1}/{nb_simulations} simulations effectuées...")

print("\n=== RÉSULTATS MONTE CARLO ===")
for scenario, count in resultats.items():
    pct = (count / nb_simulations) * 100
    print(f"{scenario} : {count}/{nb_simulations} ({pct:.1f}%)")

if pcts1_avec_collision:
    moyenne1 = sum(pcts1_avec_collision) / len(pcts1_avec_collision)
    moyenne2 = sum(pcts2_avec_collision) / len(pcts2_avec_collision)
    print(f"\nMoyenne de responsabilité (parmi les cas avec collision, n={len(pcts1_avec_collision)}) :")
    print(f"  Voiture 1 : {moyenne1:.1f}%")
    print(f"  Voiture 2 : {moyenne2:.1f}%")

print("\n=== RÉSULTATS MONTE CARLO ===")
for scenario, count in resultats.items():
    pct = (count / nb_simulations) * 100
    print(f"{scenario} : {count}/{nb_simulations} ({pct:.1f}%)")