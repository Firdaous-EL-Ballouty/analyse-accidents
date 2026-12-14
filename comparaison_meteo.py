import csv
import math

def distance_apres_choc(fichier_csv):
    with open(fichier_csv, "r") as f:
        rows = list(csv.DictReader(f))
    
    collision_step = None
    for i, row in enumerate(rows):
        if row["collision"] == "True":
            collision_step = i
            break
    
    if collision_step is None:
        return None
    
    pos_apres = (float(rows[collision_step]["car1_x"]), float(rows[collision_step]["car1_y"]))
    pos_fin = (float(rows[-1]["car1_x"]), float(rows[-1]["car1_y"]))
    
    return math.dist(pos_apres, pos_fin)

for meteo in ["sec", "pluie"]:
    fichier = f"accident_data_{meteo}.csv"
    try:
        dist = distance_apres_choc(fichier)
        print(f"Météo '{meteo}': voiture 1 glisse {dist:.2f} m après le choc")
    except FileNotFoundError:
        print(f"Fichier {fichier} introuvable")