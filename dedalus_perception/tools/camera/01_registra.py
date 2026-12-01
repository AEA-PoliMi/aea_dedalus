# =============================================================================
# 01_registra.py  -  Registra una SESSIONE di dati da CARLA
# =============================================================================
# Cosa fa:
#   1. si collega a CARLA (mappa, camera, LiDAR: impostazioni in comune.py)
#   2. mette la nostra auto (Tesla Model 3) e un po' di traffico
#   3. monta sull'auto 4 sensori: camera a colori, camera di profondita',
#      camera di segmentazione, LiDAR 3D
#   4. l'auto guida da sola (autopilot) e noi salviamo i dati
#
# Come si usa:
#   - avvia CARLA
#   - cambia le IMPOSTAZIONI qui sotto (nome della sessione, meteo, ...)
#   - dalla cartella tools/camera scrivi:   python 01_registra.py
#
# Ogni sessione finisce in una cartella:  dati/<NOME_SESSIONE>/
#   rgb/  profondita/  segmentazione/  lidar/  camera_info.json  info.csv
# =============================================================================

import json
import os
import queue
import random

import cv2
import numpy as np

import comune as C

# ----------------------------------------------------------------------------
# IMPOSTAZIONI DELLA SESSIONE (cambia solo queste; camera, LiDAR e mappa sono in comune.py)
# ----------------------------------------------------------------------------
NOME_SESSIONE = "train_s01"     # il nome dice anche il gruppo: train_..., val_..., test_...
METEO = "ClearNoon"             # altri: CloudyNoon, WetNoon, ClearSunset, HardRainNoon
PUNTO_PARTENZA = 1              # numero del punto di partenza nella mappa (prova 1, 30, 60)
NUMERO_FOTO = 200               # quante immagini salvare
NUMERO_AUTO_TRAFFICO = 20       # meno auto = PC meno affaticato
IGNORA_SEMAFORI = True          # True: le auto non si fermano ai rossi (in CARLA durano ~30 s)
SEME = 1                        # "seme" casuale: stesso seme = stessa registrazione
SALVA_OGNI = 5                  # CARLA fa 20 passi al secondo: salviamo 1 passo su 5 (4 frame al secondo)

# PC deboli: spegni i sensori che non servono subito
USA_SEGMENTAZIONE = True        # False = niente etichette (piu' leggero)
USA_LIDAR = True                # False = niente LiDAR (molto piu' leggero)


# ----------------------------------------------------------------------------
# FUNZIONI CHE SERVONO SOLO QUI
# ----------------------------------------------------------------------------
def misure_auto(auto):
    """Misure ESATTE dell'auto lette da CARLA (metri, rispetto al centro dell'auto)."""
    bb = auto.bounding_box            # la "scatola" dell'auto; extent = meta' delle dimensioni
    misure = {"length": round(2 * bb.extent.x, 3), "width": round(2 * bb.extent.y, 3),
              "height": round(2 * bb.extent.z, 3), "bbox_center_x": round(bb.location.x, 3)}
    # posizione delle ruote -> passo e asse posteriore (CARLA le da' nel mondo, in centimetri)
    try:
        inversa = np.array(auto.get_transform().get_inverse_matrix())   # mondo -> sistema dell'auto
        xs = []
        for ruota in auto.get_physics_control().wheels:
            p = np.array([ruota.position.x / 100, ruota.position.y / 100, ruota.position.z / 100, 1.0])
            xs.append(float((inversa @ p)[0]))
        xs.sort()                                  # le 2 piu' indietro = asse posteriore
        misure["rear_axle_from_center"] = round((xs[0] + xs[1]) / 2, 3)
        misure["front_axle_from_center"] = round((xs[2] + xs[3]) / 2, 3)
        misure["wheelbase"] = round(misure["front_axle_from_center"] - misure["rear_axle_from_center"], 3)
    except Exception as e:                         # se la versione di CARLA non lo permette, pazienza
        print("Non riesco a leggere le ruote:", e)
    return misure


def errore_corsia(auto, mappa, asse_posteriore):
    """Verita' di CARLA per la corsia: distanza laterale e angolo rispetto al CENTRO della corsia,
    misurati nel punto base_link (centro dell'asse posteriore, come nel README di aea_dedalus).
    Convenzione ROS: e_y > 0 = auto a SINISTRA del centro, e_psi > 0 = muso girato a SINISTRA."""
    t = auto.get_transform()
    avanti = t.get_forward_vector()                 # spostiamo il punto dal centro all'asse posteriore
    t.location = t.location + C.carla.Location(x=avanti.x * asse_posteriore, y=avanti.y * asse_posteriore)
    wp = mappa.get_waypoint(t.location, project_to_road=True, lane_type=C.carla.LaneType.Driving)
    dx, dy = t.location.x - wp.transform.location.x, t.location.y - wp.transform.location.y
    destra = wp.transform.get_right_vector()      # CARLA: y verso DESTRA
    e_y = -(dx * destra.x + dy * destra.y)         # meno: in base_link y e' verso sinistra
    dpsi = (t.rotation.yaw - wp.transform.rotation.yaw + 180) % 360 - 180
    e_psi = -np.radians(dpsi)                      # meno: in CARLA lo yaw positivo gira a destra
    return e_y, e_psi, wp.lane_width


def scrivi_camera_info(cartella, world, auto):
    """Salva camera_info.json con tutti i numeri della camera, del LiDAR e dell'auto.
    Restituisce la posizione dell'asse posteriore rispetto al centro (metri)."""
    info = {"session": NOME_SESSIONE, "map": world.get_map().name.split("/")[-1], "weather": METEO,
            "ego_vehicle": C.VEICOLO, "width": C.LARGHEZZA, "height": C.ALTEZZA, "fov_deg": C.FOV,
            "cam_x_from_center": C.CAM_X, "cam_y_from_center": 0.0, "cam_z": C.CAM_Z,
            "cam_pitch_deg": C.CAM_PITCH,
            "base_link_from_center": None,           # riempito sotto con l'asse posteriore misurato
            "lidar": {"x_from_center": C.LIDAR_X, "z": C.LIDAR_Z, "channels": C.LIDAR_CANALI,
                      "range_m": C.LIDAR_PORTATA_M, "upper_fov_deg": C.LIDAR_FOV_SU,
                      "lower_fov_deg": C.LIDAR_FOV_GIU, "rotation_frequency_hz": C.LIDAR_FREQUENZA_HZ,
                      "points_per_second": C.LIDAR_PUNTI_AL_SECONDO},
            "vehicle": misure_auto(auto),
            "frames": {"base_link": "origin on the ground under the centre of the REAR AXLE, "
                                    "x forward, y left, z up",
                       "carla_note": "CARLA uses x forward, y RIGHT, z up; camera/LiDAR values are "
                                     "relative to the CARLA vehicle centre"},
            "info_csv": "e_y_m > 0: car LEFT of lane centre; e_psi_rad > 0: nose turned LEFT (ROS convention)"}
    asse_posteriore = info["vehicle"].get("rear_axle_from_center", -1.47)   # -1.4 = stima se CARLA non lo da'
    info["base_link_from_center"] = asse_posteriore
    with open(os.path.join(cartella, "camera_info.json"), "w") as f:
        json.dump(info, f, indent=2)
    print("Salvato camera_info.json, auto:", info["vehicle"])
    return asse_posteriore


# ----------------------------------------------------------------------------
# PROGRAMMA PRINCIPALE
# ----------------------------------------------------------------------------
cartella = os.path.join("dati", NOME_SESSIONE)
for sotto in ["rgb", "profondita", "segmentazione", "lidar"]:
    os.makedirs(os.path.join(cartella, sotto), exist_ok=True)

random.seed(SEME)
client, world = C.collega(meteo=METEO)
impostazioni, traffico = C.modalita_sincrona(client, world, seme=SEME)
attori = []                                      # tutto quello che creiamo, per cancellarlo alla fine

try:
    # 1-2) la nostra auto e il traffico
    auto, attori = C.crea_auto_e_traffico(world, traffico, PUNTO_PARTENZA, NUMERO_AUTO_TRAFFICO,
                                          IGNORA_SEMAFORI)

    # 3) i sensori: per ognuno, il sensore e la coda dove arrivano i suoi dati
    code = {}
    for nome, tipo in [("rgb", "sensor.camera.rgb"), ("profondita", "sensor.camera.depth"),
                       ("segmentazione", "sensor.camera.semantic_segmentation")]:
        if nome == "segmentazione" and not USA_SEGMENTAZIONE:
            continue
        sensore, code[nome] = C.crea_camera(world, tipo, auto)
        attori.append(sensore)
    if USA_LIDAR:
        sensore, code["lidar"] = C.crea_lidar(world, auto)
        attori.append(sensore)

    # 4) la nostra auto guida da sola
    C.guida_da_sola(auto, traffico, IGNORA_SEMAFORI)

    # qualche passo a vuoto per partire (2 s simulati)
    print("Sensori creati, aspetto le prime immagini ...")
    for i in range(40):
        world.tick()
        try:
            for coda in code.values():
                coda.get(timeout=10)
        except queue.Empty:
            print("ERRORE: CARLA non manda i dati dei sensori (aspettato 10 s).")
            print("Prova prima: python 04_test_sensori.py  (vedi LEGGIMI, sezione 'Si blocca')")
            raise SystemExit(1)
    print("Le immagini arrivano, comincio a registrare.")

    asse_posteriore = scrivi_camera_info(cartella, world, auto)
    mappa = world.get_map()

    # 5) registrazione
    righe = ["foto,tempo_s,velocita_m_s,x,y,yaw_deg,e_y_m,e_psi_rad,larghezza_corsia_m"]   # verita' di CARLA
    salvate, passo = 0, 0
    while salvate < NUMERO_FOTO:
        world.tick()                             # il mondo va avanti di 0.05 s
        passo += 1
        dati = {nome: coda.get(timeout=10) for nome, coda in code.items()}   # i dati di QUESTO passo

        v = auto.get_velocity()
        velocita = (v.x ** 2 + v.y ** 2 + v.z ** 2) ** 0.5
        if passo % SALVA_OGNI != 0 or velocita < 0.5:
            continue                             # non salviamo: troppo presto o auto ferma

        nome = f"{salvate:06d}"                  # 000000, 000001, ...
        cv2.imwrite(os.path.join(cartella, "rgb", nome + ".png"), C.immagine_in_array(dati["rgb"]))
        np.save(os.path.join(cartella, "profondita", nome + ".npy"), C.profondita_in_metri(dati["profondita"]))
        if USA_SEGMENTAZIONE:
            # il numero della classe (strada, strisce = 24, auto, pedone...) e' nel canale ROSSO (indice 2)
            classi = C.immagine_in_array(dati["segmentazione"])[:, :, 2]
            cv2.imwrite(os.path.join(cartella, "segmentazione", nome + ".png"), classi)
            # versione colorata, solo da guardare
            dati["segmentazione"].save_to_disk(os.path.join(cartella, "segmentazione", nome + "_colori.png"),
                                               C.carla.ColorConverter.CityScapesPalette)
        if USA_LIDAR:
            np.save(os.path.join(cartella, "lidar", nome + ".npy"), C.punti_lidar(dati["lidar"]))

        tr = auto.get_transform()
        e_y, e_psi, larghezza_corsia = errore_corsia(auto, mappa, asse_posteriore)
        righe.append(f"{nome},{dati['rgb'].timestamp:.2f},{velocita:.2f},{tr.location.x:.3f},"
                     f"{tr.location.y:.3f},{tr.rotation.yaw:.2f},{e_y:.3f},{e_psi:.4f},{larghezza_corsia:.2f}")
        salvate += 1
        if salvate % 20 == 0:
            print("Salvate", salvate, "di", NUMERO_FOTO)

    with open(os.path.join(cartella, "info.csv"), "w") as f:
        f.write("\n".join(righe) + "\n")
    print("Fatto! Dati in", cartella)

finally:
    # SEMPRE alla fine (anche se c'e' un errore): togliamo tutto e rimettiamo CARLA normale
    C.pulisci(client, world, impostazioni, traffico, attori)
