# =============================================================================
# 03_demo_live.py  -  Demo DAL VIVO in CARLA: l'auto guida e YOLO riconosce
# =============================================================================
# E' 01_registra.py + 02_riconosci.py insieme, ma SENZA salvare i dati:
# mostra una finestra e salva un video (demo_live.mp4) per le presentazioni.
# Usa le stesse impostazioni e funzioni di comune.py.
#
# Come si usa:  avvia CARLA, poi dalla cartella tools/camera   python 03_demo_live.py
# Premi ESC nella finestra per fermare prima.
# =============================================================================

import time

import cv2
from ultralytics import YOLO

import comune as C
from camera import CameraModel

# ----------------------------------------------------------------------------
# IMPOSTAZIONI DELLA DEMO (mappa, camera e YOLO sono in comune.py)
# ----------------------------------------------------------------------------
METEO = "ClearNoon"
PUNTO_PARTENZA = 60
SECONDI = 60                    # durata della demo
NUMERO_AUTO_TRAFFICO = 20
IGNORA_SEMAFORI = True
MOSTRA_FINESTRA = True          # False se lavori da remoto: niente finestra, solo il video
ANALIZZA_OGNI = 2               # YOLO su 1 passo ogni 2: 10 immagini al secondo

# ----------------------------------------------------------------------------
# PROGRAMMA PRINCIPALE
# ----------------------------------------------------------------------------
modello = YOLO(C.MODELLO_YOLO)
cam = CameraModel()             # i valori di camera.py, gli stessi di comune.py
client, world = C.collega(meteo=METEO)
impostazioni, traffico = C.modalita_sincrona(client, world)
attori = []
video = cv2.VideoWriter("demo_live.mp4", cv2.VideoWriter_fourcc(*"mp4v"),
                        int(1 / (C.PASSO_S * ANALIZZA_OGNI)), (C.LARGHEZZA, C.ALTEZZA))

try:
    auto, attori = C.crea_auto_e_traffico(world, traffico, PUNTO_PARTENZA, NUMERO_AUTO_TRAFFICO,
                                          IGNORA_SEMAFORI)
    cam_rgb, coda_rgb = C.crea_camera(world, "sensor.camera.rgb", auto)
    cam_prof, coda_prof = C.crea_camera(world, "sensor.camera.depth", auto)
    attori += [cam_rgb, cam_prof]
    C.guida_da_sola(auto, traffico, IGNORA_SEMAFORI)

    tempi = []
    for passo in range(int(SECONDI / C.PASSO_S)):
        world.tick()
        img_rgb = coda_rgb.get(timeout=10)       # le immagini vanno prese a ogni passo,
        img_prof = coda_prof.get(timeout=10)     # anche quelle che non analizziamo
        if passo % ANALIZZA_OGNI != 0:
            continue
        img = C.immagine_in_array(img_rgb)
        profondita = C.profondita_in_metri(img_prof)

        inizio = time.time()
        ostacoli = C.trova_ostacoli(modello, img, profondita, cam)
        ms = (time.time() - inizio) * 1000
        tempi.append(ms)

        C.disegna_ostacoli(img, ostacoli)
        cv2.putText(img, f"YOLO: {ms:.0f} ms", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        video.write(img)
        if MOSTRA_FINESTRA:
            cv2.imshow("DEDALUS - demo percezione", img)
            if cv2.waitKey(1) == 27:             # 27 = tasto ESC
                break

    if len(tempi) > 1:
        media = sum(tempi[1:]) / len(tempi[1:])
        print(f"Tempo medio YOLO: {media:.1f} ms  ->  {1000 / media:.1f} immagini al secondo")
    print("Video salvato: demo_live.mp4")

finally:
    video.release()
    if MOSTRA_FINESTRA:
        cv2.destroyAllWindows()
    C.pulisci(client, world, impostazioni, traffico, attori)
