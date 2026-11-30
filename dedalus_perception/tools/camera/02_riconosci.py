# =============================================================================
# 02_riconosci.py  -  Trova veicoli e pedoni nelle immagini registrate e calcola dove sono
# =============================================================================
# Non serve CARLA: lavora sulle immagini gia' registrate con 01_registra.py.
# Funziona anche su Kaggle (carica anche comune.py e camera.py nella stessa cartella).
#
# Cosa fa, per ogni immagine:
#   1. YOLO (gia' addestrato) trova i riquadri di auto e persone
#   2. dall'immagine di PROFONDITA' leggiamo quanto e' lontano ogni riquadro
#   3. con il modello della camera (camera.py + camera_info.json della sessione)
#      calcoliamo dove si trova l'ostacolo in base_link: metri davanti all'asse
#      posteriore e metri a sinistra (+) o destra (-)
#   4. disegniamo tutto sull'immagine e salviamo immagini, video e CSV
#   5. misuriamo quanti millisecondi ci mette
#
# Come si usa:   python 02_riconosci.py   (dalla cartella tools/camera)
# Prima, una volta sola:   pip install ultralytics
# =============================================================================

import os
import time

import cv2
import numpy as np
from ultralytics import YOLO

import comune as C
from camera import CameraModel

# ----------------------------------------------------------------------------
# IMPOSTAZIONI (le classi, i colori e il modello YOLO sono in comune.py)
# ----------------------------------------------------------------------------
CARTELLA = "dati/train_s01"                 # la sessione da analizzare
CARTELLA_RISULTATI = "risultati_train_s01"  # dove salvare immagini, video e CSV
# (su Kaggle i dati sono in sola lettura: i risultati vanno in /kaggle/working/...)

# ----------------------------------------------------------------------------
# PROGRAMMA PRINCIPALE
# ----------------------------------------------------------------------------
# Il modello della camera con i numeri VERI della sessione (FOV, posizione, inclinazione, asse posteriore)
info_path = os.path.join(CARTELLA, "camera_info.json")
if os.path.exists(info_path):
    cam = CameraModel.from_json(info_path)
    print("Camera letta da", info_path)
else:
    cam = CameraModel()
    print("ATTENZIONE: camera_info.json non trovato, uso i valori di default di camera.py")

modello = YOLO(C.MODELLO_YOLO)              # la prima volta scarica il modello da internet
os.makedirs(CARTELLA_RISULTATI, exist_ok=True)

nomi = sorted(f[:-4] for f in os.listdir(os.path.join(CARTELLA, "rgb")) if f.endswith(".png"))
print("Immagini da analizzare:", len(nomi))

tempi = []                                  # millisecondi per immagine
# avanti_m = metri davanti all'asse posteriore; laterale_m = + sinistra / - destra (base_link, ROS)
righe = ["foto,classe,confidenza,profondita_m,avanti_m,laterale_m,davanti_a_noi"]
video = None

for nome in nomi:
    img = cv2.imread(os.path.join(CARTELLA, "rgb", nome + ".png"))
    profondita = np.load(os.path.join(CARTELLA, "profondita", nome + ".npy"))

    # 1-3) YOLO + posizione di ogni ostacolo (funzione in comune.py), cronometrato
    inizio = time.time()
    ostacoli = C.trova_ostacoli(modello, img, profondita, cam)
    ms = (time.time() - inizio) * 1000
    tempi.append(ms)

    for o in ostacoli:
        if o["avanti"] is None:
            righe.append(f"{nome},{o['classe']},{o['confidenza']:.2f},,,,")
        else:
            righe.append(f"{nome},{o['classe']},{o['confidenza']:.2f},{o['profondita']:.2f},"
                         f"{o['avanti']:.2f},{o['laterale']:.2f},{o['davanti_a_noi']}")

    # 4) disegno e salvataggio
    C.disegna_ostacoli(img, ostacoli)
    cv2.putText(img, f"{nome}  |  {ms:.0f} ms", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imwrite(os.path.join(CARTELLA_RISULTATI, nome + ".jpg"), img)
    if video is None:                       # anche un video, per la presentazione (4 immagini al secondo)
        video = cv2.VideoWriter(os.path.join(CARTELLA_RISULTATI, "video.mp4"),
                                cv2.VideoWriter_fourcc(*"mp4v"), 4, (img.shape[1], img.shape[0]))
    video.write(img)

if video is not None:
    video.release()
with open(os.path.join(CARTELLA_RISULTATI, "rilevamenti.csv"), "w") as f:
    f.write("\n".join(righe) + "\n")

# 5) velocita' (la prima immagine e' lenta perche' il modello si sta "scaldando": la saltiamo)
if tempi:
    tempi_utili = tempi[1:] if len(tempi) > 1 else tempi
    media = sum(tempi_utili) / len(tempi_utili)
    print(f"Tempo medio: {media:.1f} ms per immagine  ->  {1000 / media:.1f} immagini al secondo")
print("Risultati in", CARTELLA_RISULTATI)
