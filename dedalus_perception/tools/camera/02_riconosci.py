# =============================================================================
# 02_riconosci.py  -  Trova veicoli e pedoni nelle immagini e calcola dove sono
# =============================================================================
# Non serve CARLA: lavora sulle immagini gia' registrate con 01_registra.py.
# Funziona anche su Kaggle (copia anche camera.py nella stessa cartella).
#
# Cosa fa, per ogni immagine:
#   1. YOLO (gia' addestrato) trova i riquadri di auto e persone
#   2. dalla immagine di PROFONDITA' leggiamo quanto e' lontano ogni riquadro
#   3. con il modello della camera (camera.py + camera_info.json della sessione)
#      calcoliamo dove si trova l'ostacolo in base_link:
#      quanti metri davanti all'asse posteriore e quanti a sinistra (+) o destra (-)
#   4. disegniamo tutto sull'immagine e salviamo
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

from camera import CameraModel

# ----------------------------------------------------------------------------
# IMPOSTAZIONI
# ----------------------------------------------------------------------------
CARTELLA = "dati/train_s01"                 # la sessione da analizzare
CARTELLA_RISULTATI = "risultati_train_s01"  # dove salvare immagini, video e CSV
# (su Kaggle i dati sono in sola lettura: i risultati vanno in /kaggle/working/...)
MODELLO = "yolo26n.pt"           # n = nano (il piu' veloce). Prova anche yolo26s.pt
CONFIDENZA_MINIMA = 0.3          # sotto questo valore ignoriamo il riquadro
LARGHEZZA_CORSIA = 3.5           # metri: per dire se un ostacolo e' "davanti a noi"

# Il modello della camera con i numeri VERI della sessione
# (FOV, posizione e inclinazione della camera, asse posteriore misurato).
# Se camera_info.json non c'e', usa i valori di default di camera.py.
info_path = os.path.join(CARTELLA, "camera_info.json")
if os.path.exists(info_path):
    cam = CameraModel.from_json(info_path)
    print("Camera letta da", info_path)
else:
    cam = CameraModel()
    print("ATTENZIONE: camera_info.json non trovato, uso i valori di default di camera.py")

# Le classi di YOLO (dataset COCO) che ci interessano, e come le chiamiamo noi
CLASSI_UTILI = {"person": "pedone", "bicycle": "veicolo", "car": "veicolo",
                "motorcycle": "veicolo", "bus": "veicolo", "truck": "veicolo"}
COLORI = {"veicolo": (0, 165, 255), "pedone": (255, 0, 255)}   # arancione, magenta (B, G, R)


# ----------------------------------------------------------------------------
# FUNZIONI
# ----------------------------------------------------------------------------
def distanza_del_riquadro(profondita, x1, y1, x2, y2):
    """Profondita' (metri) di un oggetto: mediana della profondita' nel CENTRO del riquadro.

    Usiamo solo il centro perche' ai bordi del riquadro c'e' spesso lo sfondo.
    La mediana (non la media) ignora i pochi pixel strani.
    E' la distanza lungo l'asse della camera (quello che salva 01_registra.py).
    """
    larghezza, altezza = x2 - x1, y2 - y1
    cx1 = int(x1 + 0.3 * larghezza)
    cx2 = int(x2 - 0.3 * larghezza)
    cy1 = int(y1 + 0.3 * altezza)
    cy2 = int(y2 - 0.3 * altezza)
    pezzo = profondita[cy1:cy2 + 1, cx1:cx2 + 1]
    if pezzo.size == 0:
        return None
    return float(np.median(pezzo))


def posizione_ostacolo(u, v, distanza):
    """Dal pixel del centro del riquadro (u, v) e dalla sua profondita' (metri)
    alla posizione dell'ostacolo in base_link (asse posteriore, convenzione ROS).

    Restituisce (avanti, laterale) in metri:
      avanti   = quanti metri davanti all'asse posteriore
      laterale = + a SINISTRA, - a DESTRA
    Tiene conto di FOV, posizione e inclinazione della camera (da camera_info.json).
    """
    x, y, _ = cam.pixel_depth_to_vehicle(u, v, distanza)
    return float(x), float(y)


# ----------------------------------------------------------------------------
# PROGRAMMA PRINCIPALE
# ----------------------------------------------------------------------------
modello = YOLO(MODELLO)          # la prima volta scarica il modello da internet
cartella_out = CARTELLA_RISULTATI
os.makedirs(cartella_out, exist_ok=True)

nomi = sorted(f[:-4] for f in os.listdir(os.path.join(CARTELLA, "rgb")) if f.endswith(".png"))
print("Immagini da analizzare:", len(nomi))

tempi = []                                           # millisecondi per immagine
# avanti_m = metri davanti all'asse posteriore; laterale_m = + sinistra / - destra (base_link, ROS)
righe = ["foto,classe,confidenza,profondita_m,avanti_m,laterale_m,davanti_a_noi"]
video = None

for nome in nomi:
    img = cv2.imread(os.path.join(CARTELLA, "rgb", nome + ".png"))
    profondita = np.load(os.path.join(CARTELLA, "profondita", nome + ".npy"))

    # 1) YOLO
    inizio = time.time()
    risultato = modello(img, conf=CONFIDENZA_MINIMA, verbose=False)[0]
    ms = (time.time() - inizio) * 1000
    tempi.append(ms)

    # 2-3) per ogni riquadro trovato
    for riquadro in risultato.boxes:
        nome_yolo = modello.names[int(riquadro.cls)]
        if nome_yolo not in CLASSI_UTILI:
            continue                                 # es. semafori, panchine: non ci interessano
        classe = CLASSI_UTILI[nome_yolo]
        confidenza = float(riquadro.conf)
        x1, y1, x2, y2 = [int(v) for v in riquadro.xyxy[0].tolist()]

        distanza = distanza_del_riquadro(profondita, x1, y1, x2, y2)
        if distanza is None:
            testo = f"{nome_yolo} {confidenza:.2f}"
            righe.append(f"{nome},{classe},{confidenza:.2f},,,,")
        else:
            u, v = (x1 + x2) / 2, (y1 + y2) / 2          # centro del riquadro
            avanti, laterale = posizione_ostacolo(u, v, distanza)
            davanti = abs(laterale) < LARGHEZZA_CORSIA / 2
            testo = f"{nome_yolo} {confidenza:.2f} | {avanti:.1f} m"
            if davanti:
                testo += " | DAVANTI"
            righe.append(f"{nome},{classe},{confidenza:.2f},{distanza:.2f},"
                         f"{avanti:.2f},{laterale:.2f},{davanti}")

        # 4) disegno
        colore = COLORI[classe]
        cv2.rectangle(img, (x1, y1), (x2, y2), colore, 2)
        cv2.putText(img, testo, (x1, max(y1 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colore, 2)

    cv2.putText(img, f"{nome}  |  {ms:.0f} ms", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imwrite(os.path.join(cartella_out, nome + ".jpg"), img)

    if video is None:                                # anche un video, per la presentazione
        video = cv2.VideoWriter(os.path.join(cartella_out, "video.mp4"),
                                cv2.VideoWriter_fourcc(*"mp4v"), 4, (img.shape[1], img.shape[0]))
    video.write(img)

if video is not None:
    video.release()
with open(os.path.join(cartella_out, "rilevamenti.csv"), "w") as f:
    f.write("\n".join(righe))

# 5) velocita' (la prima immagine e' lenta perche' il modello si sta "scaldando": la saltiamo)
if tempi:
    tempi_utili = tempi[1:] if len(tempi) > 1 else tempi
    media = sum(tempi_utili) / len(tempi_utili)
    print(f"Tempo medio: {media:.1f} ms per immagine  ->  {1000 / media:.1f} immagini al secondo")
print("Risultati in", cartella_out)