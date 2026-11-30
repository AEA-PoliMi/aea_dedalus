# =============================================================================
# comune.py  -  Impostazioni e funzioni COMUNI a tutti gli script di tools/camera
# =============================================================================
# Qui c'e' tutto quello che prima era copiato in piu' file:
#   - le impostazioni di CARLA, della camera e del LiDAR (in un posto solo)
#   - le funzioni per collegarsi a CARLA, creare i sensori e il traffico,
#     leggere le immagini e la profondita', usare YOLO.
#
# Gli altri script lo usano cosi':   import comune as C   e poi   C.FOV, C.crea_camera(...)
# Se cambiate la camera o la mappa, cambiatela SOLO qui.
#
# Funziona anche senza CARLA installato (per esempio su Kaggle con 02_riconosci.py):
# le funzioni che usano CARLA servono solo agli script che girano con CARLA aperto.
# =============================================================================

import queue
import random

import numpy as np

try:
    import carla                  # c'e' sul PC con CARLA (carla-venv)
except ImportError:               # non c'e' su Kaggle: va bene per 02_riconosci.py
    carla = None

# ----------------------------------------------------------------------------
# IMPOSTAZIONI COMUNI (cambiale solo qui)
# ----------------------------------------------------------------------------
# --- CARLA ---
HOST = "localhost"              # IP del PC con CARLA (localhost = questo PC)
PORTA_CARLA = 2000              # comandi (CARLA usa anche la 2001 per mandare le immagini)
PORTA_TRAFFICO = 8000           # Traffic Manager, il "pilota automatico" di CARLA
MAPPA = "Town10HD_Opt"          # PC deboli (2-4 GB di VRAM): "Town02"
# CARICA_MAPPA: False = usa la mappa gia' aperta (CARLA apre Town10HD_Opt all'avvio);
# True = carica MAPPA (lento, e resetta il mondo per TUTTI i collegati)
CARICA_MAPPA = False
PASSO_S = 0.05                  # modalita' sincrona: un passo = 0.05 s (20 passi al secondo)

# --- La nostra auto e la camera (concordate con Oguz) ---
VEICOLO = "vehicle.tesla.model3"
LARGHEZZA, ALTEZZA = 960, 540   # risoluzione delle camere
FOV = 90.0                      # angolo di vista orizzontale
CAM_X = 1.5                     # metri davanti al CENTRO dell'auto
CAM_Z = 1.5                     # metri da terra
CAM_PITCH = -8.0                # gradi: negativo = guarda in giu'

# --- LiDAR 3D ---
LIDAR_X, LIDAR_Z = 0.0, 2.0     # sul tetto, sopra il centro dell'auto
LIDAR_CANALI = 32               # fasci laser uno sopra l'altro
LIDAR_FREQUENZA_HZ = 20         # giri al secondo: = 1 / PASSO_S, cosi' un giro completo a ogni passo
LIDAR_PUNTI_PER_GIRO = 1200     # per canale: 360 / 1200 = 0.3 gradi di risoluzione orizzontale
LIDAR_PORTATA_M = 200           # metri: il LiDAR vede il piu' lontano possibile
LIDAR_FOV_SU = 10               # gradi sopra l'orizzonte
LIDAR_FOV_GIU = -30             # gradi sotto l'orizzonte (con -25 non vedrebbe le auto basse vicine)
LIDAR_PUNTI_AL_SECONDO = LIDAR_CANALI * LIDAR_FREQUENZA_HZ * LIDAR_PUNTI_PER_GIRO   # 768.000

# --- YOLO ---
MODELLO_YOLO = "yolo26n.pt"     # n = nano (il piu' veloce). Prova anche yolo26s.pt
CONFIDENZA_MINIMA = 0.3         # sotto questo valore ignoriamo il riquadro
LARGHEZZA_CORSIA = 3.5          # metri: un ostacolo e' "davanti a noi" se e' entro meta' corsia
# Le classi di YOLO (dataset COCO) che ci interessano, e come le chiamiamo noi
CLASSI_UTILI = {"person": "pedone", "bicycle": "veicolo", "car": "veicolo",
                "motorcycle": "veicolo", "bus": "veicolo", "truck": "veicolo"}
COLORI = {"veicolo": (0, 165, 255), "pedone": (255, 0, 255)}   # arancione, magenta (B, G, R)


# ----------------------------------------------------------------------------
# CARLA: collegarsi, modalita' sincrona, pulizia
# ----------------------------------------------------------------------------
def collega(meteo=None):
    """Si collega a CARLA e restituisce (client, world).

    Carica MAPPA solo se CARICA_MAPPA e' True, altrimenti usa quella aperta.
    Se meteo e' un nome (es. "ClearNoon"), lo applica in ogni caso.
    """
    client = carla.Client(HOST, PORTA_CARLA)
    client.set_timeout(120)       # aspetta al massimo 120 s una risposta
    if CARICA_MAPPA:
        print("Carico la mappa", MAPPA, "...")
        world = client.load_world(MAPPA)
    else:
        world = client.get_world()
        print("Uso la mappa gia' aperta:", world.get_map().name)
    if meteo is not None:
        world.set_weather(getattr(carla.WeatherParameters, meteo))
    return client, world


def modalita_sincrona(client, world, seme=None):
    """Il mondo avanza di un passo solo con world.tick(): tutti i sensori fotografano
    lo stesso istante. Restituisce (impostazioni, traffico) per poterle ripristinare alla fine."""
    impostazioni = world.get_settings()
    impostazioni.synchronous_mode = True
    impostazioni.fixed_delta_seconds = PASSO_S
    world.apply_settings(impostazioni)
    traffico = client.get_trafficmanager(PORTA_TRAFFICO)
    traffico.set_synchronous_mode(True)
    if seme is not None:
        traffico.set_random_device_seed(seme)     # stesso seme = stesso traffico
    return impostazioni, traffico


def pulisci(client, world, impostazioni, traffico, attori):
    """Da chiamare SEMPRE alla fine (nel finally): spegne i sensori, cancella tutto
    quello che abbiamo creato e rimette CARLA in modalita' normale."""
    for attore in attori:
        if attore.type_id.startswith("sensor"):
            attore.stop()
    client.apply_batch([carla.command.DestroyActor(a) for a in attori])
    impostazioni.synchronous_mode = False
    impostazioni.fixed_delta_seconds = None
    world.apply_settings(impostazioni)
    traffico.set_synchronous_mode(False)


# ----------------------------------------------------------------------------
# CARLA: auto, traffico, sensori
# ----------------------------------------------------------------------------
def crea_auto_e_traffico(world, traffico, punto_partenza, numero_auto, ignora_semafori):
    """Crea la nostra auto nel punto scelto e numero_auto altre auto negli altri punti.
    Restituisce (auto, attori): attori = la lista di tutto quello che e' stato creato."""
    blueprints = world.get_blueprint_library()
    punti = world.get_map().get_spawn_points()
    n = punto_partenza % len(punti)              # % = resto: evita numeri piu' grandi dei punti esistenti
    auto = world.spawn_actor(blueprints.find(VEICOLO), punti[n])
    attori = [auto]

    altri_punti = punti[:n] + punti[n + 1:]      # tutti tranne il nostro
    random.shuffle(altri_punti)
    modelli = blueprints.filter("vehicle.*")
    for punto in altri_punti[:numero_auto]:
        altra = world.try_spawn_actor(random.choice(modelli), punto)
        if altra is not None:                    # None = posto occupato, pazienza
            altra.set_autopilot(True, PORTA_TRAFFICO)
            if ignora_semafori:
                traffico.ignore_lights_percentage(altra, 100)   # 100% = ignora sempre il rosso
            attori.append(altra)
    print("Auto nel traffico:", len(attori) - 1)
    return auto, attori


def guida_da_sola(auto, traffico, ignora_semafori):
    """Accende il pilota automatico della nostra auto, senza cambi di corsia."""
    auto.set_autopilot(True, PORTA_TRAFFICO)
    traffico.auto_lane_change(auto, False)
    if ignora_semafori:
        traffico.ignore_lights_percentage(auto, 100)


def crea_camera(world, tipo, auto):
    """Crea una camera attaccata all'auto e una coda dove arrivano le sue immagini.
    tipo: "sensor.camera.rgb", "sensor.camera.depth" o "sensor.camera.semantic_segmentation".
    In modalita' sincrona scatta a OGNI passo (non serve sensor_tick)."""
    bp = world.get_blueprint_library().find(tipo)
    bp.set_attribute("image_size_x", str(LARGHEZZA))
    bp.set_attribute("image_size_y", str(ALTEZZA))
    bp.set_attribute("fov", str(FOV))
    if bp.has_attribute("motion_blur_intensity"):      # solo la RGB: niente sfocatura da movimento
        bp.set_attribute("motion_blur_intensity", "0.0")
    posizione = carla.Transform(carla.Location(x=CAM_X, z=CAM_Z), carla.Rotation(pitch=CAM_PITCH))
    camera = world.spawn_actor(bp, posizione, attach_to=auto)
    coda = queue.Queue()
    camera.listen(coda.put)       # ogni immagine nuova viene messa nella coda
    return camera, coda


def crea_lidar(world, auto):
    """LiDAR 3D sul tetto (valori nelle IMPOSTAZIONI COMUNI) e la sua coda."""
    bp = world.get_blueprint_library().find("sensor.lidar.ray_cast")
    bp.set_attribute("channels", str(LIDAR_CANALI))
    bp.set_attribute("range", str(LIDAR_PORTATA_M))
    bp.set_attribute("upper_fov", str(LIDAR_FOV_SU))
    bp.set_attribute("lower_fov", str(LIDAR_FOV_GIU))
    bp.set_attribute("rotation_frequency", str(LIDAR_FREQUENZA_HZ))
    bp.set_attribute("points_per_second", str(LIDAR_PUNTI_AL_SECONDO))
    bp.set_attribute("dropoff_general_rate", "0.0")    # CARLA di default butta via ~45% dei punti: no
    posizione = carla.Transform(carla.Location(x=LIDAR_X, z=LIDAR_Z))
    lidar = world.spawn_actor(bp, posizione, attach_to=auto)
    coda = queue.Queue()
    lidar.listen(coda.put)
    return lidar, coda


# ----------------------------------------------------------------------------
# Dati dei sensori
# ----------------------------------------------------------------------------
def immagine_in_array(img):
    """Immagine di CARLA -> array NumPy (altezza x larghezza x 3), colori in ordine B, G, R (OpenCV)."""
    a = np.frombuffer(img.raw_data, dtype=np.uint8)
    a = a.reshape((img.height, img.width, 4))   # CARLA da' 4 canali: Blu, Verde, Rosso, Alfa
    return a[:, :, :3].copy()                   # teniamo solo B, G, R


def profondita_in_metri(img):
    """La camera di profondita' nasconde la distanza nei 3 colori (formula della documentazione di CARLA).
    Restituisce i metri lungo l'asse della camera (massimo 1000)."""
    a = immagine_in_array(img).astype(np.float64)
    b, g, r = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    normalizzato = (r + g * 256 + b * 256 * 256) / (256 * 256 * 256 - 1)
    return (normalizzato * 1000).astype(np.float32)


def punti_lidar(dati):
    """Dati del LiDAR -> array N x 4 (x, y, z, intensita'), assi di CARLA (y verso DESTRA)."""
    return np.frombuffer(dati.raw_data, dtype=np.float32).reshape(-1, 4)


# ----------------------------------------------------------------------------
# YOLO e ostacoli
# ----------------------------------------------------------------------------
def distanza_del_riquadro(profondita, x1, y1, x2, y2):
    """Profondita' (metri) di un oggetto: mediana della profondita' nel CENTRO del riquadro.
    Solo il centro perche' ai bordi c'e' spesso lo sfondo; la mediana ignora i pixel strani."""
    larghezza, altezza = x2 - x1, y2 - y1
    pezzo = profondita[int(y1 + 0.3 * altezza):int(y2 - 0.3 * altezza) + 1,
                       int(x1 + 0.3 * larghezza):int(x2 - 0.3 * larghezza) + 1]
    if pezzo.size == 0:
        return None
    return float(np.median(pezzo))


def trova_ostacoli(modello, img, profondita, cam):
    """Fa girare YOLO su un'immagine e, per ogni auto o pedone, calcola dove si trova.

    cam = CameraModel di camera.py (meglio se letto da camera_info.json).
    Restituisce una lista di dizionari con: classe, nome_yolo, confidenza, riquadro (x1, y1, x2, y2),
    profondita (m), avanti (m davanti all'asse posteriore), laterale (m, + SINISTRA / - destra),
    davanti_a_noi (True se e' nella nostra corsia). Se la profondita' manca, i tre valori sono None.
    """
    risultato = modello(img, conf=CONFIDENZA_MINIMA, verbose=False)[0]
    ostacoli = []
    for riquadro in risultato.boxes:
        nome_yolo = modello.names[int(riquadro.cls)]
        if nome_yolo not in CLASSI_UTILI:
            continue                                 # es. semafori, panchine: non ci interessano
        x1, y1, x2, y2 = [int(v) for v in riquadro.xyxy[0].tolist()]
        o = {"classe": CLASSI_UTILI[nome_yolo], "nome_yolo": nome_yolo,
             "confidenza": float(riquadro.conf), "riquadro": (x1, y1, x2, y2),
             "profondita": None, "avanti": None, "laterale": None, "davanti_a_noi": False}
        distanza = distanza_del_riquadro(profondita, x1, y1, x2, y2)
        if distanza is not None:
            # dal centro del riquadro + profondita' alla posizione in base_link (asse posteriore)
            x, y, _ = cam.pixel_depth_to_vehicle((x1 + x2) / 2, (y1 + y2) / 2, distanza)
            o.update(profondita=distanza, avanti=float(x), laterale=float(y),
                     davanti_a_noi=bool(abs(y) < LARGHEZZA_CORSIA / 2))
        ostacoli.append(o)
    return ostacoli


def disegna_ostacoli(img, ostacoli):
    """Disegna riquadro e testo (nome, distanza dall'asse posteriore, DAVANTI) per ogni ostacolo."""
    import cv2
    for o in ostacoli:
        x1, y1, x2, y2 = o["riquadro"]
        testo = f"{o['nome_yolo']} {o['confidenza']:.2f}"
        if o["avanti"] is not None:
            testo += f" | {o['avanti']:.1f} m"
            if o["davanti_a_noi"]:
                testo += " | DAVANTI"
        colore = COLORI[o["classe"]]
        cv2.rectangle(img, (x1, y1), (x2, y2), colore, 2)
        cv2.putText(img, testo, (x1, max(y1 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colore, 2)
    return img
