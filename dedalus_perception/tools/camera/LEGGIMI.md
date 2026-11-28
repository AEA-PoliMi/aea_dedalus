# DEDALUS · Percezione · tools/camera

Gli script per **registrare i dati in CARLA** e fare le prime prove con **YOLO**.
Tutti si lanciano **da questa cartella** (`dedalus_perception/tools/camera`).

| File | Cosa fa | Serve CARLA? |
|---|---|---|
| `comune.py` | **Impostazioni e funzioni comuni** (mappa, camera, LiDAR, YOLO). Non si lancia: lo usano gli altri | — |
| `01_registra.py` | **Registra** una sessione: l'auto guida e salva foto, profondità, segmentazione, LiDAR | Sì |
| `02_riconosci.py` | **Analizza dopo**: YOLO sulle foto già salvate + posizione degli ostacoli | **No** (va anche su Kaggle) |
| `03_demo_live.py` | **Diretta**: YOLO mentre l'auto guida, solo per fare un video | Sì |
| `04_test_sensori.py` | **Diagnosi**: controlla se CARLA manda le immagini | Sì |
| `camera.py` | Modello matematico della camera: pixel ↔ metri in `base_link` | — |
| `camera_info.json` | Esempio; quello vero lo scrive `01_registra.py` in ogni sessione | — |

**Dove si cambia cosa:**
- mappa, `HOST`, camera, LiDAR, modello YOLO → **solo in `comune.py`**;
- nome della sessione, meteo, punto di partenza, numero di foto → in cima a **`01_registra.py`**;
- la sessione da analizzare → in cima a **`02_riconosci.py`**.

---

## Installazione (una volta sola)

```
pip install carla==0.9.16 numpy opencv-python ultralytics
```
Serve Python 3.10, 3.11 o 3.12. Su Kaggle basta `pip install ultralytics`.

---

## 1. Registrare i dati (`01_registra.py`)

1. Avvia CARLA: `C:\CARLA_0.9.16\CarlaUE4.exe -windowed -ResX=640 -ResY=480 -quality-level=Low`
   (apre già `Town10HD_Opt`, per questo in `comune.py` c'è `CARICA_MAPPA = False`).
2. In un altro terminale:
   ```
   & $HOME\carla-venv\Scripts\Activate.ps1
   cd <cartella della repository>\dedalus_perception\tools\camera
   python 01_registra.py
   ```

Ogni lancio registra **una sessione**. Per dividere i dati in modo onesto servono sessioni diverse:

| Lancio | `NOME_SESSIONE` | `PUNTO_PARTENZA` | `METEO` | `SEME` |
|---|---|---|---|---|
| 1° | `train_s01` | 1 | `ClearNoon` | 1 |
| 2° | `val_s01` | 30 | `ClearNoon` | 6 |
| 3° | `test_s01` | 60 | `WetNoon` | 7 |

Risultato, in `dati/<NOME_SESSIONE>/` (la cartella `dati/` non va su Git: si condivide su Drive):
```
camera_info.json             numeri della camera, del LiDAR e misure esatte dell'auto
info.csv                     per ogni foto: tempo, velocità, posizione, e_y ed e_psi VERI
rgb/000000.png               foto a colori
profondita/000000.npy        distanza in metri di ogni pixel (lungo l'asse della camera)
segmentazione/000000.png     numero della classe di ogni pixel (24 = linea della corsia)
segmentazione/000000_colori.png   la stessa cosa a colori, da guardare
lidar/000000.npy             punti 3D: x, y, z, intensità (assi di CARLA, y verso destra)
```

**PC con poca memoria video (2–4 GB):** in `comune.py` metti `MAPPA = "Town02"` e `CARICA_MAPPA = True`;
in `01_registra.py` metti `USA_LIDAR = False` e `USA_SEGMENTAZIONE = False`.

---

## 2. Riconoscere auto e pedoni (`02_riconosci.py`)

In cima cambia `CARTELLA` (per esempio `"dati/train_s01"`), poi `python 02_riconosci.py`.

Per ogni ostacolo calcola, con `camera.py` e il `camera_info.json` della sessione:
- `avanti_m`: metri **davanti all'asse posteriore** (`base_link`, quello che vuole Control);
- `laterale_m`: metri a **sinistra (+)** o a destra (−);
- `davanti_a_noi`: `True` se è entro metà corsia (1,75 m).

Salva in `risultati_<sessione>/`: le immagini con i riquadri, `video.mp4` e `rilevamenti.csv`.

**Su Kaggle:** carica la sessione come dataset, e insieme a `02_riconosci.py` anche `comune.py` e `camera.py`.
Metti `CARTELLA` sul percorso in `/kaggle/input/...` e `CARTELLA_RISULTATI` in `/kaggle/working/...`.

---

## 3. Demo dal vivo (`03_demo_live.py`)

Con CARLA aperto: `python 03_demo_live.py`. Mostra una finestra (ESC per fermare) e salva `demo_live.mp4`.

---

## Se qualcosa non va

- **Fermo su "Carico la mappa"** → CARLA non è avviato, oppure `HOST` in `comune.py` è sbagliato.
- **`ModuleNotFoundError: comune`** → non sei nella cartella `tools/camera`: fai prima `cd` lì.
- **Si blocca dopo "Auto nel traffico"** (cartelle create ma vuote) →
  1. lancia `python 04_test_sensori.py`;
  2. se le immagini arrivano, il problema è il peso: in `01_registra.py` spegni LiDAR e segmentazione;
  3. se la porta 2001 non è raggiungibile, CARLA non riesce a mandare le immagini allo script.
