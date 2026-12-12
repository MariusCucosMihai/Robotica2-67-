# Robotica2-67- — handoff per i prossimi agenti

## Configurazione v10 con LiDAR

Il file `v10 (Lidar).json` è la configurazione scelta dall'utente: LiDAR attivo, sette sensori ToF, `camera_left` 64×40, `camera_right` 40×40, IMU e GPS. I toggle Gyro e Accelerometer sono spenti; il controller usa già l'orientamento dell'InertialUnit. Non alterare le risoluzioni delle camere senza richiesta.

`src/lidar.py` legge le distanze dai quattro strati del LiDAR, combinando per angolo il ritorno più vicino; non abilita la point cloud, che Erebus indica come più costosa da calcolare. In `src/maze_controller.py` la scansione rileva ostacoli sulla traiettoria centro-tile e, se un settore laterale ha spazio, introduce una deviazione laterale breve controllata dal GPS, quindi ritorna alla linea centrale. I ToF restano attivi per arresti ravvicinati e mappatura dei bordi. I log `motion_debug.jsonl` includono numero di punti utili, ostacolo davanti e lato di deviazione.

Questa integrazione va ancora validata in Webots sulla configurazione `v10 (Lidar).json`, in particolare l'altezza/rotazione del LiDAR e gli ostacoli interni alle tile. Se un ostacolo è troppo vicino o non c'è spazio laterale, evitare di forzare la deviazione: prima analizzare scan e GPS nei log. La lettura Erebus è 512 raggi per strato, frontale all'indice 0, senso orario, distanza in metri; il sensore va montato piatto in alto e non schermato dal corpo del robot. Fonte: https://erebus.rcj.cloud/docs/programming/sensors/lidar/.

## Stato e priorità

Repository: `C:\Users\Marius\Desktop\robocup\Robotica2-67-`.
Il robot ha raggiunto il 76,11% di correttezza mappa in una run; la guida tile-per-tile è considerata funzionante. Non cambiare la normale guida senza una ragione dimostrata dai log. L'utente richiede commit italiani brevi a fine lavoro e push dopo modifiche rilevanti.

Sorgente modulare in `src/`; `src/robot0Controller.py` è un bundle generato da `src/build_controller.py`.

## Modifiche già presenti nel working tree (non ancora committate)

- `src/token_detection.py` nuovo: prototipo OpenCV per Hough circles/contorni tagliati, classificazione sperimentale di faccine triste/neutra/felice e somma dei cinque colori per i target concentrici.
- `src/build_controller.py` include `token_detection` nel bundle.
- `src/maze_controller.py` acquisisce cinque frame delle camere laterali mentre è fermo al centro tile e stampa ipotesi ripetute con `[tokens]`.
- Bundle `src/robot0Controller.py` rigenerato dopo queste modifiche.

Queste rilevazioni sono ora collegate in via sperimentale alla mappa finale: `maze_controller.py` richiede la stessa ipotesi su più frame e `mapping.py` salva il codice sul bordo corrispondente e nello snapshot. La posizione viene forzata al centro del bordo; non è calibrata lungo il muro. La stima faccine è euristica a bassa affidabilità e i target concentrici non sono convalidati. Non descriverle come riconoscimento affidabile o completato. Il piano ML è in `docs/PIANO_ML_SMILEY.md`. Verificare `git status` prima di editare: non sovrascrivere o scartare le modifiche locali.

## Riconoscimento token: requisiti

Regole ufficiali v26:

- Vittime bidimensionali: Φ = H (sad), Ψ = S (neutral), Ω = U (happy); token 3D fake non vanno riportati.
- Target cognitivi: campionare cinque bande concentriche ai raggi 0, 0.3, 0.5, 0.7, 0.9 del raggio esterno. Valori B=+2, G=+1, Y=0, R=-1, K=-2; somme 0..3 => F/P/C/O, altre somme fake.
- La camera può vedere il target inclinato come ellisse; registrare più frame. Token vicini possono riempire gran parte del frame e risultare tagliati.
- I token sono al centro dei muri. Fare la scansione da fermi al centro di ogni tile (già agganciata in `run()`).
- Codici token sul muro: H/S/U/F/P/C/O. Le regole dicono di concatenare codici nello stesso slot da alto a basso, poi da sinistra a destra.

Fonti: https://erebus.rcj.cloud/docs/programming/wall-tokens/ e https://erebus.rcj.cloud/docs/rules/mapping/.

Prossimo lavoro: associa ogni camera a lato sinistro/destro rispetto all'heading; stima la posizione orizzontale del token nel frame e mappala alla cella 1/3/centrale del bordo tile, conservando direzione e codice. Integra i token in `MazeMap.submission_matrix()` e `snapshot()`. Richiedi conferma su frame multipli e alta confidenza; scarta fake/letture ambigue. La geometria/FOV delle camere va verificata in `erebus-26.1/game/protos/custom_robot.proto`. Non inviare messaggi di report token al supervisor senza verificare prima le regole di comunicazione e la confidenza.

L'utente ha chiesto anche di sostituire vecchie texture greche con faccine. Prima localizzare gli asset e controllare se le texture sono fornite dal progetto Erebus o generate dai world files. Non modificare la distribuzione Erebus o asset condivisi senza accertare che siano parte del workspace/progetto locale; preferire una patch locale facilmente reversibile. La cartella `erebus-26.1` è sorella del repository `Robotica2-67-`, non parte del suo git.

## Correzione bordi e movimento

La mappa in `src/mapping.py` memorizza edge `wall/open/hole/unknown`. L'utente ha chiesto di evitare che un tentativo fallito falsifichi un bordo. In `src/maze_controller.py`, un rilevamento frontale confermato prima del centro marca oggi `wall` con `force=True`; va distinto da timeout/stallo o da sensori ambigui. Solo una misura frontale concorde, ripetuta e geometricamente coerente deve chiudere l'arco; la sola mancata progressione non basta. Mantenere `unknown` finché non c'è evidenza valida. Una traversata completata è evidenza certa di `open`.

Movimento a GPS/encoder/IMU e rientro allo start quando `[done] no reachable unexplored frontier` sono presenti e funzionanti nell'ultima versione committata (`a867abe`). Non rimuovere il rientro. La correzione laterale automatica sotto 10 cm è stata rimossa in `f083982`: non reintrodurla.

Il rilevamento buco usa soglia assoluta 48 e soglia relativa 0.20; dai log pavimento normale RGB 152–220, bordo buco RGB circa 35, swamp RGB circa 128/101/55. Evitare di classificare pavimento grigio o swamp come buco.

## Mappa/submission

La mappa ufficiale è una matrice `(4H+1) × (4W+1)`. La matrice attesa fornita dall'utente è l'esempio Erebus `mapping_example_1`, 17×17. Il robot ha ottenuto 76,11%; la submission è in `C:\Users\Marius\Desktop\robocup\erebus-26.1\game\controllers\robot0Controller\submitted_map.json` dopo una run. La posizione del `5` per lo start risultava allineata; i token non venivano rilevati né inclusi. Checkpoint argentato non è distinguibile in modo affidabile dal pavimento con la sola 1×1 colour sensor: servono prove RGB/camera e calibrazione.

Il `submitted_map.json` runtime è generato fuori dal repository, quindi leggere la versione aggiornata dopo una nuova simulazione. La gold matrix dell'utente contiene token, checkpoint, swamp, buchi e pareti; non hardcodare le coordinate dell'esempio nel mapper, perché la mappa deve funzionare su maze diversi.

## Generazione e verifiche

Da `Robotica2-67-`:

```powershell
python src\build_controller.py
git diff --check
```

Il build aggiorna `src/robot0Controller.py` e il controller upload in `erebus-26.1/...`, che è esterno al repository Git corrente. Non eseguire suite di test salvo richiesta esplicita; i build e i controlli diff sono parte della consegna. Ispezionare `git status` e il diff prima del commit. Commit con messaggio italiano breve; push dopo una modifica sostanziale come richiesto dall'utente.

## Ultimo commit noto

`a867abe Riporta il robot alla tile iniziale` (push completato). Seguito da modifiche locali al riconoscitore descritte sopra.

## Audit completo della matrice

Leggere `docs/AUDIT_MAPPATURA_EREBUS.md` prima di intervenire sul mapping. Il grafo `MazeMap.edges` resta categoriale per la navigazione; `wall_segments` salva separatamente i campioni quarter-edge dalle letture ToF/GPS. Un frontale basso con l'altro libero è geometria parziale: non chiudere l'intero passaggio e non fare retrace per il solo ToF asimmetrico. Due frontali concordi per due campioni possono fermare il moto quando il planner LiDAR non trova un aggiramento. Zero distanza è valido. L'estrinseca/proiezione dei sensori va ancora calibrata contro le scene Webots. Cubo interno `x`, Area 4 `*`, curve/vertici e checkpoint restano incompleti. Le regole v26 non definiscono un codice per tile di contatto: non emettere valori inventati.

Piano smiley ML: `docs/PIANO_ML_SMILEY.md`. Il recente token detector è un prototipo, con mappatura token soltanto centrale e da calibrare; verificare sempre il working tree prima di sovrascrivere.

## Navigazione locale LiDAR e ostacoli parziali

La navigazione usa una griglia di occupazione GPS da 2 cm (`src/local_planner.py`) e A* locale per seguire waypoint intorno a muri parziali e ostacoli interni. Gli ostacoli vengono espansi di 5,5 cm (raggio circoscritto stimato del robot più margine) per evitare varchi che accettano un punto ma non il telaio; il percorso viene ricalcolato circa ogni 0,14 s. Se il centro nominale della tile risulta occupato, il planner prova una destinazione sicura entro 4,5 cm e registra il centro fisico raggiunto per eventuali rientri. Se non trova un percorso per oltre un secondo, blocca la transizione nel grafo di navigazione e ritorna al centro con GPS: i campioni geometrici del mezzo muro restano separati e la matrice di scoring non trasforma da sola tutto il bordo in muro. Lo stato della griglia serve al movimento, non va confuso con la matrice ufficiale di scoring.

Il LiDAR usa le righe verticali centrali (con 4 layer: 1 e 2), per ridurre ritorni da pavimento/soffitto nella griglia 2D. Da verificare in Webots che la disposizione dei layer del modello corrisponda a questa assunzione. I sette ToF v9 vengono fusi nella stessa griglia usando posizioni nominali (frontali ±2,5 cm, laterali ±4 cm, avanzamento sensore 2,5–4 cm); confrontarle con il modello Webots prima di ritoccare la calibrazione. Un singolo ritorno frontale asimmetrico non deve far arretrare il robot; i due ToF frontali concordi possono fermarlo se A* non trova un aggiramento. Una collisione/timeout da sola non chiude l'intera uscita.

Generazione verificata con `python src\\build_controller.py` e compilazione Python dei moduli/controller. La navigazione attorno agli ostacoli deve ancora essere confermata in simulazione; controllare nei log `lidar.waypoint`, `lidar.route_available` e `lidar.detour`, poi ispezionare `motion_debug.jsonl`.
