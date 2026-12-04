# Robotica2-67- - note per i prossimi agenti

## Obiettivo attuale

Il robot esplora il labirinto a tile, costruisce una mappa locale e deve evitare i buchi neri. Il sorgente modulare è in `src/`; il controller singolo caricato da Webots è `src/robot0Controller.py` e viene generato da `src/build_controller.py`.

Il viewer si avvia con `python src/map_viewer.py live_map.json`: apre `http://127.0.0.1:8765/` e aggiorna la mappa nel browser ogni 250 ms.

## Correzione del problema dei buchi

Il PDF `Regole.pdf` stabilisce che il bordo del buco è nero, si trova a 1,5 cm dalle tile vicine e che il robot deve evitarlo. Il sensore colore è montato nella parte anteriore e quindi deve rilevare il bordo prima che il centro del robot entri nella tile.

La protezione è in `src/floor_detection.py` e `src/maze_controller.py`:

- il frame del sensore colore viene aggiornato prima della lettura durante il movimento;
- invece di un solo pixel viene analizzata una patch centrale 3x3;
- viene mantenuto il pixel più scuro, così un bordo nero stretto non viene diluito dalla media del pavimento;
- una lettura molto scura blocca le ruote, marca l'arco corrente come `hole` e non chiama `advance_tile()`;
- il planner non considera più quell'uscita e ripianifica.

Il colore viene campionato all'inizio/arrivo della tile, dopo aver lasciato circa il 30% della tile e ogni 0,2 secondi mentre il robot si muove. La soglia considera anche una baseline adattiva del pavimento, utile quando il nero della mappa non è RGB `(0, 0, 0)`.

Ogni tile visitata salva anche il proprio centro GPS in `TilePose.centers`. Se durante il movimento viene rilevato un buco o un ostacolo, il controller ferma le ruote, torna in retromarcia entro `CENTER_TOLERANCE_M` dal centro della tile sicura e solo dopo ripianifica. Un ostacolo frontale chiude subito l'arco come `wall`, evitando di riprovare la stessa uscita.

Gli archi `unknown` sono ora candidati di esplorazione: una lettura distanza borderline non fa dichiarare la mappa completa. Durante l'attraversamento rettilineo entrambe le ruote ricevono esattamente lo stesso comando. I sensori laterali servono solo a mappare pareti/aperture e non devono modificare la velocità delle ruote; non usare trim fissi o correzioni GPS/IMU per il rettilineo.

Il rientro dopo buco/ostacolo usa il centro GPS della tile sicura e velocità uguali all'indietro. Non riutilizzare la vecchia correzione IMU senza verificare il segno sul modello Webots: era una possibile causa della deriva laterale dopo una svolta. I rientri stampano `[motion] returned to tile centre error=...` per verificare l'errore GPS reale.

Se il robot continua a cadere, verificare per prima cosa i valori RGB stampati con `[hazard]` e `[floor]`, la posizione/orientamento del `colour_sensor` nel JSON e che il bundle sia stato rigenerato.

## Pipeline del controller

1. `robot.py`: motori, GPS, IMU/gyro.
2. `sensors.py`: sensori di distanza v9 (`dsFL`, `dsFR`, ecc.) o fallback e-puck.
3. `floor_detection.py`: camere e classificazione del pavimento.
4. `mapping.py`: archi `wall/open/hole/unknown` e terreno delle tile.
5. `navigation.py`: BFS verso l'uscita aperta non visitata più vicina.
6. `maze_controller.py`: osserva, gira, ricontrolla e percorre una tile. Campiona il colore ogni 0,2 s e applica il trim della ruota destra durante la corsa; si assesta prima di avanzare la posa GPS.
7. `build_controller.py`: crea il file Python autosufficiente per l'upload.

## Regole tile rilevanti dal PDF 2027

- Tile standard: 12 cm x 12 cm.
- Buchi: bordo nero; vanno evitati e sono pareti virtuali per il tipo linear/floating.
- Palude: marrone; aumenta il consumo della batteria.
- Ostacolo: colore non specificato, massimo uno per tile, centro sulla tile.
- Checkpoint: tile argento.
- Tile di contatto: ciano; il robot deve restare fermo 5 secondi per cambiare batteria.
- Passaggi tra aree: una tile larga, colorata e con ingresso/uscita non ambigui. I colori sono quelli della sezione 3.4 del PDF.
- Il sensore colore serve per il pavimento; camere RGB e sensori distanza servono anche per pareti/ostacoli e token.
- Un LoP avviene se il robot cade in un buco o resta fermo almeno 20 secondi; il sistema lo riposiziona all'ultimo checkpoint o allo start.

La mappa ufficiale usa, per Area 1-3, `1` parete, `2` buco, `3` palude, `4` checkpoint, `5` start, `x` ostacolo, `k` contatto e codici specifici per i passaggi. L'attuale `MazeMap.render()` è un debug ASCII e non è ancora il formato di submission ufficiale.

## Procedura dopo ogni modifica

Dalla cartella `Robotica2-67-`:

```powershell
python -m py_compile src/*.py
python src/build_controller.py
```

Il secondo comando aggiorna sia `src/robot0Controller.py` sia il controller in `erebus-26.1/game/controllers/robot0Controller/robot0Controller.py`.

## Prossimi controlli consigliati

1. Testare una corsia con un buco davanti e verificare che la distanza GPS resti sotto una tile e che l'arco diventi `hole`.
2. Calibrare `HOLE_BRIGHTNESS_THRESHOLD` e `HOLE_DARK_PIXEL_THRESHOLD` usando i log RGB reali, senza abbassare la soglia al punto da perdere il bordo nero.
3. Aggiungere test con oggetti finti dei sensori per `FloorSensor.is_hole()`, `MazeMap.set_hole_ahead()` e il fatto che la posa non avanzi.
4. Implementare la submission della matrice ufficiale e la gestione esplicita di checkpoint, batteria/contact tile, passaggi e ostacoli.
5. Rigenerare sempre il bundle prima di eseguire Webots.
6. Avviare il viewer dalla stessa cartella di lavoro del controller, oppure passargli il percorso assoluto del `live_map.json`.
