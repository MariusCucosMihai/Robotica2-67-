# Audit copertura mappa Erebus v26

Fonti: [regole ufficiali di mapping](https://erebus.rcj.cloud/docs/rules/mapping/) e [regole token](https://erebus.rcj.cloud/docs/programming/wall-tokens/). Audit del codice in `src/mapping.py`, `src/floor_detection.py`, `src/sensors.py`, `src/maze_controller.py`.

## Tutti gli elementi della matrice

La matrice ha `(4H+1) × (4W+1)` celle: celle interne dei quattro quarter-tile, segmenti dei bordi e vertici. Sono significative le posizioni non zero; un falso positivo penalizza quanto un elemento mancante. La matrice può essere ruotata di 90° e viene allineata sullo start.

| Elemento | Codice regole | Stato nel codice attuale |
|---|---:|---|
| Parete | `1` | In lavorazione: il grafo di navigazione mantiene `wall/open/hole/unknown`; la matrice separata raccoglie i cinque campioni del bordo dalle letture individuali dei sensori durante il movimento e dal GPS. Una chiusura del grafo da ToF non colora più automaticamente tutto il bordo. Copertura dei segmenti/vertici ancora da calibrare in Webots, quindi mezze pareti e curve non sono ancora validate. Nel movimento il singolo frontale rileva una mezza parete; la classificazione del lato resta separata. |
| Tile vuota/void, celle senza elemento | `0` | Default corretto, ma bounds derivati dalle sole tile visitate/classificate possono tagliare il maze. Void non va inventato come muro. |
| Buco | `2` | Rilevamento colore e registrazione tile/edge presenti; calibrazione e posizione devono restare coerenti con il sensore frontale. |
| Swamp | `3` | Classificazione colore esplicita, ma variabilità illuminazione e marroni diversi restano da verificare. |
| Checkpoint argento | `4` | Codice matrice presente, classificatore non lo emette: al momento cade nel generico `floor`. |
| Start | `5` | Presente, ancorato alla posa di avvio. |
| Cubo/ostacolo interno tile | `x` | Codice matrice presente ma non c'è classificazione/posizione d'ostacolo; l'ostacolo frontale è trattato come edge wall. |
| Passaggio blu (Area 1↔2) | `b` | Classificatore restituisce `blue passage`, mapper lo codifica `b`; verificare posizione e orientamento dell'area. |
| Passaggio giallo (1↔3) | `y` | Classificatore presente, encoding presente. |
| Passaggio verde (1↔4) | `g` | Classificatore presente, encoding presente; non supporta il riempimento Area 4. |
| Passaggio viola (2↔3) | `p` | Classificatore presente, encoding presente. |
| Passaggio arancione (2↔4) | `o` | Classificatore presente, encoding presente; non supporta il riempimento Area 4. |
| Passaggio rosso (3↔4) | `r` | Classificatore presente, encoding presente; non supporta il riempimento Area 4. |
| Token parete vittima Φ/Ψ/Ω | `H/S/U` | Prototipo CV stampa candidati; integrazione `wall_tokens` recente scrive codice nel **centro** del lato, non stima quarter più vicino. Identità e fake 3D non convalidati. |
| Target cognitivo concentrico | `F/P/C/O` | Somma colori provvisoria; confidence e geometria non convalidate. Posizione muro approssimata al centro. |
| Area 4 (tutte celle, bordi e vertici) | `*` | Non supportato: nessuna segmentazione/assegnazione aree né riempimento `*`. |
| Curva Area 3 | vertice `0` come regola speciale | Non supportato: niente segmenti curvi né vertice locale. |
| Più token sullo stesso muro | stringa concatenata | Supporto dati in set, serializzazione alfabetica; non rispetta ancora l'ordine spaziale alto-basso, sinistra-destra richiesto. |
| Token fake/target cognitivo con somma non 0..3 | omesso | Non distinguibile in modo affidabile; prototipo potrebbe dare falsi positivi. Non promuovere i candidati deboli alla mappa ufficiale. |
| Tile di contatto/caricamento | nessun codice dedicato nelle regole di mapping | Il vecchio classificatore inventava `k`, che non è un valore ammesso; ora resta pavimento `0` salvo che un altro elemento ufficiale (p.es. passaggio) venga riconosciuto. |

## Problema specifico: mezza parete e ostacolo centrale

`MazeMap.edges[tile][direction]` memorizza ancora un solo stato per lato per la pianificazione; `wall_segments` è un livello geometrico separato con cinque posizioni per lato. I campioni sono proiettati usando la posa GPS e la coordinata locale della tile. Un ostacolo rilevato dal fronte blocca l'arco per ripianificare, ma non viene disegnato come muro intero. Il modello di proiezione non è ancora calibrato per ogni sensore/rotazione e va confrontato con mondi noti prima di fidarsi del punteggio.

La documentazione Erebus dice che i valori sono distanze in metri dalla posizione del sensore (non dal centro robot) e mostra 7 cm come soglia d'esempio. Nel nostro modello i due sensori anteriori guardano parallelamente in avanti. Il controller usa quindi le due letture individuali per la sicurezza; mediare i valori per la sola osservazione del lato non deve disattivare l'arresto quando una mezza parete intercetta un solo raggio. Anche il valore `0` è una distanza valida, non un sensore mancante.

Per il cubo interno, le regole mostrano `x` ai centri delle quattro quarter-tile interne della tile, non `1` sul bordo. Serve localizzare l'ostacolo rispetto alla tile e distinguere un blocco interno da un edge wall con camera/distanze e posa GPS. Il codice `x` è già emesso dal costruttore matrice se il terreno viene impostato a `obstacle`, ma nessun rilevatore lo imposta oggi. Il movimento si ferma e rientra al centro dell'ultima tile sicura quando entrambi i ToF frontali concordano; non dichiara quel passaggio come completato.

## Interventi necessari, in ordine

1. Separare `edge traversal state` (open/wall/hole/unknown, per navigazione) dalla `geometry map` a risoluzione quarter-tile: segmenti di parete e vertici indipendenti. La navigazione può continuare a bloccare un arco per sicurezza senza dichiarare che tutte le cinque celle del suo bordo siano parete.
2. Registrare ostacoli interni come feature con coordinate locali alla tile; emettere `x` solo quando localizzazione/visione concordano. Non convertire automaticamente ogni front collision in ostacolo né in muro: la collisione prova un impedimento, non la sua posizione geometrica.
3. Raccogliere scansioni da centro tile: distanze frontali/laterali e camere mentre il robot resta fermo; ruotare per viste multiple solo se la mappatura è incompleta e senza modificare la guida ordinaria tra tile.
4. Calibrare parete/edge e trasformazione sensori→quarter-cells in Webots, confrontando i frame sensori con la scena e la matrice gold. Non codificare coordinate dell'esempio `mapping_example_1` nel mapper.
5. Aggiungere checkpoint e riconoscimento Area 4; classificare aree/passaggi in base alle regole e propagare `*` a ogni cella Area 4, compresi i bordi.
6. Finire la calibrazione token: associa camera a lato e heading, posizione lungo muro, selezione del quarter più vicino, ordine concatenazione; smiley via dataset/ML come `docs/PIANO_ML_SMILEY.md`.
7. Validare la matrice simulata cella-per-cella contro i gold worlds e le regole edge case (mezzo muro, vertice, muro curvo, obstacle, passaggi/Area 4, token multipli, void). Registrare confusion/missing/false positive prima di ogni simulazione completa.

## Cosa non assumere

- Un front sensor vicino non dimostra un muro intero; può vedere l'estremità di una mezza parete o un cubo.
- Una tile irraggiungibile dietro una parete non significa che l'intero spazio sia vuoto: codificare solo ciò che la geometria osservata stabilisce. Le celle non occupate restano `0`.
- L'immagine del simulatore aiuta a orientarsi, ma non dà da sola coordinate quarter-tile o codici colori affidabili.
- Non cambiare il controllo di guida che ha portato il robot a completare il maze; la geometria si migliora nella mappa separata.
