# Piano ML per riconoscere gli smiley dei token Erebus

## Obiettivo

Classificare solo i token faccia 2D reali in triste/neutra/felice (`H/S/U`) nelle immagini delle camere laterali. Il modello deve restituire anche confidenza e rifiutare i casi ambigui. I token 3D fake non vanno riportati: la classificazione faccia da una sola immagine non basta a distinguerli.

## Strategia

1. **Raccogliere immagini reali prima di scegliere il modello.** Salvare i frame delle due camere durante le pause al centro delle tile. Creare un dataset manualmente etichettato con `sad`, `neutral`, `happy`, `fake_3d`, `no_token`, `partial/unclear`.
2. **Annotare il crop del token e la visibilità.** Per ogni crop salvare sorgente, camera, bounding box, percentuale visibile, distanza qualitativa, angolo/prospettiva e label. Includere esplicitamente casi in cui il token occupa oltre metà immagine o è tagliato ai bordi.
3. **Usare split per token/scena, non per frame.** Frame adiacenti dello stesso token non devono finire sia nel train sia nel test. Dividere train/validation/test per episodio o configurazione del mondo per misurare la generalizzazione.
4. **Baseline: classificatore piccolo sui crop.** Ridimensionare mantenendo l’aspect ratio e padding a 96×96 o 128×128; confrontare HOG+SVM e un CNN compatto. Le classi devono includere `unclear`/rifiuto via soglia, non forzare sempre una delle tre faccine.
5. **Augmentations realistiche.** Rotazioni 0–360°, prospettiva/affine, crop ai bordi, variazioni moderate di luminosità/contrasto e blur. Non deformare la curvatura della bocca con flip verticale; horizontal flip è ok perché le etichette sono invarianti.
6. **Valutare precisione prima del richiamo.** Per il punteggio Erebus, un falso report penalizza. Misurare confusion matrix, precision/recall per classe e tasso di rifiuto. Abilitare report automatico solo sopra la precisione concordata e con conferma da più frame.
7. **Esportare per runtime.** Preferire modello leggero compatibile con l’ambiente Python/OpenCV fornito da Webots. Verificare che dipendenze e modello siano presenti nel controller reale; se non è disponibile PyTorch/TensorFlow, convertire offline in ONNX e usare OpenCV DNN, oppure restare su HOG+SVM.

## Raccolta dati e strumenti

- Aggiungere una modalità diagnostica opt-in che salva immagini solo quando il robot è fermo e le camere sono aggiornate. Scrivere CSV/JSONL con percorso, label da assegnare, tile, camera e timestamp.
- Evitare salvataggi massivi dei frame vuoti: salvare solo candidati OpenCV o acquisizioni richieste esplicitamente.
- Preparare un piccolo annotatore locale che mostri crop e permetta di assegnare label e bounding box; mantenere gli originali immutati.
- Includere token ruotati e viste radenti; variare luci, pareti e distanza, compresi fake 3D.

## Integrazione runtime

1. Candidate detector individua token quadrati/ellittici; se il token è tagliato, conserva il bbox visibile e marca `truncated`.
2. Se serve, il robot acquisisce più immagini fermo al centro tile; non muove il robot per il riconoscimento iniziale.
3. Classificatore stima classe e probabilità; aggregare per stesso candidato tra frame con mediana/voto.
4. Registrare nel log e mappa solo la classe con soglia alta; altrimenti `uncertain`, nessun codice ufficiale.
5. Mappare il token sul bordo associato alla camera (sinistra/destra rispetto all’heading). Usare la posizione lungo il bordo per scegliere fra i tre slot quarto/sinistra-centro-destra; se la posizione non è calibrata, tenere il token diagnostico e non inviarlo alla scoring matrix.
6. Distingue fake 3D usando profondità/ToF o viste oblique, come previsto dalle regole; non inferire “vero” dalla sola forma frontale.

## Criteri di completamento

- Dataset con tutte le classi e casi tagliati/prospettici, split senza leakage.
- Test offline riproducibili e report con confusion matrix; precisione alta per ogni codice emesso.
- Log Webots mostra crop, classe, confidenza, stabilità tra frame e rifiuto dei casi incerti.
- Matrice finale contiene i token solo in celle muro corrette, nel corretto ordine se più token condividono un bordo.
- Verifica su world standard e world con fake; nessun report del fake come vittima reale.
