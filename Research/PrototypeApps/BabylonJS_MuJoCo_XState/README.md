# Prototipo: corsa, inseguimento, palleggio, bagher e passaggi in squadra (Babylon.js + MuJoCo + XState)

> **Partita (KDP-80/81)**: all'avvio l'app mostra il campo completo con rete elastica e due squadre
> (1–6 uomini per lato), con al massimo tre tocchi, alzata e schiacciata, altezza e tensione della
> rete regolabili. L'allenamento descritto qui sotto resta disponibile come seconda modalità.
> Dettagli e limiti: [`PARTITA.md`](PARTITA.md).

> **Squadra in cerchio e passaggi casuali (KDP-67/68)**: il numero di uomini si cambia
> dall'interfaccia (1–6, anche durante l'esecuzione). Gli uomini stanno su un cerchio di
> circonferenza ≈ 5 m × N rivolti verso il centro e si passano **un solo pallone fisico**: a ogni
> rilancio il destinatario è estratto a caso fra tutti (lanciatore incluso) e il rilancio è diretto
> davvero verso il suo punto di ricezione; interviene solo l'uomo più vicino al punto di ricaduta
> stimato, gli altri mantengono la formazione. Ogni uomo ha macchina a stati, controllore e moto
> propri; solver, pallone e ciclo fisico restano unici. Con un uomo il comportamento è identico a
> prima (validazione di 60 s identica). Regole, architettura, cambi di N, limiti:
> [`SQUADRA.md`](SQUADRA.md).

> **Locomozione parametrica e recupero del pallone (KDP-65)**: in questa versione l'atleta si sposta
> nel piano (direzione continua a 360°, yaw separato dalla traslazione) e insegue il punto di
> ricezione, perché ogni rilancio riceve una piccola deriva orizzontale casuale. Un pallone perso
> cade fino al pavimento, ne compare uno nuovo dall'alto e il palleggio riprende senza fermare la
> simulazione. API riutilizzabile, parametri, ciclo di vita, risultati e limiti:
> [`LOCOMOZIONE.md`](LOCOMOZIONE.md). Da qui in poi i moduli di questa cartella **divergono** dalla
> versione Three.js, che non è stata modificata.

> **Seconda versione** del prototipo [`ThreeJS_MuJoCo_XState`](../ThreeJS_MuJoCo_XState/), con
> **Babylon.js al posto di Three.js** e texture in stile videogioco per l'atleta e per il pallone
> (richiesta del 14 dicembre 2026). Modello MJCF, solver, controllore, cinematica inversa,
> macchina XState, telemetria e HUD sono gli stessi file della versione Three.js, copiati senza
> modifiche (salvo il titolo della pagina): cambiano la vista (`src/view/`), le porte di Vite e i
> primi piani aggiunti allo smoke test. Le due cartelle sono indipendenti: una modifica a un modulo
> condiviso va riportata in entrambe. La validazione fisica di 60 s dà risultati
> identici a quelli della versione Three.js, a parte i tempi di esecuzione (vedi `VALIDATION.md`).

Applicazione browser locale: un atleta articolato corre (sul posto o spostandosi per inseguire il
pallone) e rilancia ripetutamente un pallone da pallavolo. Ricezione e rilancio avvengono con la schiena leggermente inclinata
all'indietro e le mani davanti e sopra la fronte, nella direzione dello sguardo. Dopo ogni
rilancio le braccia tornano a riposo lungo i fianchi e risalgono in posa di ricezione con
margine prima che il pallone ricada. La quota target nominale è `zTestaRiferimento + 2·H`
(≈ 5,40 m dal suolo); a ogni rilancio la quota viene estratta da una gaussiana con
σ = 1/3 m (±1 m = 3σ). La fisica è calcolata dal **solver MuJoCo WASM ufficiale**
(`@mujoco/mujoco` 4.1.0, build single-thread); Babylon.js disegna le pose lette dal solver;
XState governa l'applicazione e due sottomacchine concorrenti: la locomozione (andatura e appoggio:
attesa reattiva, camminata a 360°, rotazione, corsa orientata, frenata, salto) e la gestione
del pallone. Una **cinematica inversa generica del corpo** (`src/ik/bodyIK.ts`) permette al codice
applicativo di esprimere una «volontà» su un nodo del corpo (posizione, velocità o accelerazione,
orientamento di un asse): il modulo la traduce in comandi per gli attuatori, rispettando limiti
articolari e distanze tra i segmenti, mentre gravità, contatti, urti e reazioni vincolari restano
al solver. I segmenti del corpo collidono tra loro: nessuna compenetrazione libera.

> Dimostrazione meccanica controllata: **non** è un modello clinico, né una simulazione di
> muscoli, né equilibrio libero o locomozione biomeccanicamente validata (vedi «Limiti»).

Specifica: [`SPEC.md`](SPEC.md) (specifica originale: vale integralmente, con Babylon.js al posto
di Three.js come renderer). Esiti delle verifiche: [`VALIDATION.md`](VALIDATION.md).
Spiegazione dettagliata del codice per chi non conosce MuJoCo, XState e Babylon.js:
[`GUIDA_AL_CODICE.md`](GUIDA_AL_CODICE.md).

## Avvio rapido

Requisiti: Node.js ≥ 20 (verificato con 24.24.0) e npm ≥ 10 (verificato con 11.19.1). Nessun
backend, nessun servizio remoto, nessuna CDN a runtime: il `.wasm` è servito localmente da Vite.

```sh
cd Research/PrototypeApps/BabylonJS_MuJoCo_XState
npm ci                 # installazione pulita dal lockfile (versioni fissate)
npm run dev            # http://127.0.0.1:5174
```

| Comando | Cosa fa |
| --- | --- |
| `npm run typecheck` | `vue-tsc --noEmit` su sorgenti, test e script |
| `npm test` | Vitest: unità (moto generico nel piano, stato locomotorio deterministico: attesa senza deriva, soglia 4 km/h, otto direzioni con yaw ≠ 0, passi laterali e all'indietro, direzione locale in rotazione, allineamento prima della corsa, frenata/arrivo, reset/pausa, indipendenza tra atleti; intercettazione, deriva, IK della gamba, IK analitica e generica, target gaussiano, ring buffer, passo fisso, macchina XState con recupero e osservazioni di squadra, aggiornamento HUD per frame, viste MuJoCo in cache, texture procedurali, formazione, destinatario e ricevitore) + test con il solver reale (passo misurato nel solver: slittamento del piede in attesa, camminata a 4 km/h in 5 direzioni, rotazione, corsa e frenata; locomozione fisica, palleggio con deriva, recupero del pallone, squadra: passaggi fra uomini diversi, un solo ricevitore, presa esclusiva, cambi di N e ciclo di vita) |
| `npm run validate` | 5 s di riscaldamento + 60 s simulati con il solver reale → `validation/results.json`; direzioni e rotazione manuali, palleggio con yaw ≠ 0, 60 s con 4 palle perse → `validation/locomotion.json`; squadra: 60 s per N = 2…6 e cambi dinamici di N → `validation/team.json`; passo nel solver (8 scenari, slittamento, appoggi, postura) → `validation/gait.json`; bagher e scelta automatica, 1 e 4 uomini → `validation/bagher.json` |
| `npm run build` | typecheck + build di produzione in `dist/` |
| `npm run preview` | serve `dist/` su http://127.0.0.1:4174 |
| `npm run smoke` | smoke test in Chromium reale (Playwright) sulla build → `validation/smoke.json` + screenshot |
| `npm run smoke:gait` | smoke del passo in Chromium reale: attesa reattiva, camminata laterale a 4 km/h, ri-orientamento, corsa con volo, frenata e ritorno in attesa (HUD e screenshot laterali) → `validation/smoke-gait.json` + `screenshot-attesa-reattiva.png`, `screenshot-camminata-laterale.png`, `screenshot-riorientamento.png`, `screenshot-corsa-volo.png`, `screenshot-frenata.png`, `screenshot-ritorno-attesa.png` |
| `npm run filmstrip` | 12 fotogrammi laterali (33 ms) della corsa a regime nell'app reale, da confrontare con il video di riferimento → `validation/filmstrip-corsa.png` (+ `.json`; opzioni `FILMSTRIP_SPEED`, `FILMSTRIP_FRAMES`, `FILMSTRIP_STEP_MS`, `FILMSTRIP_NAME`) |
| `npm run smoke:team` | smoke test della squadra in Chromium reale (porta 4175): numero di uomini da tastiera e pulsanti, valori non validi, uomo selezionato, cambi di N in esecuzione e in pausa, passaggi nel MuJoCo del browser, reset → `validation/smoke-team.json` + screenshot `screenshot-squadra-*.png` |
| `npm run smoke:match` | smoke della partita in Chromium reale (porta 4178) → `validation/smoke-match.json` + `screenshot-partita-*.png` |
| `npm run gpu-load` | fotogrammi, draw call, pixel e tempo del processo GPU a scena ferma e in corsa → `validation/gpu-load-dopo.json` (prima `npm run build`) |
| `npm run profile` | profilazione del frame (fisica, HUD, render, draw call) in Chromium → `validation/profile-swiftshader.json`; analisi in [`../PROFILAZIONE_FRAME_RATE.md`](../PROFILAZIONE_FRAME_RATE.md) |

Le porte (5174 e 4174) sono diverse da quelle della versione Three.js (5173 e 4173): le due
versioni possono girare insieme.

Per lo smoke test serve il browser di Playwright: `npx playwright install chromium`. Su macchine
senza le librerie di sistema di Chromium vedi la nota in `VALIDATION.md`.

## Interfaccia

Pannello **Squadra** (vedi [`SQUADRA.md`](SQUADRA.md)): campo «Numero di uomini» (1–6, Invio o uscita
dal campo per applicare) con pulsanti − / +, messaggio di esito (valore vuoto rifiutato, valori fuori
limite o non interi portati entro i limiti), selettore «Uomo selezionato» (HUD, telecamera e comandi
manuali si riferiscono a lui). Con più uomini: pannello **Ruoli nella squadra** (raggio del cerchio,
ultimo rilancio lanciatore → destinatario, ricevitore, conteggi dei passaggi, tabella per uomo con
ruolo, fase delle braccia e distanza dal posto) e, nella scena, maglie colorate per uomo, anelli a
terra per ruolo, anello blu sull'uomo selezionato e croci sui posti in formazione.

Italiano predefinito (`src/i18n/it.ts`). Controlli: **Avvia / Pausa / Riprendi**, **Reset**,
velocità **0,25× / 1×** (cambia solo quanto tempo simulato si consuma per frame, non `dt`),
**scheletro e giunti** on/off, **esporta telemetria JSON**. Pannello **Locomozione**: modalità
automatica (insegue il pallone, predefinita) o manuale (direzione 0–359° in riferimento locale o
mondo, velocità, orientamento mantenuto / verso la marcia / yaw fisso, *Ferma*), pulsante **Forza
palla irraggiungibile** (scenario di recupero verificabile), camera che segue l'atleta. HUD
**Locomozione e pallone**: posizione, yaw, velocità, politica di moto, esito dell'inseguimento,
punto previsto di ricezione, pallone attivo (generazione e stato), palle perse / nuove palle, deriva
dell'ultimo rilancio, andatura e velocità richiesta (soglia della corsa 4 km/h, «in
ri-orientamento» finché il corpo non guarda dove va). HUD principale: stato, andatura e appoggio
(doppio appoggio, appoggio sx/dx, volo solo in corsa/frenata/salto), piedi al suolo secondo i contatti del
solver, fase di braccia e mani, stato del pallone (in salita, in discesa, nelle mani), impatto
previsto, tempo simulato, target del rilancio corrente e target nominale, quota reale del
pallone, riferimento testa (eretta) e testa attuale, apice dell'ultimo ciclo rispetto al suo
target, contatto, presa attiva, assistenza orizzontale, esito della volontà di sguardo dell'IK
(realizzabile / al limite del collo / non richiesta), contatti tra segmenti del corpo nell'ultimo
passo con la compenetrazione massima, modalità di stabilizzazione, fps e durata tick p50/p95. In pausa l'HUD mostra le fasi conservate nella history della macchina.

Pannello **Macchina a stati (XState)**: albero completo degli stati ricavato dalla definizione
della macchina, con gli stati attivi evidenziati (● e grassetto, `aria-current` sulle foglie),
le regioni concorrenti marcate «∥» e, in pausa, gli stati conservati nella history (◐). Sotto,
le ultime 8 transizioni per regione (App, Corsa, Pallone, Braccia) con il tempo simulato.

Nella scena: asse di palleggio tratteggiato (verticale del punto ideale di ricezione, davanti alla
fronte: segue posizione e yaw del corpo), anello rosso alla quota target del rilancio corrente con
anelli ±0,25 m (si spostano a ogni rilancio), anello grigio al target nominale e anelli grigi chiari
agli estremi ±1 m, anello viola al riferimento testa, anello ciano a terra sotto il pallone. Durante
l'inseguimento: anello a terra nel punto previsto di ricezione e croce nel bersaglio del bacino
(verdi se raggiungibili, arancio altrimenti); freccia a terra = orientamento del corpo. Camera
orbitabile (trascina / rotella).

Accessibilità: pulsanti e controlli nativi con etichette, ordine di tabulazione logico (il primo
Tab porta su «Avvia»), focus visibile (contorno arancione), regioni `role=status/alert` per
caricamento ed errori, contrasti scuri su fondo chiaro, layout a colonna sotto 900 px,
animazione dello spinner disattivata con `prefers-reduced-motion`.

Stati leggibili: caricamento WASM con messaggio, errore di caricamento (fatale), WebGL non
disponibile (messaggio esplicito), target irraggiungibile (arresto) e divergenza numerica (NaN/Inf o
avvisi di instabilità di MuJoCo, stato di errore). Il pallone perso (mancato, a terra, o rilancio
fallito per contatto oltre 200 ms) **non** ferma più la simulazione: l'HUD mostra la caduta, l'arrivo
a terra e la nuova palla, e il palleggio riprende. La palla persa non scompare: rimbalza e rotola
come un pallone da pallavolo (restituzione ~0,75, attrito, rotolamento, aria) e resta nella scena;
il pannello conta i «Palloni persi in campo». Atleta, tempo e storico non vengono mai azzerati
da soli: il reset completo resta esplicito (**Reset**). Il cambio di scheda (tab nascosta) mette in
pausa.

## Architettura

```
src/
  model/athlete.xml       MJCF versionato (atleta + pallone + presa + attuatori)
  model/team.ts           modello di squadra generato da athlete.xml (atleti con prefisso u{k}_, un solo pallone)
  model/config.ts         SimulationConfig tipizzata + releaseSpeed()
  fundamentals/contract.ts contratto generico di un fondamentale: storyboard di fasi, intenzioni, avanzamento, varianti
  fundamentals/palleggio.ts definizione del palleggio (fasi, posture, ricezione, colpo, tempi), immutabile (PALLEGGIO.md)
  fundamentals/bagher.ts    definizione del bagher (piano degli avambracci, piegata, colpo), immutabile (BAGHER.md)
  fundamentals/spike.ts     definizione della schiacciata (rincorsa, salto, colpo), immutabile (SCHIACCIATA.md)
  controller/platform.ts   piano del bagher: geometria di avambracci e spalle, rimbalzo, profilo del colpo
  sim/technique.ts         scelta palleggio/bagher, una per ricezione, casuale e riproducibile
  fundamentals/adapters.ts adattatori del palleggio verso statechart, locomozione e inseguimento
  physics/engine.ts       PhysicsEngine: init modello, passo, contatti, attuazione, presa, snapshot, dispose
  locomotion/planarMotion.ts moto generico di un corpo nel piano (contratti, limiti, politiche; senza Babylon/MuJoCo)
  locomotion/mujocoRoot.ts adattatore MuJoCo del root planare (posa misurata, comandi root_x/y/yaw)
  controller/gait.ts      geometria e IK/FK delle gambe, contratto dei riferimenti di gambe e bacino
  controller/stepping.ts  passo con appoggi ancorati nel mondo (funzioni pure): cadenza, atterraggi, oscillazione, quota del bacino, braccia dell'andatura
  controller/locomotionState.ts stato locomotorio per atleta: intenzione → andatura (soglia 4 km/h, ri-orientamento prima della corsa), fase integrata, piedi, postura
  controller/intercept.ts inseguimento: punto previsto di ricezione → bersaglio del bacino (intenzione goTo)
  controller/kinematics.ts IK/FK analitica del braccio, apertura gomiti fattibile, cambio di riferimento
  controller/targets.ts   quota target per rilancio (gaussiana troncata) e deriva orizzontale per rilancio, riproducibili (mulberry32)
  controller/controller.ts JuggleController: esegue lo storyboard del fondamentale (riferimenti articolari, piano di contatto, rilascio, assistenza)
  controller/gestureState.ts stato del gesto per atleta (piano di contatto, sincronizzazione, pose di transizione)
  ik/bodyIK.ts            BodyIK: cinematica inversa generica del corpo (volontà su posizione/velocità/accelerazione/asse dei nodi)
  ik/bodyIntents.ts       volontà del palleggio espresse con BodyIK: sguardo verso il pallone, braccia (sperimentale)
  machine/simMachine.ts   statechart XState: app + sottomacchine locomozione (andatura × appoggio) / gestione del pallone
  telemetry/telemetry.ts  RingBuffer, campioni per tick, CycleMetrics, export JSON
  sim/simulation.ts       Simulation: coordinatore della squadra; un tick = osserva → macchine → controllori → solver
  sim/player.ts           Player: un uomo (attore XState, controllore, IK, root, moto) con identità stabile
  sim/formation.ts        formazione circolare (raggio 5·N/2π, posti equispaziati rivolti al centro), validazione di N
  sim/passing.ts          estrazione del destinatario (RNG riproducibile) e scelta del ricevitore più vicino
  sim/fixedStep.ts        accumulatore a passo fisso con limite di sottopassi
  app/runtime.ts          unico ciclo requestAnimationFrame, pausa su tab nascosta, export
  view/sceneView.ts       Babylon.js: palloni, luci e ombre, parquet, riferimenti, scheletro
  view/athleteMesh.ts     un uomo = una mesh con ossa rigide e un atlante di texture
  view/textures.ts        colori procedurali di pallone, atleta (maglia e numero) e parquet
  view/graphicsSettings.ts schema delle impostazioni grafiche: valori, limiti, preset, salvataggio
  view/postEffects.ts     effetti sull'immagine finita (alone, nitidezza, grana, FXAA)
  view/renderPolicy.ts    limiti di risoluzione e fotogrammi, qualità adattiva
  ui/App.vue              HUD e controlli (Vue 3)
  ui/GraphicsPanel.vue    pannello «Grafica», generato dallo schema
  ui/StateTreeNode.vue    albero degli stati con stati attivi e conservati in pausa
```

Contratti principali (in `physics/engine.ts`, `model/config.ts`, `telemetry/telemetry.ts`):
`SimulationConfig`, `ActuationCommand {tick, jointTargets}`, `ContactSample {tick, bodyA, bodyB, distance?}`,
`SimulationSnapshot {tick, time, bodyPoses, ballPosition, ballVelocity}`,
`CycleMetrics {apex, contactDuration, horizontalError, assisted, …}`.
Corpi, giunti, geom, siti, tendini, vincoli e attuatori sono risolti **per nome** con
`mj_name2id`; nessun indice presunto.

Sequenza di un tick (`Simulation.tick`, passo fisso `dt`):

1. legge dal solver contatti (con forze `mj_contactForce`), stato del pallone, testa, spalle,
   orientamento del tronco e piedi al suolo; calcola il tempo balistico all'impatto; avanza lo
   stato locomotorio di ogni uomo (fase, appoggi, postura) dal moto realizzato e dalla posa misurata;
2. il controllore valuta la decisione di rilascio; la macchina XState riceve `TICK` con
   l'osservazione e aggiorna locomozione e gestione del pallone (eventi e timeout sono contati in
   **tick simulati**); ogni cambio di stato per regione finisce nel registro delle transizioni;
3. il controllore calcola i riferimenti degli attuatori per la fase corrente; in ricezione e
   rilancio il riferimento del collo viene dalla volontà «guarda il pallone» risolta da `BodyIK`;
4. il simulatore attiva/disattiva la presa (solo dopo contatto reale) e l'assistenza orizzontale
   (solo con presa attiva in `contact`/`push`), poi esegue `mj_step`;
5. controlli di integrità (NaN/Inf prima e dopo il passo, avvisi BADQPOS/BADQVEL/BADQACC di
   MuJoCo, limite di forza della presa) e registrazione della telemetria.

Il renderer non è autorevole: a ogni frame copia `geom_xpos`/`geom_xmat` (e `xanchor`/`xpos`
per lo scheletro) dal solver. `dispose()` libera modello/dati WASM, buffer, geometrie,
materiali e contesto WebGL.

## Macchina a stati

```
sim
├─ loading · ready · paused · halted · error
└─ running                                   ∥ due sottomacchine concorrenti
   ├─ locomotion (andatura × appoggio, dallo stato locomotorio dell'atleta)
   │  ├─ ready | walking | turning ─ doubleSupport | leftStance | rightStance   (mai volo)
   │  ├─ running | braking         ─ doubleSupport | leftStance | rightStance | flight
   │  └─ jumping                   ─ doubleSupport | flight   (salto del fondamentale)
   └─ juggle (gestione del pallone)
      ├─ free                                 ∥ pallone libero
      │  ├─ ball: rising → falling            balistica (apice: vz < 0)
      │  └─ arms: lowering → rest → raising → load → anticipate … land   (palleggio in salto, PALLEGGIO.md)
      │           oppure platform → crouch → strike → (handling.impact) → follow   (bagher, BAGHER.md)
      │           oppure approach → takeoff → cock → swing → (handling.hit) → finish   (schiacciata, SCHIACCIATA.md)
      ├─ handling: contact → push → release   pallone nelle mani
      └─ recovery: dropping → grounded → respawn   pallone perso (vedi LOCOMOZIONE.md)
```

- **Locomozione** (KDP-75, dettagli in LOCOMOZIONE.md §0): andatura realizzata e appoggio del
  generatore di passo dell'atleta (`obs.gait`). Attesa reattiva e camminata hanno doppio appoggio
  e nessuno stato di volo; il volo esiste solo in corsa, in frenata dalla corsa e nel salto. I
  piedi al suolo misurati dal solver sono registrati a parte.
- **Palleggio in salto (KDP-72)**: con l'impatto vicino (`jumpSoon`) l'atleta carica le gambe
  (`load`), stacca e riceve il pallone in volo (`anticipate` → `contact` → `push` → `release`),
  accompagna il rilascio estendendo le braccia sopra la testa (`follow`, KDP-73), atterra
  ammortizzando a braccia alte (`land`) e, se il volo successivo è breve, ricarica senza
  abbassarle; con un volo lungo (`restWindow`) le braccia scendono e l'atleta torna all'andatura. Quota
  verticale del corpo cinematica (slide `root_z`), integrata con mani, inseguimento e tempi
  d'impatto; dettagli, mappatura dal video e limiti in PALLEGGIO.md. La descrizione seguente delle
  braccia vale per la variante sul posto (`palleggioSulPosto()`).
- **Braccia**: dopo il rilascio (`release` → `free`) le braccia scendono a riposo
  (`lowering`, 0,45 s) nella postura dell'andatura (`rest`: davanti al corpo, leggermente flesse,
  KDP-75). Quando il tempo balistico previsto
  fino alla quota di presa scende sotto `raiseDuration + prepMargin` = 0,45 + 0,25 s, salgono in
  posa di ricezione (`raising`, 0,45 s) e restano pronte (`anticipate`) almeno 0,25 s prima
  dell'impatto. Con un volo breve la risalita interrompe la discesa. Se l'inseguimento prevede il
  pallone irraggiungibile (`intercept = unreachable`), le braccia non risalgono: restano in `rest`,
  con la sola oscillazione dell'andatura, finché il pallone torna raggiungibile o viene perso; anche
  alla perdita (`recover`) restano basse, senza risalire verso il pallone che passa. Un
  contatto reale ha sempre la precedenza sulle transizioni delle braccia nello stesso tick.
- **Pallone**: `rising` → `falling` all'apice; in `handling` la regione balistica non esiste e il
  registro riporta lo stato «held».
- **Recupero**: pallone sotto la quota minima senza mani → `dropping` (caduta fisica, nessuna presa
  né forza; da qui il pallone rimbalza elastico); contatto col pavimento → `grounded`; dopo 0,3 s →
  `respawn`, in cui il simulatore passa la palla persa, con il suo moto, al deposito dei palloni a
  terra (dove continua a rimbalzare e rotolare), pone la nuova palla e invia `BALL_RESPAWNED` → `free` (pallone in discesa, braccia a riposo). Anche un
  contatto oltre il timeout (rilancio fallito) porta a `dropping`. La regione `locomotion` riporta
  andatura e appoggio dello stato locomotorio; la politica di moto nel piano dipende dalla fase
  delle braccia (vedi LOCOMOZIONE.md).
- **Pausa**: una history profonda figlia di `running` ripristina insieme locomozione e pallone (anche
  durante il recupero).

Telemetria della macchina (export JSON e `validation/results.json`): registro delle transizioni
(`{tick, time, region, from, to, event}`, ring buffer da 4096), tick trascorsi in ogni stato
foglia e numero di ingressi per stato. I campioni per tick includono anche fase della corsa,
stato del pallone, piedi al suolo e target corrente.

Loop: un solo `requestAnimationFrame` creato all'inizializzazione; Avvia/Pausa/Reset cambiano
solo lo stato della macchina (verificato: `activeLoops = 1` dopo avvii e reset ripetuti).
L'accumulatore consuma al massimo `maxFrameDelta = 0,1 s` reali per frame e al massimo
`maxSubstepsPerFrame = 100` passi; l'eccesso viene scartato (niente recuperi illimitati).

## Convenzioni

- Unità SI; MuJoCo Z-up e destrorso. Babylon è Y-up: la scena usa `useRightHandedSystem = true`
  e tutte le mesh stanno sotto un nodo radice ruotato di −90° attorno a X, che porta
  `(x, y, z)` MuJoCo in `(x, z, −y)` Babylon (rotazione propria, la destrorsità non cambia).
  Dentro la radice posizioni e rotazioni dei geom sono copiate dal solver senza conversioni;
  `setCameraView`/`cameraView` della vista accettano e restituiscono coordinate MuJoCo.
- A yaw 0 l'atleta guarda verso +X; sinistra = +Y (suffisso `_sx`), destra = −Y (`_dx`). Yaw in
  radianti attorno a +Z; direzioni di traslazione in riferimento `local` (corpo) o `world`.
- Quaternioni nell'ordine MuJoCo (w, x, y, z).
- «Testa di riferimento» = sito `sommita_testa` in posa eretta a t = 0 (1,80 m). Target
  nominale (centro del pallone): `zTestaRiferimento + 2·H = 5,40 m`, indipendente dal sobbalzo
  della corsa. **Non** è 2H dal suolo.
- **Target per rilancio**: al primo contatto di ogni ciclo si estrae
  `zTarget = 5,40 m + N(0, σ²)` con σ = 1/3 m, troncata a ±1 m (3σ, campioni oltre scartati e
  ripetuti). Generatore riproducibile (`targetSeed`), ri-inizializzato a ogni Reset. L'apice di
  ogni ciclo è confrontato con il **suo** target.
- **Asse di palleggio**: verticale fissa in `x = xTestaRiferimento + 0,03 m`, `y = 0`. Con la
  schiena inclinata all'indietro la testa arretra, quindi l'asse cade davanti alla fronte. Il
  pallone parte fermo su questo asse.
- Errore orizzontale = distanza in XY tra centro del pallone e asse di palleggio.

## Grafica e texture (`src/view/`)

La vista è **non autorevole**: a ogni frame copia posizione e orientamento di ogni geom
(`geom_xpos`, `geom_xmat` → quaternione) dal solver e disegna. Nessuna animazione propria.

- **Mesh**: una per uomo (`athleteMesh.ts`), costruita da tipo e dimensioni dei geom del modello; ogni
  geom è un osso rigido. Più una per pallone. Ombre da una luce direzionale (`ShadowGenerator` 1024 px,
  una sola lettura filtrata), più una luce emisferica; riflessi speculari spenti. Sono i valori predefiniti:
  si cambiano dal pannello, vedi [Impostazioni grafiche](#impostazioni-grafiche).
- **Texture procedurali**, generate all'avvio in JavaScript: nessun file immagine, nessun asset
  scaricato, nessuna licenza di terze parti. Stile «videogioco anni '90»: colori pieni, nessuna
  pretesa fotorealistica; le normal map sono spente (scelta di prestazioni) e si cuociono solo se attivate. Ogni texture è una funzione
  che per ogni texel restituisce un colore.
  - **Pallone**: pelle bianco avorio a **18 pannelli** nella disposizione classica (6 gruppi di 3
    strisce parallele, orientati a coppie perpendicolari), grana della pelle,
    usura, cuciture scure con punti trasversali e un piccolo marchio stampato. La
    texture ruota con il pallone: si vede la rotazione reale calcolata dal solver.
  - **Atleta**: maglia del colore di riferimento dell'uomo (`playerColors.ts`), con fasce e bordi più
    scuri; davanti e dietro il **numero dell'uomo (1–6), sempre bianco con contorno nero**;
    maniche corte, pantaloncini blu notte con riga laterale, calzettoni bianchi a righe, polsini,
    scarpe bianche con banda blu e suola in para; pelle con capelli, sopracciglia, naso,
    bocca e orecchie; occhiali sportivi scuri (il geom `g_visiera`).
  - **Parquet** di acero a doghe (tile 2 × 2 m ripetuto) con le righe del campo: linea di fondo
    dietro l'atleta, linee laterali e linea d'attacco. Le righe sono solo decorative.
- **Mappatura senza ipotesi sulle UV**: `detectSurfaceMap` ricava dai vertici di ogni mesh come le
  sue UV corrispondono a longitudine attorno all'asse e posizione lungo l'asse. Così le texture non
  dipendono dalle convenzioni interne dei builder di Babylon. Nella capsula di Babylon `v` è una
  lunghezza d'arco che esce da [0, 1] (−0,52…0,94): la vista lo riporta in [0, 1] sulla mesh.
- **Frame dei geom**: MuJoCo orienta l'asse z di un geom `fromto` da `to` verso `from`
  (verificato su `geom_quat`: tronco ruotato di 180° attorno a x, arti con rotazione identica).
  `inBodyFrame` riporta le texture nel frame del corpo: davanti = +x del corpo, e lungo l'asse
  `s = 0` al giunto. Così maniche, pantaloncini e numero restano al loro posto senza eccezioni per
  nome.
- **Scheletro**: marcatori dei giunti e segmenti tra le origini dei corpi, disegnati sopra le mesh
  (`renderingGroupId = 1`); con lo scheletro attivo il corpo diventa semitrasparente.
- **Accessibilità**: Babylon assegna al canvas `tabindex=1`, che lo porterebbe prima dei controlli;
  la vista imposta `canvasTabIndex = -1`, quindi il primo Tab raggiunge «Avvia». La camera si
  comanda col puntatore (trascinamento per ruotare, rotella per lo zoom), come nella versione
  Three.js.
- **Pulizia**: `dispose()` elimina scena (mesh, materiali, texture, ombre), motore WebGL e canvas.

## Impostazioni grafiche

Il pannello **Grafica** espone tutti i parametri della rappresentazione 3D. Si applicano subito, anche in
corsa, e restano salvati nel browser (`localStorage`). Fisica, controllo e macchina a stati non li leggono.

| Gruppo | Parametri |
| --- | --- |
| Risoluzione e fluidità | riduzione automatica, scala, densità e pixel massimi, limite di fotogrammi (20/30/60/nessuno), antialiasing (FXAA, MSAA 4×), misura del tempo GPU |
| Ombre | calcolate / macchia / nessuna, mappa 256–4096 px, 6 filtri, intensità, scostamenti, frequenza di aggiornamento, chi le proietta, ombre sul corpo |
| Luci e riflessi | sole (intensità, colore, direzione, altezza), luce diffusa, riempimento, riflessi per parquet, uomini e pallone |
| Superfici | texture e rilievo per parquet, uomini e pallone, filtro e anisotropia |
| Modelli e texture | suddivisione delle mesh, risoluzione delle texture, solo contorni |
| Sfondo, nebbia e colore | sfondo, nebbia, esposizione, contrasto, resa dei toni |
| Effetti sull'immagine | alone, nitidezza, aberrazione cromatica, grana |
| Elementi e inquadratura | visibilità di ogni elemento, angolo di campo, distanza visibile |

- **Cinque configurazioni pronte**: minima, leggera, predefinita, alta, massima. Sceglierne una sostituisce tutti i valori.
- **«Copia impostazioni»** mette negli appunti il JSON; le stesse impostazioni sono anche nella telemetria esportata.
- **Riduzione automatica**: se il disegno è lento toglie ombre e risoluzione sopra le scelte fatte; il pannello lo
  segnala. Ogni modifica la fa rivalutare da capo. Per un confronto a parità di immagine va spenta.
- **MSAA 4×** si decide alla creazione del contesto WebGL: cambiandolo la vista viene ricreata.
- **«Prestazioni»** mostra risoluzione, draw call, triangoli, tempo CPU del disegno e, se misurato, tempo GPU.
- Da console: `__runtime.setGraphics({ shadowMapSize: 512, fog: true })`.
- **Aggiungere un parametro**: una voce in `GRAPHICS_SCHEMA`, il testo in `i18n/graphics.it.ts`, l'effetto in
  `SceneView.applyAll`. Controllo, validazione e salvataggio ne derivano.
- **Prova nel browser**: `npm run smoke:graphics` cambia ogni parametro e verifica che l'immagine cambi, senza
  errori e senza toccare lo stato della simulazione.

## Parametri principali (`src/model/config.ts`, `src/fundamentals/palleggio.ts`)

I parametri del gesto stanno nella definizione del fondamentale `config.palleggio` (gruppi
`reception`, `posture`, `timing`, `stroke`, `interaction`, `target`, `drift`): vedi PALLEGGIO.md.

| Parametro | Valore | Note |
| --- | --- | --- |
| `dt` | 0,001 s | 0,002 s proposto dalla specifica, scartato: instabile con la presa (vedi VALIDATION) |
| H, massa corpo | 1,80 m, 75,35 kg | dimostrativi, non calibrazione anatomica |
| pallone | Ø 0,21 m, 0,27 kg | guscio sottile (`shellinertia`), giunto libero senza smorzamento |
| g | 9,81 m/s² | nessuna resistenza dell'aria (`density = viscosity = 0`) |
| soglia camminata/corsa | 4 km/h (1,11 m/s) di velocità richiesta | `locomotion.gait.walkRunThreshold`; ri-orientamento prima della corsa (allineamento 0,25/0,60 rad) |
| attesa reattiva | 2,2 passi/s, appoggio 62 % della falcata, piede alzato 4 cm, bacino −7 cm, busto +0,22 rad, braccia flessione 0,40 / gomito 0,80 rad | `locomotion.gait.ready`, `locomotion.gait.arms.ready` |
| camminata | 2,2–3,8 passi/s (escursione dell'appoggio ≤ 0,44 m avanti, 0,36 indietro, 0,30 di lato), appoggio 58 % (52 % di lato) | `locomotion.gait.walk` |
| corsa leggera | 2,8–3,2 passi/s, appoggio 32,5 % della falcata (volo), calcio del tallone 0,9 rad, spinta di punta 0,30 rad | `locomotion.gait.run` |
| apertura gomiti (swivel) | ≤ 0,40 rad | `palleggio.params.posture.elbowSwivel`, ridotta se serve a restare nei limiti della spalla: gomiti a ≈ 0,46 m in presa (spalle 0,38 m) |
| inclinazione schiena / collo | 0,18 rad (≈ 10,8° misurati) / sguardo IK verso il pallone | `posture.backLean`; con `ik.gaze = false` estensione fissa `posture.neckExtension` 0,82 rad; a riposo 0 / 0,25 rad |
| IK generica | `ik.armSolver = 'analytic'`, `ik.gaze = true`, distanza minima 0,01 m | braccia: IK analitica (default) o generica (sperimentale); postura preferita delle braccia `ik.preferredArm` |
| target nominale / σ / troncamento | 5,40 m / 1/3 m / ±1 m | `target.headMultiple`, `target.sigma`, `target.maxDeviation` |
| punto ideale di ricezione | +0,03 m avanti (riferimento del corpo) | `reception.contactForward` rispetto alla testa eretta; nel mondo segue posa e yaw del bacino |
| deriva orizzontale per rilancio | σ 0,12 m/s per asse, modulo ≤ 0,30 m/s, seme 20261216 | `palleggio.params.drift`; scenario forzato 2,0 m/s (`forcedSpeed`) |
| locomozione | corsa 2,5 m/s, ricezione 1,11 m/s (si cammina con le mani alte), manuale 2 m/s | `locomotion.policies` (`run`/`receive`/`hold`), `locomotion.manual`; limiti di accelerazione e yaw in LOCOMOZIONE.md |
| nuova palla | quota 5,62 m (caduta di 0,85 s fino alla presa), attesa a terra 0,3 s | `ball.respawnFallTime`, `ball.groundDwell` (nessun respawn senza contatto col pavimento) |
| palla persa (pallone libero) | restituzione 0,75–0,77, attrito 0,6, rotolamento 0,002 m, aria Cd 0,47; fino a 8 palloni a terra | classe `pallone_rimbalzo` e corpi `pallone_a_terra_N` in `athlete.xml`; `ball.airDensity`, `ball.dragCoefficient` |
| discesa / risalita braccia / margine | 0,45 s / 0,45 s / 0,25 s | `timing.lowerDuration`, `timing.raiseDuration`, `timing.prepMargin` |
| posa di riposo delle braccia | abd 0,22, flex 0,05, gomito 0,45 rad; oscillazione ±0,15 rad | `restArm`, `restArmSwing` (in controfase con le gambe) |
| quota di presa / frenata / spinta | 2,08 m / 0,10 m / 0,16 m | centro pallone |
| sincronizzazione mani | 0,6 × velocità del pallone, corsa ≤ 0,12 m | `stroke.syncRatio`, `stroke.syncDepth` |
| `contactGoal` / `contactTimeout` | 0,120 s / 0,200 s | obiettivo progettuale / rilancio fallito → palla persa (recupero) |
| `gripForceLimit` | 400 N | oltre: presa rilasciata e evento registrato |
| `assistMaxHorizontal` | 40 N | PD `assistKp = 2000 N/m`, `assistKd = 60 N·s/m` |
| `maxReleaseSpeed` | 12 m/s | oltre: target irraggiungibile |

Velocità di rilascio prevista: `vRilascio = sqrt(2·g·(zTarget − zRilascio))`; dalla quota di
rilascio misurata (≈ 2,08 m) servono ≈ 8,1 m/s per il target nominale e 6,8–8,8 m/s per i target
estratti nella validazione (da 1,80 m verso 5,40 m servirebbero 8,40 m/s). È una previsione
balistica usata per decidere *quando* rilasciare: dopo il rilascio il pallone è lasciato al
solver. Il controllo di raggiungibilità all'avvio usa il target più alto estraibile (6,40 m).

## Modello MJCF

18 corpi (mondo, bacino, tronco, collo, testa, omero/avambraccio/mano ×2, coscia/tibia/piede ×2,
pallone), 22 geom primitivi (capsule, sfere, box), 32 giunti (37 DOF), 31 attuatori.
Masse esplicite per geom, inerzie calcolate da MuJoCo (tutte positive, verificato nei test).

| Giunto | Corpo | Tipo | Asse | Intervallo |
| --- | --- | --- | --- | --- |
| root_x / root_y | bacino | slide | X / Y | ±5,5 m |
| root_z | bacino | slide | 0 0 1 | −0,25 … 0,10 m |
| root_yaw | bacino | hinge | Z | illimitato (giro completo) |
| lombare_flex / lombare_lat | tronco | hinge | Y / X | −17°…29° / ±17° |
| collo_flex | collo | hinge | Y | −52°…23° (estensione ampliata per guardare le mani) |
| spalla_abd / spalla_flex / spalla_rot (×2) | omero | hinge | ±X / −Y / ±Z | −29°…92° (finecorsa rigido, `solreflimit 0,004`) / −46°…178° / ±57° |
| gomito (×2) | avambraccio | hinge | −Y | 0°…149° |
| polso_flex / polso_dev (×2) | mano | hinge | −Y / ±X | −92°…69° / ±23° |
| anca_flex / anca_abd / anca_rot (×2) | coscia | hinge | −Y / ±X / ±Z | −29°…109° / −23°…34° / ±34° |
| ginocchio (×2) | tibia | hinge | Y | 0°…138° |
| caviglia_flex / caviglia_inv (×2) | piede | hinge | −Y / ±X | −34°…46° / ±17° |
| pallone_libero | pallone | free | — | libero (6 DOF) |

Tutti i giunti dell'atleta hanno limiti e smorzamento, tranne `root_yaw` (illimitato, smorzato);
ogni attuatore è un **motore articolare
di posizione PD** (`general`, `forcelimited`, intervallo di forza finito), **non un muscolo**.
Il controllore aggiunge il feedforward di velocità spostando il riferimento
(`ctrl = q* + (kv/kp)·q̇*`; con l'IK generica anche `+ τ/kp` per il feedforward di coppia).

**Collisioni.** Pavimento↔piedi, pavimento↔pallone, mani↔pallone e, dalla classe `segmento`,
**tutti i segmenti del corpo tra loro** (mani, avambracci, omeri, testa, tronco, bacino, cosce,
tibie, piedi) e con pavimento e pallone. MuJoCo esclude da sé le coppie padre-figlio; nel modello
sono escluse solo tronco↔cosce, che si sovrappongono per costruzione attorno all'anca. Il contatto
mano↔mano ha parametri più rigidi (`<pair>`, `solref 0,004`), perché sotto il carico della presa
il vincolo palmo-pallone-palmo tende a stringere i palmi. Prima di questa modifica i segmenti non
collidevano e il moto conteneva compenetrazioni misurate: mani nelle cosce fino a 10 cm (posa
iniziale) e mani sovrapposte fino a 9 cm in presa. Ora la compenetrazione massima tra segmenti è
quella dei contatti morbidi di MuJoCo: 13 mm, solo mano↔mano durante la presa (VALIDATION). Al
reset le braccia partono dalla posa di riposo (`restArm`): nella posa zero del modello le mani
starebbero dentro le cosce.

## Stabilizzazione dichiarata

**Bacino assistito**: il bacino ha quattro gradi di libertà rispetto al mondo, tutti attuati da
motori PD: traslazioni orizzontali `root_x`/`root_y`, quota `root_z` e rotazione `root_yaw` attorno
alla verticale. Beccheggio e rollio restano bloccati. La locomozione nel piano è prodotta da questi
attuatori, che inseguono il riferimento del modulo di moto generico: è una spinta assistita sul
bacino, non una propulsione dai piedi (dettagli e limiti in [`LOCOMOZIONE.md`](LOCOMOZIONE.md)). Il
passo (KDP-75) tiene i piedi d'appoggio **ancorati nel mondo** (le gambe sono risolte con l'IK dalla
posa misurata del bacino) e li riposiziona in oscillazione verso il punto d'atterraggio previsto. Da
fermo l'atleta è in **attesa reattiva**: passi piccoli alternati sul posto con doppio appoggio, peso
che passa da un piede all'altro (oscillazione laterale del bacino ±1,2 cm a media nulla), bacino
abbassato e indietro, busto in avanti, braccia davanti e leggermente flesse; nessuna fase di volo.
Fino a 4 km/h **cammina** in qualsiasi direzione senza voltarsi; oltre si **ri-orienta** verso la
direzione di viaggio e poi **corre** in souplesse (con fase di volo). Slittamento del piede misurato
nel solver: attesa < 0,5 cm per appoggio, camminata a 4 km/h 1,8–2,8 cm in media per appoggio
(avvio compreso), corsa 1,2 cm; dettagli e definizione in LOCOMOZIONE.md §0 e VALIDATION.md. Le
quote sono riferimenti cinematico imposto ai giunti e allo slide del bacino: il corpo non si regge da solo,
**non è equilibrio libero né locomozione validata**. La modalità è mostrata nell'HUD.

**Braccia, schiena e sguardo**:

- *Ricezione e rilancio*: tronco inclinato all'indietro di 0,18 rad (giunto lombare). Il collo
  esegue la volontà «guarda il pallone», risolta dall'IK generica con il solo collo libero.
  Mentre il pallone è alto lo sguardo resta al limite di estensione del collo e l'HUD lo dichiara
  («al limite del collo»). Le mani lavorano sull'asse di palleggio, davanti e sopra la fronte:
  all'impatto i palmi sono 0,22–0,24 m davanti e 0,22–0,30 m sopra la visiera. Lo sguardo è a
  2–7° dalla direzione del pallone: la soluzione IK è esatta, ma il collo fisico (attuatore da
  80 N·m) resta indietro di 0,06–0,10 rad mentre si flette a ≈ 7 rad/s nell'ultimo istante
  (misure in VALIDATION).
- *Riposo*: dopo il rilascio le mani si ritraggono sotto la quota di presa (scarto che decade
  con costante di tempo 50 ms) e le braccia scendono lungo i fianchi in 0,45 s con profilo
  smoothstep in spazio giunti. Intanto schiena e collo tornano eretti. A riposo le braccia
  oscillano di ±0,15 rad in controfase con le gambe; i palmi scendono a ≈ 0,76 m da terra.
- *Risalita*: interpolazione smoothstep in spazio giunti dalla posa corrente alla posa di
  ricezione (calcolata con l'IK a ogni tick), mentre schiena e collo si inclinano di nuovo.
- *IK nel riferimento del tronco*: le spalle sono figlie del tronco, quindi bersagli del polso,
  velocità e verticale della mano vengono espressi nel riferimento del tronco misurato
  (`toBodyFrame`). Senza questo, con la schiena inclinata, le mani si incrociano.
- *Gomiti aperti*: l'IK a 4 gradi di libertà (abduzione, flessione e rotazione della spalla,
  gomito) ruota il gomito verso l'esterno attorno alla retta spalla-polso. L'apertura è al più
  0,40 rad: con le braccia in avanti l'apertura piena chiederebbe una rotazione dell'omero oltre
  il fine corsa. Per questo una bisezione la riduce quanto basta a tenere |rotazione| ≤ 0,85 rad
  e abduzione ≥ −0,42 rad (`feasibleSwivel`). Gomiti a ≈ 0,46 m in presa (0,55 m senza
  inclinazione, 0,38 m senza apertura). Il riferimento di abduzione resta limitato a −0,45 rad.

## Presa temporanea e assistenza (dichiarate)

Il palleggio usa il contatto reale mani↔pallone per **innescare** il ciclo e due assistenze
esplicite, limitate alla fase di contatto e registrate per ogni ciclo:

1. **Presa temporanea** (vincolo nel solver): tendine spaziale `palmo_sx → centro pallone →
   palmo_dx` con vincolo di uguaglianza sulla lunghezza (somma delle due distanze), inattivo di
   default. Si attiva solo al primo contatto reale rilevato dal solver nelle fasi
   `contact`/`push`, con la lunghezza corrente (nessun salto di posizione). Sostiene il pallone in
   verticale: la frenata e la spinta sono prodotte dal **movimento delle braccia attuate** che
   seguono un piano a accelerazione costante (frenata su 0,10 m, spinta su 0,16 m con
   smussamento finale). Il piano parte dalla velocità delle mani all'impatto, non da quella del
   pallone: la differenza è assorbita dall'urto e dalla presa. Prima dell'impatto le mani
   scendono incontro al pallone (fino a 0,6 × la sua velocità, corsa ≤ 0,12 m) a partire dalla
   distanza residua che serve a raggiungere quella velocità proprio all'impatto. Il vincolo ha
   `solref = 0,02 s` (prima 0,01 s): una presa più cedevole dimezza i picchi d'urto, che con le
   braccia più distese superavano il limite di forza. Durante la presa il contatto mani↔pallone è
   sospeso (niente doppio conteggio) e viene ripristinato appena le superfici si separano dopo il
   rilascio.
   *Limite di forza*: 400 N (misurati dall'accelerazione del pallone calcolata dal solver; picchi
   osservati 211–398 N in 60 s; con la deriva del rilancio il limite può essere superato, con rilascio anticipato e rilancio comunque riuscito). *Rilascio*: quando la velocità verticale misurata
   raggiunge quella necessaria per il target del ciclo (con anticipo di mezzo passo). *Durata*:
   misurata dai contatti/vincoli effettivi, 71–87 ms nella validazione; oltre 200 ms →
   «rilancio fallito»: il pallone è perso e recuperato.
2. **Assistenza orizzontale**: con la presa attiva, la posizione orizzontale del pallone tra i
   palmi è libera; una forza orizzontale (≤ 40 N, componente verticale sempre 0) la porta su un
   riferimento che fa ricadere il pallone sul punto ideale di ricezione corrente dopo un volo, più
   la **deriva casuale del rilancio** (estratta una volta per ciclo, vedi LOCOMOZIONE.md): l'atleta
   la insegue spostandosi. La forza è un PD
   più la compensazione della spinta orizzontale del vincolo di presa misurata al passo
   precedente. Con la schiena inclinata quella spinta vale qualche newton e, non compensata,
   spostava la ricaduta di 10–18 cm. Impulso registrato per ciclo 0,15–0,37 N·s (deriva inclusa), contro
   ≈ 4 N·s di impulso verticale fornito dalle braccia.

In volo nessuna forza esterna e nessun vincolo agiscono sul pallone (verificato a ogni tick:
0 tick violati su 57 228 di volo; accelerazione del pallone = g entro 1e-14 m/s²). Lo stesso vale a
pallone perso, durante la caduta e fino alla comparsa della nuova palla. Sui palloni a terra (palle
perse già passate al deposito) agisce solo la resistenza dell'aria.

## Cinematica inversa generica (volontà sui nodi)

`BodyIK` (`src/ik/bodyIK.ts`) permette al codice applicativo di chiedere *cosa* deve fare un nodo
del corpo, senza calcolare angoli:

```ts
const sol = sim.ik.solve({
  tick,                                   // gli integratori avanzano una volta per tick
  joints: ['braccio_sx'],                 // facoltativo: gruppi o giunti liberi (default: la catena del nodo)
  intents: [
    { node: 'palmo_sx', position: { x: 0.3, y: 0.12, z: 1.7 }, velocity: { x: 0, y: 0, z: 0.5 } },
    { node: 'testa', axis: { local: { x: 1, y: 0, z: 0 }, toward: dirPallone, towardRate: velPallone } },
  ],
  feedforward: 'gravity',                 // 'none' | 'gravity' | 'dynamics'
});
engine.applyActuation({ tick, jointTargets: sol.jointTargets });
if (!sol.feasible) console.log(sol.intents[0].issues); // 'fuoriPortata' | 'limiteArticolare' | 'contatto' | 'saturazione'
```

- **Nodi**: qualunque sito o corpo del modello (`palmo_sx`, `mano_dx`, `testa`, `piede_sx`, …),
  con un punto locale facoltativo per i corpi. Il pallone non è un nodo del corpo.
- **Volontà**: posizione (con velocità di feedforward), sola velocità o sola accelerazione (il
  riferimento viene integrato a passo fisso partendo dallo stato misurato), allineamento di un asse
  locale a una direzione del mondo, con l'eventuale velocità di rotazione del bersaglio. Più volontà
  si combinano con pesi relativi.
- **Calcolo**: minimi quadrati pesati e smorzati, iterati sugli Jacobiani calcolati da MuJoCo
  (`mj_jacSite`, `mj_jac`, `mj_jacDot`) su una copia dei dati (`MjData` di lavoro). La soluzione
  parte a caldo dal tick precedente. Una postura preferita, che è anche il punto di partenza a
  freddo, risolve i gradi di libertà ridondanti nello spazio nullo, senza errore residuo sul
  compito. q̇* = J⁺·v* compensa il moto misurato dei giunti non liberi (es. il tronco); q̈* =
  J⁺·(a* − J̇q̇).
- **Vincoli rispettati nel calcolo**: limiti articolari con margine (insieme attivo: i giunti al
  limite si fermano e lo sforzo passa agli altri); distanza minima tra tutte le coppie di segmenti
  che il modello fa collidere, imposta come vincolo rigido con proiezione finale; velocità
  articolari ≤ 25 rad/s; passo per iterazione limitato.
- **Vincoli rispettati nella fisica**: il modulo non scrive mai `qpos`/`qvel` della simulazione,
  produce solo `ctrl = q* + (kv/kp)·q̇* + τ/kp`. Gravità, contatti, urti, reazioni vincolari e
  limiti di forza degli attuatori restano a MuJoCo. Il feedforward di coppia (`mj_rne`) compensa
  gravità e dinamica, ed eventuali carichi esterni noti sul nodo (`loads`, es. la reazione del
  pallone): τ −= Jᵀ·f.
- **Realizzabilità** («se fattibile»): per ogni volontà, l'errore residuo e i motivi per cui non è
  realizzabile: fuori portata, limite articolare, contatto con un altro segmento, attuatore in
  saturazione. In più la distanza minima tra segmenti nella soluzione e la coppia più vicina.

**Uso nel prototipo.** Lo sguardo in ricezione e rilancio è una volontà sul nodo `testa`, con il
solo collo libero (`BodyIKGaze`); costa ≈ 0,1 ms per tick. Le braccia del palleggio usano per
default l'IK analitica dedicata, tarata insieme al modello di presa. Con `ik.armSolver =
'generic'` le esprime come volontà sui palmi (`BodyIKArmSolver`: posizione, velocità e
accelerazione dei palmi, mano verticale rispetto al braccio misurato, reazione del pallone in
feedforward). Questa modalità è **sperimentale e non supera la validazione**: al primo rilancio
il pallone arriva a 7,34 m/s contro i 7,85 m/s richiesti e viene mancato. Il controllore di
contatto è tarato sulla dinamica dell'IK analitica, che calcola il polso dalla posa misurata del
braccio, e richiederebbe una nuova messa a punto.

## Limiti scientifici

- Proporzioni e masse plausibili ma non calibrate; geometrie primitive; nessun tessuto molle.
- Attuatori PD con guadagni scelti per la stabilità numerica, non coppie fisiologiche.
- Bacino assistito (vedi sopra); attesa, camminata e corsa (fase di volo inclusa) sono cinematica
  imposta ai giunti e al root del bacino, non generata da un controllo d'equilibrio: la fase di volo
  della corsa è un riferimento, non un salto prodotto dalle sole gambe. Traslazione e rotazione nel
  piano sono spinte assistite sul bacino; i piedi d'appoggio restano ancorati nel mondo e la
  cadenza segue la velocità realizzata, ma non è un'andatura validata su dati biomeccanici (limiti
  in LOCOMOZIONE.md §0.8).
- Presa e assistenza orizzontale sono artifici di controllo dichiarati: il palleggio reale usa
  dita cedevoli e controllo visuo-motorio. L'ammortizzazione della presa dipende dal `solref`
  scelto (0,02 s), non da misure.
- Inclinazione della schiena, estensione del collo, posa di riposo e tempi di discesa e risalita
  delle braccia sono riferimenti cinematici scelti a mano, non ottimizzati né misurati su atleti.
- La distribuzione dei target è gaussiana troncata a ±3σ: la deviazione standard effettiva è
  ≈ 0,986·σ; su 34 cicli la deviazione campionaria è una stima rumorosa.
- Nessuna rotazione/effetto del pallone controllato, nessuna aerodinamica.
- L'IK generica è cinematica differenziale (minimi quadrati smorzati), non un ottimizzatore
  vincolato globale: con richieste in conflitto trova un compromesso pesato e può fermarsi in un
  minimo locale. Le distanze minime tra segmenti sono imposte solo alle coppie entro 1 cm, e il
  ramo della soluzione dipende dalla postura preferita. Le forze di contatto non sono pianificate:
  le gestisce il solver.
- Solo Chromium testato (vedi VALIDATION); 60 fps sono un obiettivo, non una garanzia.

## Versioni e licenze

| Pacchetto | Versione | Licenza | Uso |
| --- | --- | --- | --- |
| @mujoco/mujoco | 4.1.0 | Apache-2.0 | solver (build single-thread `mujoco.js` + `mujoco.wasm`) |
| @babylonjs/core | 9.39.0 | Apache-2.0 | rendering |
| xstate | 5.33.5 | MIT | statechart |
| vue | 3.5.47 | MIT | HUD |
| vite / @vitejs/plugin-vue | 8.4.2 / 6.1.1 | MIT | build |
| typescript / vue-tsc | 5.9.3 / 3.4.1 | Apache-2.0 / MIT | typecheck |
| vitest | 4.1.12 | MIT | test |
| playwright | 1.66.0 | Apache-2.0 | smoke test |

WASM distribuito: `node_modules/@mujoco/mujoco/mujoco.wasm`, 5 915 142 byte,
SHA-256 `b4b59d8129e7435b1f756cbdd58b8b20bb52f79026efbb84866a18dc6483d42b`
(`mujoco.js` SHA-256 `34ac064deba9c3444404fe1d0515c5b03666a3465160faf4fe2169eb3caed4ce`).
Binding e WASM provengono dallo stesso pacchetto/release; l'API effettiva della 4.1.0 è stata
verificata (`DoubleBuffer(n)`/`GetView()`, `data.warning` come vista da non eliminare, ma ogni
`data.warning.get(i)` crea un wrapper da eliminare: prima di questa versione non veniva eliminato e
l'heap WASM cresceva di continuo, staccando le viste tipizzate già lette).
Modello, codice, geometrie e texture (generate proceduralmente) del prototipo sono originali. `node_modules/` e `dist/` non sono
versionati.
