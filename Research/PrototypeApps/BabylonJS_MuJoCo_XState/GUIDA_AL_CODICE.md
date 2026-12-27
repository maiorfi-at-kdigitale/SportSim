# Guida al codice del prototipo: corsa sul posto e palleggio

Questa guida descrive la **versione Babylon.js** del prototipo. È nata per la versione Three.js
(commit `995f088`, poi estesa con la cinematica inversa generica) e in questa copia sono riscritte
le parti sul rendering: §2.3 e §16. Tutti gli altri moduli sono identici nelle due versioni. È
scritta per uno sviluppatore senior che legge e recensisce bene TypeScript ma non conosce
**MuJoCo**, **XState** e **Babylon.js**. Spiega:

- i concetti minimi delle tre librerie necessari per leggere il codice;
- come i moduli collaborano in un singolo passo di simulazione;
- file per file, cosa fa ogni funzione e **perché** è fatta così (l'aspetto funzionale);
- la cronologia completa di un palleggio, dal contatto al contatto successivo;
- come è verificato il comportamento e dove conviene concentrare la review.

Per avvio, parametri e risultati misurati vedi [README.md](README.md) e
[VALIDATION.md](VALIDATION.md). La specifica originale è in [SPEC.md](SPEC.md).

> **Aggiornamento KDP-65 (locomozione e recupero).** Da questa versione l'atleta si sposta nel piano
> e insegue il pallone, e un pallone perso viene recuperato. I capitoli 1–22 descrivono il nucleo
> del palleggio, che resta valido, ma dove parlano di «bacino con il solo `root_z`», di «asse di
> palleggio fisso» o di «anomalia» per pallone mancato o timeout vanno letti insieme al
> [capitolo 23](#23-locomozione-inseguimento-e-recupero-kdp-65), che riassume cosa è cambiato file
> per file. Dettagli e misure: [LOCOMOZIONE.md](LOCOMOZIONE.md).

> **Aggiornamento KDP-67/68 (squadra e passaggi).** Il simulatore coordina ora da 1 a 6 uomini in
> cerchio che si passano un solo pallone. Con un uomo tutto ciò che è descritto nei capitoli 1–23 vale
> invariato (stesso modello, stessi risultati). Con più uomini lo stato per uomo è in `sim/player.ts`
> e `sim/simulation.ts` diventa il coordinatore: vedi il [capitolo 24](#24-squadra-e-passaggi-kdp-6768)
> e [SQUADRA.md](SQUADRA.md).

## Indice

1. [Cosa fa il prototipo, in una pagina](#1-cosa-fa-il-prototipo-in-una-pagina)
2. [Le tre librerie in breve](#2-le-tre-librerie-in-breve)
3. [Architettura e flusso dei dati](#3-architettura-e-flusso-dei-dati)
4. [Il modello fisico: `athlete.xml`](#4-il-modello-fisico-athletexml)
5. [Configurazione: `model/config.ts`](#5-configurazione-modelconfigts)
6. [Involucro del solver: `physics/engine.ts`](#6-involucro-del-solver-physicsenginets)
7. [Corsa sul posto: `controller/gait.ts`](#7-corsa-sul-posto-controllergaitts)
8. [Cinematica del braccio: `controller/kinematics.ts`](#8-cinematica-del-braccio-controllerkinematicsts)
9. [Target casuale: `controller/targets.ts`](#9-target-casuale-controllertargetsts)
10. [Il controllore: `controller/controller.ts`](#10-il-controllore-controllercontrollerts)
11. [Cinematica inversa generica: `ik/`](#11-cinematica-inversa-generica-ik)
12. [La macchina a stati: `machine/simMachine.ts`](#12-la-macchina-a-stati-machinesimmachinets)
13. [Il tick: `sim/simulation.ts`](#13-il-tick-simsimulationts)
14. [Tempo reale e passo fisso: `sim/fixedStep.ts`](#14-tempo-reale-e-passo-fisso-simfixedstepts)
15. [Runtime del browser: `app/runtime.ts`](#15-runtime-del-browser-appruntimets)
16. [Rendering: `view/sceneView.ts` e `view/textures.ts`](#16-rendering-viewsceneviewts-e-viewtexturests)
17. [Telemetria: `telemetry/telemetry.ts`](#17-telemetria-telemetrytelemetryts)
18. [Interfaccia Vue: `ui/`](#18-interfaccia-vue-ui)
19. [Cronologia di un palleggio](#19-cronologia-di-un-palleggio)
20. [Test e validazione](#20-test-e-validazione)
21. [Indicazioni per la review](#21-indicazioni-per-la-review)
22. [Glossario](#22-glossario)
23. [Locomozione, inseguimento e recupero (KDP-65)](#23-locomozione-inseguimento-e-recupero-kdp-65)
24. [Squadra e passaggi (KDP-67/68)](#24-squadra-e-passaggi-kdp-6768)

---

## 1. Cosa fa il prototipo, in una pagina

Nel browser un uomo stilizzato (capsule, sfere e parallelepipedi) corre sul posto con piccoli
saltelli e palleggia verso l'alto un pallone da pallavolo. Ogni rilancio punta a una quota
diversa, estratta da una gaussiana attorno a 5,40 m. Dopo il rilancio le braccia scendono lungo i
fianchi. Quando il pallone sta per tornare le braccia risalgono in posizione di ricezione, la
schiena si inclina un po' all'indietro e le mani prendono il pallone davanti alla fronte.

Il punto chiave per la review: **nulla viene animato direttamente**.

- Il movimento è calcolato da **MuJoCo**, un motore di fisica per corpi rigidi articolati,
  compilato in WebAssembly. Il pallone vola sotto gravità perché è un corpo dinamico del solver,
  non perché qualcuno ne scrive la posizione.
- Il nostro codice **chiede** a dei motori articolari di raggiungere certi angoli (come i servo
  di un robot). Se la richiesta è irrealizzabile, il corpo non ci arriva.
- Quando serve, il codice può esprimere una **volontà** su un punto del corpo («il palmo
  qui», «la testa guarda il pallone») invece degli angoli. La **cinematica inversa generica**
  (`ik/bodyIK.ts`, §11) la traduce in comandi per gli stessi motori, rispettando limiti
  articolari e distanze tra i segmenti.
- **XState** decide in quale fase ci si trova (braccia a riposo, contatto, spinta, …) in base a
  ciò che il solver osserva a ogni passo.
- **Babylon.js** si limita a disegnare le pose calcolate dal solver: non ha logica propria.
- **Vue** mostra pulsanti, HUD e albero degli stati.

Sono dichiarate tre "assistenze" che semplificano il problema:

- il **bacino è vincolato**: può solo salire e scendere. L'uomo non può cadere e non deve
  stare in equilibrio;
- durante il contatto una **presa temporanea** (un vincolo del solver) tiene il pallone fra i
  palmi;
- una piccola **forza orizzontale** (≤ 40 N, solo durante la presa) riporta il pallone
  sull'asse di palleggio.

---

## 2. Le tre librerie in breve

### 2.1 MuJoCo (pacchetto `@mujoco/mujoco` 4.1.0)

MuJoCo ("Multi-Joint dynamics with Contact") è il motore fisico di Google DeepMind. È scritto in
C. Il pacchetto npm lo espone in JavaScript compilato con Emscripten in WebAssembly (WASM).

**Modello e dati.** MuJoCo separa nettamente due strutture:

| Struttura | Cosa contiene | Quando cambia |
|---|---|---|
| `MjModel` | Descrizione **statica**: corpi, giunti, geometrie, masse, limiti, attuatori, vincoli. Compilata da un file XML (MJCF). | In teoria mai; il prototipo ne modifica due campi a runtime (§6.4). |
| `MjData` | Stato **dinamico**: posizioni, velocità, accelerazioni, contatti, comandi degli attuatori, forze esterne, tempo. | A ogni passo. |

**Vocabolario dell'MJCF** (il file XML del modello):

- **body**: corpo rigido con massa e inerzia. I corpi sono annidati ad albero: un figlio si
  muove rispetto al padre (avambraccio dentro braccio dentro tronco…). Il corpo radice si chiama
  `world`.
- **joint**: grado di libertà che collega un corpo al padre. Una `hinge` (default) è una
  cerniera attorno a un asse. Una `slide` è una traslazione lungo un asse. Un `free` dà 6 gradi
  di libertà (corpo libero nello spazio, come il pallone). Senza joint, il corpo è saldato al
  padre.
- **geom**: forma geometrica attaccata a un corpo (capsula, sfera, box, piano). Serve per le
  collisioni e, nel prototipo, anche per il disegno.
- **site**: punto di riferimento senza massa né collisioni (es. `sommita_testa`, `palmo_sx`).
- **actuator**: motore che produce forza su un giunto in funzione di un comando `ctrl`.
- **tendon**: lunghezza calcolata (qui: somma di distanze palmo → pallone → palmo).
- **equality**: vincolo che il solver impone (qui: "la lunghezza del tendine resta costante").

**Coordinate generalizzate.** Lo stato non è salvato come "posizione di ogni corpo", ma come
vettore degli angoli/spostamenti dei giunti:

- `qpos`: posizioni dei giunti. Un hinge occupa 1 elemento; il giunto `free` del pallone ne
  occupa 7 (x, y, z + quaternione).
- `qvel`: velocità dei giunti (il `free` ne occupa 6: lineare + angolare).
- `qacc`: accelerazioni calcolate nell'ultimo passo.
- Per sapere dove inizia un giunto in questi vettori servono `jnt_qposadr[j]` e
  `jnt_dofadr[j]` del modello. Il codice non presume mai gli indici: li ricava per nome.

Dalle coordinate generalizzate il solver calcola le pose cartesiane (cinematica diretta):
`xpos`/`xmat`/`xquat` per i corpi, `geom_xpos`/`geom_xmat` per le geometrie, `site_xpos` per i
siti, `xanchor` per i giunti. `xmat` è una matrice 3×3 **per righe** (9 double consecutivi).

**Funzioni usate dal prototipo:**

| Funzione | Effetto |
|---|---|
| `MjModel.from_xml_string(xml)` | Compila l'MJCF. |
| `new MjData(model)` | Alloca lo stato. |
| `mj_resetData` | Riporta lo stato alla posa iniziale del modello. |
| `mj_forward` | Calcola pose e contatti **senza** avanzare il tempo. |
| `mj_step` | Avanza di un passo `timestep` (qui 1 ms): forze → accelerazioni → integrazione. |
| `mj_name2id` / `mj_id2name` | Conversione nome ↔ indice di un elemento. |
| `mj_contactForce` | Forza di un contatto nel suo riferimento locale. |

**Attuatori "di posizione".** Gli attuatori sono di tipo `general` con `biastype="affine"`.
MuJoCo calcola

```
forza = gain·ctrl + bias0 + bias1·q + bias2·q̇
      = kp·ctrl − kp·q − kv·q̇               (gainprm = kp, biasprm = [0, −kp, −kv])
```

È un controllore PD: `ctrl` è l'**angolo desiderato** e la forza è saturata a `forcerange`.
Il controllore del prototipo aggiunge un feedforward di velocità scrivendo
`ctrl = q* + (kv/kp)·q̇*`. Sostituendo si ottiene `kp·(q* − q) + kv·(q̇* − q̇)`: un PD che
insegue sia la posizione sia la velocità desiderate. Così gli arti non restano in ritardo sui
movimenti rapidi.

**Contatti.** A ogni passo MuJoCo trova le coppie di geom che si toccano e le mette in
`data.contact`. Una coppia viene considerata solo se
`(contype1 & conaffinity2) || (contype2 & conaffinity1)`. Il modello usa queste maschere di bit
per decidere chi tocca chi (§4).

**Gestione della memoria WASM.** Gli oggetti Emscripten (`MjModel`, `MjData`, `DoubleBuffer`,
gli elementi di `data.contact`) vivono nella memoria WASM e **non** sono raccolti dal garbage
collector JavaScript: vanno liberati con `.delete()`. Gli array come `data.qpos` sono *viste*
(`Float64Array`) sulla memoria WASM: leggerle e scriverle tocca direttamente lo stato del
solver, senza copie.

### 2.2 XState (versione 5.33.5)

XState implementa gli **statechart**: macchine a stati finiti estese con gerarchia,
parallelismo e memoria. Concetti usati:

- **Stato atomico**: foglia senza figli (es. `rest`).
- **Stato composto**: ha figli; esattamente uno è attivo. `initial` dice quale si attiva
  all'ingresso.
- **Stato parallelo** (`type: 'parallel'`): **tutte** le regioni figlie sono attive
  contemporaneamente, ognuna con il proprio sotto-stato. Qui `running` contiene `locomotion` e
  `juggle` in parallelo, e dentro `juggle.free` le regioni `ball` e `arms` sono parallele.
- **Evento**: oggetto `{ type, ...payload }` inviato con `actor.send(evento)`. L'evento
  principale del prototipo è `TICK`, inviato a ogni passo di fisica con le osservazioni del
  solver.
- **Transizione**: `on: { TICK: { guard, target, actions } }`. Se l'evento arriva e la `guard`
  (una funzione booleana pura) è vera, si passa a `target` eseguendo le `actions`. Se il valore
  è un **array**, le transizioni sono provate in ordine e vince la prima con la guard vera:
  l'ordine è una **priorità**.
- **Transizioni ereditate e priorità**: una transizione dichiarata su un padre vale per tutti
  i discendenti attivi. `running.on.PAUSE` funziona in qualunque sotto-stato di `running`. Per
  lo stesso evento però **vince il discendente**: XState (come lo standard SCXML) parte da ogni
  foglia attiva e risale verso la radice, e si ferma alla prima transizione con guard vera. Il
  padre interviene solo se nessuno stato più interno ha una transizione abilitata.
- **Target**: stringa relativa (`'push'`, fratello), assoluta tramite id (`'#sim.halted'`), o
  array di target per entrare in più regioni parallele insieme.
- **Context**: dati estesi della macchina (qui tick d'inizio contatto, parametri dei guard,
  messaggi d'errore). Si modifica **solo** con l'azione `assign`.
- **`setup({ types, guards, actions })`**: dichiara tipi, guard e azioni con nome; la macchina
  li richiama per stringa. Questo dà tipizzazione forte e definizioni riusabili.
- **History** (`type: 'history', history: 'deep'`): pseudo-stato che, quando lo si usa come
  target, ripristina **l'ultima configurazione completa** di foglie attive. Serve per
  Pausa → Riprendi.
- **Attore**: istanza in esecuzione di una macchina (`createActor(machine, { input })`,
  `actor.start()`). `actor.getSnapshot().value` è il valore dello stato: una stringa per uno
  stato atomico di primo livello (`'ready'`), un oggetto annidato altrimenti
  (`{ running: { locomotion: { leftStance: 'absorb' }, juggle: { free: { ball: 'falling', arms: 'raising' } } } }`).
  `actor.subscribe(cb)` notifica ogni cambio di snapshot. In XState v5 `send` elabora l'evento
  **in modo sincrono**: al ritorno da `send` lo snapshot è già aggiornato.

Nel prototipo XState **non** gestisce timer né effetti asincroni: il tempo è il tick simulato
passato negli eventi. Per questo la macchina è deterministica e testabile senza browser.

### 2.3 Babylon.js (pacchetto `@babylonjs/core` 9.39.0)

Babylon.js è un motore di grafica 3D su WebGL. Concetti usati:

- **`Engine`**: possiede il contesto WebGL di un `<canvas>`. **`Scene`**: l'insieme di mesh,
  luci, camere e materiali; `scene.render()` disegna un frame. Il prototipo **non** usa
  `engine.runRenderLoop`: il ciclo di frame resta quello unico del runtime, che chiama
  `view.renderIfNeeded()`: disegna solo se la simulazione, la camera o un comando hanno cambiato la
  scena. Chi modifica la scena in un altro modo deve chiamare `view.invalidate()`.
- **`Mesh`**: vertici (posizioni, normali, UV) + **materiale**. Le mesh si creano con i builder
  (`CreateCapsule`, `CreateSphere`, `CreateBox`, `CreateGround`, `CreateTorus`, …), importati
  da percorsi profondi (`@babylonjs/core/Meshes/Builders/...`) per non includere l'intera libreria.
- **`TransformNode`**: nodo senza geometria, usato come genitore. Ogni nodo ha `position`,
  `rotation` (angoli di Eulero) o `rotationQuaternion` (se impostato, ha la precedenza) e
  `scaling`, relativi al genitore.
- **`bakeCurrentTransformIntoVertices()`**: applica una volta per tutte la trasformazione
  corrente ai vertici e azzera la trasformazione. Serve a riorientare una primitiva (es. capsula
  da asse Y ad asse Z) senza toccare le pose copiate a ogni frame.
- **`StandardMaterial`**: modello di illuminazione classico (Blinn-Phong): `diffuseTexture`
  (colore), `emissiveColor`, `alpha`. Adatto allo stile «videogioco» e non richiede mappe
  d'ambiente come il materiale PBR.
- **`RawTexture`**: texture creata da un array di byte RGBA già in memoria, senza file immagine.
  Con `invertY = false` la riga 0 dell'array corrisponde a `v = 0`.
- **Luci**: `HemisphericLight` (ambiente cielo/terra) e `DirectionalLight` (sole) con
  **`ShadowGenerator`** (mappa delle ombre; le mesh registrate con `addShadowCaster` proiettano,
  quelle con `receiveShadows` ricevono). Il generatore richiede l'import di effetto collaterale
  `shadowGeneratorSceneComponent`.
- **`ArcRotateCamera`**: camera che orbita attorno a un punto (`target`) con angoli `alpha`/`beta`
  e raggio; `attachControl(canvas)` la collega a mouse, rotella e tocco.
- **Convenzione assi**: Babylon è Y-up e, per default, **sinistrorso**; MuJoCo è Z-up e destrorso.
  Il prototipo imposta `scene.useRightHandedSystem = true` e mette tutte le mesh sotto un nodo
  radice ruotato di −90° attorno a X (vedi §16.1).
- **Pulizia**: `scene.dispose()` elimina mesh, materiali, texture, luci e generatori di ombre;
  `engine.dispose()` libera il contesto WebGL.

### 2.4 Contorno: Vue 3 e Vite

Vue è usato solo per pannelli e controlli (Composition API, `<script setup>`). Vite è il bundler
e il dev server. Due funzioni di Vite usate in modo non ovvio: `import x from '…xml?raw'`
importa un file come stringa, `import url from '…wasm?url'` restituisce l'URL dell'asset dopo
la build.

---

## 3. Architettura e flusso dei dati

### 3.1 Moduli

```
src/
  model/athlete.xml         MJCF: corpo, pallone, presa, attuatori
  model/config.ts           SimulationConfig tipizzata + releaseSpeed()
  fundamentals/*            contratto dei fondamentali, definizione del palleggio, adattatori (PALLEGGIO.md)
  physics/engine.ts         PhysicsEngine: unico punto di contatto con l'API MuJoCo
  controller/gait.ts        traiettorie di riferimento della corsa (funzione pura del tempo)
  controller/kinematics.ts  IK/FK analitica del braccio (funzioni pure)
  controller/targets.ts     PRNG + gaussiana troncata per il target di ogni rilancio
  controller/controller.ts  JuggleController: esegue lo storyboard (riferimenti articolari, presa, assistenza)
  controller/gestureState.ts stato del gesto per atleta, sostituito al reset
  ik/bodyIK.ts              BodyIK: cinematica inversa generica (volontà sui nodi → ctrl)
  ik/bodyIntents.ts         volontà del palleggio con BodyIK: sguardo, braccia (sperimentale)
  machine/simMachine.ts     statechart XState + funzioni di lettura dello stato
  sim/simulation.ts         Simulation: il tick (osserva → decide → comanda → integra → misura)
  sim/fixedStep.ts          accumulatore a passo fisso
  telemetry/telemetry.ts    ring buffer, campioni, metriche per ciclo, export JSON
  app/runtime.ts            AppRuntime: requestAnimationFrame, collega sim, vista e UI
  view/sceneView.ts         SceneView: Babylon.js, sola lettura dal solver
  view/renderPolicy.ts      limiti di risoluzione e di fotogrammi al secondo (carico GPU)
  view/athleteMesh.ts       un uomo = una mesh con ossa rigide e un atlante di texture
  view/textures.ts          colori procedurali del pallone, dell'atleta (maglia, numero) e del parquet
  ui/App.vue, StateTreeNode.vue, i18n/it.ts, style.css
```

Le dipendenze vanno in una sola direzione:

```
ui (Vue) ──► app/runtime ──► sim/simulation ──► physics/engine ──► MuJoCo WASM
                 │                 │  │
                 │                 │  ├──► controller/* (funzioni pure + JuggleController)
                 │                 │  └──► ik/* (BodyIK: copia di lavoro di MjData, solo ctrl)
                 │                 └─────► machine/simMachine (XState)
                 └──► view/sceneView ──(sola lettura)──► physics/engine
```

`Simulation` non sa nulla del browser. La stessa classe gira in Node nei test e nella validazione
lunga, con lo stesso WASM.

### 3.2 Chi è autorevole su cosa

| Informazione | Fonte autorevole | Chi la legge |
|---|---|---|
| Pose, velocità, contatti, forze | `MjData` (solver) | controllore, macchina (tramite osservazioni), vista, telemetria |
| Fase corrente (contatto, riposo, …) | attore XState | controllore, telemetria, HUD |
| Riferimenti articolari (`ctrl`) | `JuggleController` | solver |
| Tempo | `data.time`, `engine.tick` | tutti; **mai** l'orologio di sistema per la logica |

L'orologio reale (`performance.now()`) serve solo a decidere **quanti** passi eseguire per frame
e a misurare le prestazioni.

### 3.3 Un frame e un tick

Un **frame** è un ciclo di disegno del browser (~16 ms a 60 fps). Un **tick** è un passo di
fisica (1 ms). A ogni frame `AppRuntime.onFrame` chiede all'accumulatore quanti tick servono per
recuperare il tempo trascorso (≈16 a 1×, ≈4 a 0,25×), li esegue con `Simulation.tick()` e poi
disegna una volta. Dentro un tick:

```
 ┌──────────── Simulation.tick() ────────────────────────────────────────────┐
 │ 1. OSSERVA   contatti, pallone, testa, spalle, tronco, piedi, giunti       │
 │ 2. PRE-CALC  controller.compute(fase attuale) → serve releaseReady         │
 │ 3. DECIDE    actor.send(TICK{osservazione}) → eventuale cambio di fase     │
 │ 4. COMANDA   se la fase è cambiata, controller.compute(nuova fase)         │
 │              applyActuation, setGrip, setBallExternalForce                 │
 │ 5. INTEGRA   mj_step (1 ms)                                                │
 │ 6. MISURA    limite forza presa, metriche di ciclo, NaN/avvisi, telemetria │
 └────────────────────────────────────────────────────────────────────────────┘
```

---

## 4. Il modello fisico: `athlete.xml`

### 4.1 Opzioni globali

```xml
<compiler angle="radian" autolimits="true"/>
<option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast" density="0" viscosity="0"/>
```

- Angoli in radianti; `autolimits` attiva i limiti dei giunti che hanno un `range`.
- **Passo 1 ms.** La specifica proponeva 2 ms, ma con 2 ms il contatto mani-pallone (~80 ms)
  durava troppo pochi passi e la presa andava in timeout (misura in VALIDATION.md).
- `implicitfast`: integratore semi-implicito, più stabile con smorzamenti e guadagni alti.
- `density=0`, `viscosity=0`: niente aria. Il volo del pallone è puramente balistico
  (verificato nei test: accelerazione in volo = g con errore ~1e-14).

I `default` impostano per tutti i giunti smorzamento 1, `armature` 0,01 (inerzia aggiunta che
stabilizza i giunti leggeri) e limiti attivi; per tutte le geom collisioni **disattivate**
(`contype=conaffinity=0`). Le collisioni sono riattivate solo dove servono.

### 4.2 Corpo umano

Convenzioni: l'uomo guarda verso **+X**, la sua sinistra è **+Y** (suffisso `_sx`), la destra
**−Y** (`_dx`). Altezza nominale 1,80 m (sommità della testa in posa eretta), massa ~75 kg.

```
world
└─ bacino (pos z=0,95)       joint root_z: slide verticale, −0,25…+0,10 m   ← UNICO legame col mondo
   ├─ tronco                 lombare_flex (Y), lombare_lat (X)
   │  ├─ collo               collo_flex (Y)
   │  │  └─ testa            (nessun giunto)  site sommita_testa
   │  ├─ omero_sx            spalla_abd_sx (X), spalla_flex_sx (−Y), spalla_rot_sx (Z)
   │  │  └─ avambraccio_sx   gomito_sx (−Y)
   │  │     └─ mano_sx       polso_flex_sx (−Y), polso_dev_sx (X)   site palmo_sx
   │  └─ omero_dx …          (speculare: assi X e Z invertiti)
   ├─ coscia_sx              anca_flex_sx (−Y), anca_abd_sx (X), anca_rot_sx (Z)
   │  └─ tibia_sx            ginocchio_sx (Y)
   │     └─ piede_sx         caviglia_flex_sx (−Y), caviglia_inv_sx (X)
   └─ coscia_dx …
pallone (pos z=3,0)          joint pallone_libero: free (6 DOF)
```

Punti da notare:

- **Il bacino ha un solo grado di libertà** (`root_z`, attuato). Non ha un giunto `free`, quindi
  non può traslare in orizzontale né ruotare. È la "stabilizzazione dichiarata": l'uomo non può
  cadere e la corsa non richiede un controllo dell'equilibrio. Il commento nell'XML e la UI lo
  dichiarano.
- Gli assi dei giunti destri sono specchiati (`axis="-1 0 0"` per l'abduzione, `"0 0 -1"` per la
  rotazione). Così **lo stesso angolo** produce movimenti simmetrici a sinistra e a destra, e il
  controllore usa le stesse formule per i due lati.
- L'ordine dei giunti dentro un corpo conta: MuJoCo applica le rotazioni nell'ordine in cui sono
  dichiarate. La spalla è abduzione → flessione → rotazione: `kinematics.ts` replica esattamente
  questa catena.
- La mano ha la sfera di contatto spostata di 9 cm verso la linea mediana (`pos="0 -0.090 -0.065"`
  a sinistra). Il palmo "guarda" verso l'interno, come in un palleggio a due mani, e il braccio
  può lavorare nel piano sagittale.
- La testa ha un piccolo box `g_visiera` sul davanti, per vedere dove guarda.

### 4.3 Collisioni

Con le maschere di bit (commento in testa all'XML). Due geom collidono se
`(contype1 & conaffinity2) || (contype2 & conaffinity1)` è diverso da zero:

| Geom | contype | conaffinity | Collide con |
|---|---|---|---|
| pavimento | 1 | 22 (=2+4+16) | piedi, pallone, segmenti |
| piedi | 18 (=2+16) | 16 | pavimento, segmenti |
| pallone | 4 | 24 (=8+16) | mani, segmenti, pavimento |
| mani (sfere) | 24 (=8+16) | 16 | pallone, segmenti (anche l'altra mano) |
| segmenti (classe `segmento`) | 16 | 16 | tutti gli altri segmenti, pavimento, pallone |

**Tutti i segmenti del corpo collidono fra loro**: nessuna parte può attraversarne un'altra.
Ci sono tre eccezioni:
- MuJoCo esclude da sé le coppie **padre-figlio** (per esempio omero e tronco), che si toccano
  per costruzione all'articolazione;
- l'XML esclude esplicitamente **tronco↔cosce** (`<contact><exclude>`), che si sovrappongono
  attorno all'anca pur non essendo padre-figlio (c'è il bacino in mezzo);
- la coppia **mano↔mano** ha parametri propri (`<pair>`, `solref 0,004`, più rigido): sotto il
  carico della presa il tendine palmo-pallone-palmo tende a stringere i palmi.

Prima che venissero aggiunte queste collisioni il moto conteneva compenetrazioni reali: mani
nelle cosce nella posa iniziale, mani sovrapposte in presa (VALIDATION). Per questo il reset ora
mette le braccia nella posa di riposo (`setInitialPose`, §6.7).

Durante la presa la `conaffinity` del pallone va a 0 (§6.4): il pallone smette di collidere con
mani e segmenti, e la presa lo sostiene da sola.

Le mani e il pallone hanno `solref="0.01 1"` e `solimp="0.9 0.99 0.001"`. In MuJoCo i contatti
sono "morbidi": `solref` (costante di tempo, smorzamento) e `solimp` (impedenza) regolano quanto
il contatto è rigido. 10 ms con smorzamento critico dà un contatto rigido ma senza rimbalzi.

### 4.4 Presa temporanea: tendine + vincolo di uguaglianza

```xml
<tendon><spatial name="t_presa">
  <site site="palmo_sx"/><site site="centro_pallone"/><site site="palmo_dx"/>
</spatial></tendon>
<equality>
  <tendon name="presa" tendon1="t_presa" polycoef="0 0 0 0 0" active="false" solref="0.02 1"/>
</equality>
```

- Il **tendine** `t_presa` misura `|palmo_sx − centro| + |centro − palmo_dx|`.
- Il **vincolo di uguaglianza** `presa`, se attivo, impone `L − L0 = polycoef[0]` (L0 è la
  lunghezza nella posa iniziale). Il codice scrive in `polycoef[0]` lo scostamento attuale al
  momento dell'attivazione, così il vincolo "congela" la lunghezza corrente senza scatti.
- Effetto fisico: il pallone non può allontanarsi dai palmi (la somma delle distanze non cresce),
  ma può scorrere lungo l'ellisse con fuochi nei due palmi. In verticale quindi il pallone è
  sostenuto dalle mani; in orizzontale è quasi libero lungo X. Da qui la necessità
  dell'assistenza orizzontale (§10.7).
- `active="false"`: di default il vincolo è spento. Lo accende e spegne `PhysicsEngine.setGrip`.
- `solref="0.02 1"`: vincolo un po' cedevole (20 ms). Con 10 ms i picchi d'urto superavano il
  limite di 400 N.

### 4.5 Attuatori

Un attuatore `general` per ogni giunto tranne il pallone: PD come spiegato in §2.1. I valori
seguono la scala dei segmenti:

| Gruppo | kp | kv | forcerange |
|---|---|---|---|
| `root_z` (bacino) | 30 000 | 1 500 | ±4000 N |
| lombari | 12 000 | 400 | ±1500 N·m |
| spalla abd/flex | 3 500 | 140 | ±400 |
| gomito, spalla rot | 2 500 | 100 | ±300 |
| polso | 3 000 | 60 | ±300 |
| anca flex/abd | 1 500 | 60 | ±400 |
| ginocchio | 1 000 | 40 | ±300 |
| caviglia, collo | 300 | 15 | ±150 / ±80 |

Sono motori di posizione, non muscoli: il commento nell'XML lo dichiara. Il rapporto `kv/kp` di
ogni attuatore è letto dal modello compilato (`feedforwardRatios`, §13.6), non duplicato nel
codice.

---

## 5. Configurazione: `model/config.ts`

`SimulationConfig` raccoglie **tutti** i parametri numerici, ognuno con un commento JSDoc e
l'unità. `DEFAULT_CONFIG` è l'unica istanza usata. Alcuni gruppi:

- **Passo e loop**: `dt` (deve coincidere con `timestep` dell'XML: `Simulation` lancia un errore
  se differiscono), `maxSubstepsPerFrame = 100`, `maxFrameDelta = 0,1 s`.
- **`athlete`**: parametri della corsa (`stepFrequency` 2,7 passi/s, `stanceFraction` 0,65,
  ampiezze di anca/ginocchio/caviglia), posa di riposo delle braccia.
- **`palleggio`**: la definizione del fondamentale (`src/fundamentals/palleggio.ts`, immutabile;
  dettagli in PALLEGGIO.md). Storyboard delle fasi e parametri del gesto:
  - `target`: `headMultiple = 2` (target = sommità testa + 2·H), `sigma = 1/3`,
    `maxDeviation = 1`, `seed`.
  - `reception`: `catchHeight = 2,08 m` (quota del centro pallone dove le mani lo
    aspettano), `palmBelowBall = 0,112 m`, `palmHalfSpacing = 0,10 m`, `contactForward = 0,03 m`
    (asse di palleggio davanti alla testa eretta), `readyDrop`, `trackRange`.
  - `posture`: apertura dei gomiti `elbowSwivel`, inclinazione della schiena `backLean`
    (0,18 rad ≈ 10°), estensione del collo, ritrazione dopo il rilascio.
  - `stroke`: `cushionDepth = 0,10 m` (frenata), `pushStroke = 0,16 m` (spinta),
    `maxPlanAcceleration`, `pushTaper`, `syncRatio`, `syncDepth`, `syncAcceleration`.
  - `timing`: `lowerDuration`, `raiseDuration` (0,45 s), `prepMargin` (0,25 s),
    `contactGoal = 0,12 s`, `contactTimeout = 0,2 s`.
  - `interaction`: `gripForceLimit = 400 N`, `assistMaxHorizontal = 40 N`, guadagni PD;
    `stroke.maxReleaseSpeed = 12 m/s`.
- **`ik`**: `armSolver` (`'analytic'` di default; `'generic'` sperimentale, §11.5), `gaze`
  (sguardo verso il pallone con l'IK generica), `clearance` (0,01 m) e `preferredArm` (postura
  preferita del braccio per l'IK generica).
- **`telemetry`**: capacità dei ring buffer.

`releaseSpeed(g, zTarget, z)` è la formula balistica `v = √(2·g·(zTarget − z))`: la velocità
verticale con cui un oggetto lanciato da `z` arriva fermo a `zTarget`. Da 2,14 m a 5,40 m servono
circa 8,0 m/s.

Un test (`tests/solver.test.ts`) confronta masse e dimensioni di config con quelle del modello
compilato, per evitare che i due file divergano.

---

## 6. Involucro del solver: `physics/engine.ts`

`PhysicsEngine` è **l'unico** file che parla con l'API MuJoCo. Tutto il resto usa i suoi metodi.

### 6.1 Contratti esportati

- `Vec3`, `BodyPose` (posizione + quaternione MuJoCo `w,x,y,z`).
- `ContactSample {tick, bodyA, bodyB, distance?}`: coppia di corpi in contatto e distanza
  firmata delle superfici (negativa = compenetrazione del contatto morbido).
- `SimulationSnapshot {tick, time, bodyPoses, ballPosition, ballVelocity}`.
- `ActuationCommand {tick, jointTargets}`: mappa **nome attuatore → ctrl**.
- `ContactObservation`: riassunto dei contatti di un passo: c'è contatto mani-pallone? Quanti?
  Il pallone tocca il pavimento? Forza totale delle mani sul pallone? Più i campioni grezzi.

### 6.2 Costruttore: tutto risolto per nome

```ts
this.model = mj.MjModel.from_xml_string(xml);
this.data = new mj.MjData(this.model);
this.ballBodyId = this.requireId(MJOBJ_BODY, 'pallone');
const ballJoint = this.requireId(MJOBJ_JOINT, 'pallone_libero');
this.ballQposAdr = m.jnt_qposadr[ballJoint];
...
```

- `requireId` chiama `mj_name2id` e **lancia un errore** se il nome non esiste. Se qualcuno
  rinomina un elemento nell'XML, l'app fallisce subito con un messaggio chiaro invece di leggere
  l'indice sbagliato.
- `ballQposAdr`/`ballDofAdr` sono gli offset del pallone in `qpos` (7 valori) e `qvel` (6).
- `ballConaffinity` salva il valore originale della maschera del pallone, per ripristinarla dopo
  la presa (§6.4).
- `actuatorIds` mappa nome → indice di ogni attuatore. `applyActuation` lo usa per scrivere in
  `data.ctrl`.
- Alla fine chiama `reset()`.

### 6.3 Stato e comandi

- `reset(ballHeight?, ballX?, ballY?)`: `mj_resetData`, poi scrive la posizione iniziale del
  pallone direttamente in `qpos`. Azzera le forze esterne, spegne la presa, ripristina il
  contatto mani-pallone e chiama `mj_forward` per avere subito pose e contatti coerenti.
  Azzera `tick`.
- `applyActuation(cmd)`: copia `jointTargets` in `data.ctrl`. Lancia un errore per un nome
  sconosciuto: un refuso nel controllore non passa inosservato.
- `setBallExternalForce(f)`: scrive in `xfrc_applied`, l'array (6 valori per corpo: forza +
  coppia, nel riferimento mondo) delle forze esterne arbitrarie applicate al centro di massa. È
  il canale con cui passa l'assistenza orizzontale. Il codice che lo chiama garantisce che sia
  non nullo **solo** con presa attiva (§13.3).
- `step()`: `mj_step` + `tick++`.

### 6.4 Presa: `setGrip(on)`

```ts
if (on) {
  const stride = eqData.length / this.model.neq;
  eqData[o] = len[g.tendonId] - len0[g.tendonId];   // polycoef[0]: congela la lunghezza attuale
  for (let k = 1; k < 5; k++) eqData[o + k] = 0;
  act[g.eqId] = 1;                                   // data.eq_active
  this.model.geom_conaffinity[this.ballGeomId] = 0;  // sospende il contatto mani-pallone
} else {
  act[g.eqId] = 0;
}
```

1. `eq_data` è un array di parametri per ogni vincolo. Lo `stride` è calcolato invece di usare
   una costante, così non dipende dalla versione di MuJoCo.
2. `eq_active` (in `MjData`) accende il vincolo.
3. **Doppio conteggio evitato.** Durante la presa il pallone è sostenuto dal vincolo. Se anche il
   contatto mani-pallone restasse attivo, le mani spingerebbero due volte. Il codice azzera la
   `conaffinity` del pallone **nel modello**: il pallone non collide più con mani e segmenti
   (contype 24 o 16 & 0 = 0; contype 4 del pallone & conaffinity 16 = 0) ma continua a collidere
   con il pavimento (contype 4 & conaffinity 22 del pavimento ≠ 0).
4. Allo spegnimento la `conaffinity` **non** viene ripristinata subito: lo fa `Simulation` appena
   le superfici si separano (§13.3). Altrimenti la piccola compenetrazione residua al rilascio
   produrrebbe una spinta extra.

`handContactSuspended` e `restoreHandContact` espongono questo stato. `handBallClearance()`
calcola la distanza minima superficie-superficie fra pallone e mani dalle posizioni dei geom.

> Nota per la review: questo è l'unico punto in cui si modifica `MjModel` a runtime
> (`geom_conaffinity`, `eq_data`). Funziona perché MuJoCo rilegge il modello a ogni passo, ma è
> uno stato nascosto: `reset()` lo ripristina esplicitamente.

### 6.5 Misure di forza

- `ballNonGravityForce()`: `F = m·(qacc − g)`. È la somma di **tutte** le forze sul pallone
  diverse dalla gravità (contatti, vincolo, assistenza), ricavata dall'accelerazione che il
  solver ha appena calcolato. È il modo più semplice per misurare la forza del vincolo di presa,
  che non compare tra i contatti.
- `observeContacts(collectSamples)`: scorre `data.contact`. Per ogni contatto:
  - se è tra pallone e mano copia `frame` (la matrice 3×3 del riferimento del contatto: la prima
    riga è la normale); in ogni caso chiama `c.delete()` subito: ogni `get(i)` crea un oggetto WASM da liberare;
  - se coinvolge il pallone e il pavimento → `ballFloor = true`;
  - se coinvolge il pallone e una mano → `handBall = true` e somma la forza: `mj_contactForce`
    restituisce la forza nel riferimento del contatto, il codice la ruota nel mondo con
    `frameᵀ·f`. Il segno dipende da quale dei due geom è il pallone, perché MuJoCo esprime la
    forza che geom1 esercita su geom2;
  - il `finally` libera il vettore `contacts`.

### 6.6 Diagnostica

- `findNonFinite()`: cerca NaN/Infinity in `qpos`, `qvel`, `qacc`.
- `instabilityWarnings()`: legge i contatori di avviso `BADQPOS/BADQVEL/BADQACC`. Quando MuJoCo
  rileva un'instabilità **azzera da solo lo stato** e incrementa il contatore. Senza questo
  controllo il prototipo vedrebbe un "reset occulto" (l'uomo che torna in posa iniziale). Il
  simulatore lo tratta come una divergenza (§13.5). Attenzione all'API: `data.warning` è una
  vista da **non** eliminare, ma ogni `warning.get(i)` crea un wrapper nell'heap WASM che **va**
  eliminato (`stat.delete()`). Prima non lo era: l'heap cresceva ogni ~20 s simulati e le viste
  tipizzate già lette (per esempio `model.jnt_range`) diventavano vuote.
  - Leggere `data.warning` costa 8 chiamate embind e avveniva due volte per tick. Ora il conteggio
    resta in cache e `step()` lo invalida solo quando serve: MuJoCo emette questi avvisi sempre
    insieme al reset automatico di `MjData`, che riporta il tempo a 0 (poi +dt). Se dopo
    `mj_step` il tempo non è esattamente `t0 + dt`, cioè la stessa somma in doppia precisione del
    solver, gli avvisi vengono riletti. Il primo passo e ogni `reset`/`setInitialPose` li
    rileggono sempre. Il test `performance.test.ts` verifica che un NaN iniettato venga rilevato.

### 6.7 Altro

`snapshot()` produce `SimulationSnapshot` (salta il corpo 0, `world`). `dispose()` libera
`DoubleBuffer`, `MjData` e `MjModel` ed è idempotente. `setInitialPose(pose)` imposta angoli per
nome solo al reset, prima del primo passo: serve a partire da una posa senza compenetrazioni.

**Viste tipizzate e crescita dell'heap.** Le proprietà come `data.qpos` restituiscono viste sulla
memoria WASM. Se l'heap cresce (allocazioni nel WASM), le viste lette prima si staccano e
diventano vuote.

**Viste in cache (`physics/views.ts`).** Ogni lettura di `data.qpos` passa da embind e crea una
nuova vista: tra controllore, IK e vista erano migliaia per tick, con un costo misurabile.
`FieldViews` crea la vista di un campo una volta sola e la riusa; la ricrea solo se è staccata
(`buffer.byteLength === 0`, cioè l'heap è cresciuto). `BufferView` fa lo stesso per
`DoubleBuffer.GetView()`. Il motore espone `engine.dv` (campi di `MjData`) e `engine.mv` (campi di
`MjModel`); l'IK ha la sua `FieldViews` sui dati di lavoro. Le viste condividono la memoria del
solver, quindi letture e scritture (`ctrl`, `xfrc_applied`, `eq_active`, `geom_conaffinity`)
sono identiche a quelle dirette: la validazione dà risultati uguali bit a bit. La cache vale solo
per i campi a dimensione fissa; `contact` e `efc_*` cambiano dimensione e si leggono come prima.

---

## 7. Corsa sul posto: `controller/gait.ts`

`gaitAt(time, cfg)` è una **funzione pura del tempo simulato**. Restituisce i riferimenti di anca,
ginocchio e caviglia di entrambe le gambe, più quota e velocità del bacino. È un generatore di
traiettorie a catena aperta: non legge lo stato del solver.

### 7.1 Ritmo

- Un passo dura `T = 1/stepFrequency` = 0,370 s. Una falcata = 2 passi.
- Ogni passo: appoggio su un solo piede per `tS = 0,65·T` ≈ 0,241 s, poi volo per
  `tF = T − tS` ≈ 0,130 s. Passi pari: appoggio sinistro; passi dispari: destro.

### 7.2 Quota dell'anca (la "molla")

- **Volo**: parabola balistica `z = hTouch + v0·t − ½·g·t²` con `v0 = g·tF/2`. La parabola
  torna alla quota di partenza esattamente dopo `tF` (≈2 cm di salita).
- **Appoggio**: avvallamento `z = hTouch − A·sin(π·s)` con `s ∈ [0,1)`. L'ampiezza
  `A = v0·tS/π` (≈4,9 cm) è scelta perché la derivata all'atterraggio valga `−v0` e allo stacco
  `+v0`: **la velocità è continua** fra volo e appoggio, niente scatti per gli attuatori.
- `hTouch` è la quota dell'anca con la gamba quasi tesa (ginocchio a `touchdownKnee`).
- `rootZ = hipZ − HIP_HEIGHT0`: il riferimento dello slide del bacino.

### 7.3 Gambe

Funzioni d'appoggio:

- `legLength(knee)`: distanza anca-caviglia (teorema del coseno).
- `legUnderHip(d)`: l'inversa. Dato un dislivello `d`, trova ginocchio e anca che mettono la
  caviglia **esattamente sotto** l'anca. Così il piede non scivola.
- `flat(l) = knee − hip`: angolo di caviglia che tiene la suola parallela al suolo.

**Gamba d'appoggio** (`t < tS`): IK sulla quota dell'anca, piede piatto. Nell'ultimo 40%
dell'appoggio aggiunge una flessione plantare (`toePush`): il piede ruota sull'avampiede e la
gamba si accorcia di `TOE·sin(push)` per non sollevare il bacino. `STANCE_PRELOAD` (4 mm) fa
compenetrare leggermente il piede nel suolo, così il contatto c'è davvero e il peso si trasferisce.

**Gamba libera** (oscillazione da `tS` a `2T`):

- `lift`: profilo a plateau. Sale subito dopo lo stacco, resta alto, scende nell'ultimo 40% per
  atterrare con la gamba tesa.
- Il ginocchio si flette di `kneeLift·lift` (il tallone va verso il gluteo), l'anca di
  `hipSwing·sin²(πs)` (la coscia sale e riscende).
- Agli estremi i riferimenti coincidono con quelli della gamba d'appoggio. Senza questo
  accorgimento ci sarebbe un salto di riferimento al cambio di piede.

`smooth` è la classica smoothstep `3u² − 2u³`: va da 0 a 1 con derivata nulla agli estremi.

### 7.4 Valori per la macchina a stati

`support` ('sx' | 'dx' | null), `stanceProgress` (0 = atterraggio, 0,5 = punto più basso),
`flightProgress`, `stridePhase` (fase sulla falcata, usata per far oscillare le braccia a
riposo).

---

## 8. Cinematica del braccio: `controller/kinematics.ts`

Sono funzioni pure, senza MuJoCo. Il controllore sa **dove** vuole il palmo e deve trovare
**quali angoli** ce lo portano: è la cinematica inversa (IK). Lunghezze: omero 0,30 m,
avambraccio 0,27 m.

### 8.1 `armIK(dx, dy, dz, side)` — soluzione planare a 3 angoli

Ingresso: posizione del **polso** rispetto alla spalla.

1. **Abduzione**: ruotando il braccio attorno a X si sceglie il piano in cui giace. `abd` è
   l'angolo che porta quel piano a contenere il bersaglio. Per bersagli sopra la spalla
   (`dz ≥ 0`) si usa il ramo che passa sopra la testa.
2. Nel piano del braccio il problema è un'IK a due segmenti. Se il bersaglio è troppo lontano o
   troppo vicino, viene riportato sulla sfera raggiungibile (`clamped = true`).
3. **Gomito** dal teorema del coseno.
4. **Flessione**: direzione spalla → polso meno l'angolo interno del triangolo. L'angolo è
   ricondotto all'intervallo `[−π/2, 3π/2)` per restare continuo quando il braccio passa sopra
   la testa.
5. `wrist = π − flex − elbow`: mano verticale (vale solo nel caso planare).

### 8.2 `armIKSwivel(…, swivel)` — gomiti aperti, 4 angoli

Fissate spalla e polso, il gomito può stare in qualunque punto di una circonferenza attorno alla
retta spalla-polso (l'angolo di "swivel"). La soluzione planare dà gomiti stretti. Per aprirli:

1. calcola gomito `e0` e polso `w` della soluzione planare;
2. ruota `e0` di `swivel` attorno all'asse spalla-polso (formula di Rodrigues);
3. ricava abduzione e flessione dalla direzione del nuovo omero, scegliendo fra le due soluzioni
   di `asin` quella più vicina alla planare (continuità);
4. ricava la **rotazione dell'omero** (`rot`) che riporta l'avambraccio verso il polso.

Il polso resta sul bersaglio; cambia solo la posizione del gomito.

### 8.3 `feasibleSwivel`

Con il braccio molto in avanti (schiena inclinata), un'apertura piena richiederebbe una rotazione
dell'omero oltre il limite. La funzione cerca per **bisezione** (10 iterazioni) l'apertura massima
≤ quella desiderata che tiene `|rot| ≤ 0,85` e `abd ≥ −0,42`, con un margine sui limiti dell'XML.
Per questo con la schiena inclinata i gomiti in presa distano 0,46 m invece di 0,55 m.

### 8.4 `wristForVerticalHand(a, want)`

Calcola flessione e deviazione del polso che mettono il palmo a `want` rispetto al polso (sopra e
verso la linea mediana, cioè mano "verticale" e rivolta verso il pallone):

- porta `want` nel riferimento della mano applicando all'indietro le rotazioni di spalla e gomito
  (`q = Fᵀ·want`);
- risolve prima la deviazione (componente y), poi la flessione.

Si usano gli angoli **misurati** di spalla e gomito, non quelli desiderati: se il braccio è in
ritardo sul riferimento, il polso compensa e la mano resta comunque verticale.

### 8.5 Altre funzioni

- `armFK4`, `armFK`: cinematica diretta, usate nei test per verificare l'IK (IK → FK → stesso
  punto).
- `toBodyFrame(R, v) = Rᵀ·v`: esprime un vettore del mondo nel riferimento di un corpo. Serve
  perché le spalle sono figlie del tronco: con la schiena inclinata gli angoli di spalla vanno
  calcolati nel riferimento del tronco. Prima di questa correzione le mani si incrociavano.
- `rotX`, `rotNegY`, `rotZ`: rotazioni elementari con gli stessi assi dei giunti dell'XML.

---

## 9. Target casuale: `controller/targets.ts`

- `mulberry32(seed)`: generatore pseudo-casuale a 32 bit, piccolo e deterministico.
  `Math.random` non è inizializzabile con un seme: con lui la sequenza dei target non sarebbe
  riproducibile tra un reset e l'altro e i test non sarebbero deterministici.
- `TargetSampler.deviation()`: gaussiana con Box-Muller (`√(−2 ln u1)·cos(2π u2)`), moltiplicata
  per σ. Se supera ±`maxDeviation` il campione viene **scartato e rigenerato**: è una gaussiana
  troncata vera, non un clamp (che accumulerebbe probabilità sui bordi). Con σ = 1/3 m e taglio a
  1 m (3σ) si scarta lo 0,27% dei campioni.
- `next()` = nominale + scostamento; `max` serve a verificare che il target più alto possibile
  sia raggiungibile (§13.4).
- `reset()` ricrea il generatore dal seme: dopo un Reset la sequenza dei target è identica.

---

## 10. Il controllore: `controller/controller.ts`

`JuggleController` è il "cervelletto". A ogni tick riceve un'osservazione e la fase corrente e
restituisce:

```ts
interface ControllerOutput {
  command: ActuationCommand;   // ctrl di tutti gli attuatori
  grip: boolean;               // vorrei la presa attiva
  requiredSpeed: number;       // velocità verticale necessaria da qui al target
  releaseReady: boolean;       // è il momento di lasciare il pallone
  planAcceleration: number;    // accelerazione pianificata (diagnostica)
  horizontalAssist: Vec3;      // forza orizzontale richiesta sul pallone
}
```

**Invariante**: il controllore non scrive mai nel solver. Produce solo richieste; è `Simulation`
a decidere se applicarle (per esempio, la presa solo dopo un contatto reale).

### 10.1 Costruzione

Oltre a configurazione, rapporti kv/kp e riferimento della testa, il costruttore accetta due
risolutori facoltativi di volontà (interfacce definite nel controllore, implementate in
`ik/bodyIntents.ts`): `ArmIntentSolver` (braccia come volontà sui palmi) e `GazeSolver` (sguardo
verso un punto). Così il controllore resta testabile senza solver e non dipende da MuJoCo.

- `nominalTarget = sommitàTesta.z + 2·H` (≈5,40 m). La sommità della testa è misurata dal solver
  in posa eretta a t=0 e poi resta fissa: il sobbalzo della corsa non sposta il target.
- `axis` = asse di palleggio, una verticale fissa nel mondo 3 cm davanti alla sommità della testa
  eretta. Con la schiena inclinata indietro la testa arretra, quindi l'asse cade davanti alla
  fronte.

### 10.2 Stato interno

Il controllore ha stato, ed è importante sapere quale:

| Campo | A cosa serve |
|---|---|
| `prevVz`, `prevTick`, `lastAcc` | stima dell'accelerazione del pallone (differenza finita) |
| `prevShoulder`, `shoulderVel` | velocità delle spalle, per il feedforward dell'IK |
| `plan` | piano verticale/orizzontale del contatto corrente (§10.6) |
| `antZ`, `antV`, `syncStarted` | discesa sincronizzata delle mani prima dell'impatto (§10.5) |
| `releasePalmZ` | quota a cui si fermano le mani al rilascio |
| `prevPhase`, `lastPose`, `fromPose`, `retractPose`, `fromLean`, `lastLean` | interpolazioni delle braccia e della schiena fra le fasi |
| `zTarget`, `sampler` | target del rilancio corrente |

`compute(inp, recompute)` può essere chiamato **due volte nello stesso tick** (§13.2). Con
`recompute = true` non aggiorna le stime basate su differenze finite (accelerazione, velocità
delle spalle) né integra il piano, altrimenti avanzerebbero due volte.

### 10.3 Struttura di `compute`

1. **Cambio di fase delle braccia.** Entrando in `lowering` o `raising` salva la posa di
   partenza (`fromPose` = ultimo riferimento inviato) e l'inclinazione di partenza. Entrando in
   `lowering` calcola anche `retractPose`: le mani 12 cm sotto la quota di presa, per staccarsi
   subito dal pallone.
2. `sArm`/`sArmRate`: avanzamento smoothstep (e sua derivata) della transizione in corso. Il
   tempo d'ingresso nella fase (`armPhaseStart`) viene dal context della macchina XState.
3. **Gambe e bacino**: `gaitAt(t)` e `gaitAt(t + 4 ms)`. La differenza finita dà le velocità per
   il feedforward. Abduzione, rotazione d'anca e inversione di caviglia restano a 0.
4. **Schiena e collo** (§10.4).
5. **Stima pallone e spalle** (solo se non è un ricalcolo).
6. **Piano del contatto** (§10.6).
7. **Bersagli dei palmi** secondo la fase (§10.5).
8. **IK delle braccia**, interpolazioni, scrittura dei riferimenti con limiti di sicurezza.
9. **Decisione di rilascio** (§10.6).
10. **Assistenza orizzontale** (§10.7).

Il metodo privato `ref(out, name, q, qd)` scrive `ctrl = q + (kv/kp)·qd` (feedforward, §2.1).

### 10.4 Postura: schiena e sguardo

`lean` va da 0 (eretto, braccia a riposo) a 1 (ricezione):

- `rest` → 0; `anticipate`, `contact`, `push`, `release` → 1;
- `lowering`/`raising` → interpolazione smoothstep dal valore d'ingresso verso 0/1. Se la
  risalita interrompe una discesa a metà, parte dal valore corrente, senza scatti.

Riferimenti: `lombare_flex = −backLean·lean` (negativo = indietro, perché l'asse del giunto è +Y
e l'uomo guarda +X). Il collo:

- con `GazeSolver` (default): in ricezione si chiede la volontà «guarda il pallone» (§11.5),
  dal centro della testa verso il centro del pallone, con la velocità del pallone come
  feedforward. Il riferimento del collo è una miscela pesata da `lean`:
  `−neckRest·(1−lean) + q_sguardo·lean`. A riposo (`lean = 0`) la volontà non viene nemmeno
  chiesta e `gazeFeasible` vale `null` (HUD: «non richiesto»);
- senza `GazeSolver`: estensione fissa fra `neckRest` e `neckExtension`.

Il limite di estensione del collo nell'XML è −0,90 rad. Mentre il pallone è alto lo sguardo
resta al limite, e il risultato lo dichiara (`limiteArticolare`).

Nel bagher il pallone scende fin sotto il mento: lo sguardo è limitato da `s.headLimit`
(`posture.maxHeadDrop` del bagher), così la testa resta circa all'orizzonte invece di chinarsi.

### 10.5 Bersagli dei palmi per fase

Il centro orizzontale dei palmi (`cx`, `cy`) di default segue il pallone, limitato a ±0,35 m
dall'asse.

- **`lowering`, `rest`, `raising`**: palmi in posa di ricezione (`catchHeight − below − 4 cm`).
  In `rest` e `lowering` questo bersaglio non viene usato: le braccia seguono `restPose`. In
  `raising` è il punto d'arrivo dell'interpolazione.
- **`anticipate`** — *discesa sincronizzata*. Se le mani stessero ferme, il pallone (~8 m/s)
  le colpirebbe con un urto violentissimo. Le mani quindi accelerano verso il basso (250 m/s²)
  fino al 60% della velocità del pallone (`syncRatio`). La discesa parte alla distanza `gStart`
  per cui le mani raggiungono quella velocità proprio all'impatto: con accelerazione `a` da ferme,
  servono `t1 = vs/a` secondi, in cui il pallone recupera `t1·(|v| − vs/2)`. La discesa si ferma
  comunque dopo `syncDepth` (12 cm).
- **`contact`, `push`**: i palmi seguono il riferimento integrato del piano (§10.6), a
  `palmBelowBall` sotto il centro del pallone.
- **`release`**: i palmi si fermano 2 cm sotto la quota corrente. Senza presa il pallone, più
  veloce, si stacca da solo.

Per ogni braccio:

- `rest`/`lowering`: `restPose` (braccia lungo i fianchi, gomito flesso a 0,45 rad) con
  un'oscillazione di ±0,15 rad in controfase con la gamba dello stesso lato, come nella corsa
  vera;
- altrimenti `armTowards`: IK nel riferimento del tronco, apertura dei gomiti fattibile, polso
  per la mano verticale. Le velocità di feedforward sono differenze finite su 5 ms, compresa la
  velocità delle spalle (il tronco si muove con la corsa);
- `lowering`: parte dalla posa di rilascio, che decade verso `retractPose` con costante di tempo
  50 ms, e si sposta verso il riposo con smoothstep in 0,45 s. Le mani prima scendono sotto il
  pallone, poi vanno lungo i fianchi. In `recover` entrato da `rest`/`lowering` (braccia già basse)
  `retractPose` è la posa d'ingresso: le braccia restano basse e tornano all'oscillazione della corsa;
- `raising`: interpolazione in spazio giunti da `fromPose` alla posa di ricezione, velocità
  continua.

I riferimenti finali vengono limitati poco dentro i limiti dell'XML (`abd ≥ −0,45`, polso entro
`[−1,55, 1,15]` e `±0,38`). Così il PD non spinge mai contro il fine corsa.

### 10.6 Piano del contatto e rilascio

`makePlan` viene chiamato una sola volta, al primo tick in `contact` o `push`:

1. **Estrae il target del nuovo rilancio** (`sampler.next()`). Il target cambia qui, al primo
   contatto, e l'HUD sposta subito gli anelli rossi.
2. `zLow = z0 − cushionDepth` (fine frenata), `zRel = zLow + pushStroke` (rilascio nominale).
3. Velocità iniziale del riferimento = la **meno negativa** fra quella del pallone e quella delle
   mani in discesa sincronizzata. La differenza la assorbono urto e presa; il riferimento non
   salta.
4. Frenata a decelerazione costante `aBrake = v0²/(2·cushionDepth)`, limitata a 400 m/s².
5. Riferimento orizzontale: parte dalla posizione attuale del pallone e si muove a velocità
   costante verso l'asse, in modo da arrivarci dopo un volo completo (`tNext = tUp + tDown`). Il
   pallone viene rilanciato con una piccola componente orizzontale che lo riporta sull'asse alla
   ricezione successiva.

A ogni tick (non di ricalcolo) il piano è **integrato** con passo `dt`:

- in frenata `ar = aBrake` finché `vr < 0`;
- quando `vr ≥ 0` inizia la spinta: `zRel` e `vRel` vengono ricalcolati dal punto più basso
  reale del riferimento, poi `aPush = vRel²/(2·pushStroke)`;
- in spinta `ar = min(aPush, (vRel − vr)/pushTaper)`: l'accelerazione si annulla dolcemente
  avvicinandosi a `vRel` (costante 12 ms). Un gradino d'accelerazione al rilascio darebbe una
  "frustata" a gomito e polso.

Ordini di grandezza per un target di 5,40 m: pallone a ~8 m/s, mani a ~4,8 m/s, frenata
~117 m/s² per ~40 ms, spinta ~200 m/s² per ~40 ms. Contatto totale 72–88 ms misurati.

**Rilascio.** `releaseReady` è vero in `push` quando

```
v.z + max(lastAcc, 0)·dt·releaseLeadSteps ≥ releaseSpeed(g, zTarget, p.z)
```

cioè quando la velocità attuale del pallone, più l'aumento previsto in mezzo passo, basta a
raggiungere il target **dalla quota attuale**. Il criterio usa la velocità misurata, non quella
pianificata: compensa automaticamente cedevolezze e ritardi. Il mezzo passo di anticipo corregge
l'errore di discretizzazione (altrimenti si rilascerebbe sempre fino a 1 ms dopo, con velocità in
eccesso).

### 10.7 Assistenza orizzontale

Con la presa a due palmi il pallone è quasi libero in direzione X (§4.4). Durante `contact` e
`push`, e finché non si è pronti al rilascio, il controllore chiede una forza:

```
f = −kp·(p − pr) − kd·(v − vr) − disturbo
```

È un PD sulla posizione e velocità orizzontali del pallone rispetto al riferimento del piano,
più la compensazione della forza orizzontale che il vincolo di presa ha esercitato nel passo
precedente (`graspDisturbance`, misurata da `Simulation`). Il modulo è saturato a 40 N, `z` è
sempre 0. L'impulso per ciclo è 0,11–0,24 N·s ed è registrato in telemetria.

---

## 11. Cinematica inversa generica: `ik/`

Questo capitolo descrive il modulo che permette al codice applicativo di esprimere una
**volontà** su un nodo del corpo (un sito o un corpo del modello), invece di calcolare angoli
a mano come fa `kinematics.ts` per il braccio (§8).

### 11.1 Idea e invarianti

```
volontà sui nodi ──► BodyIK.solve() ──► q*, q̇*, q̈*, τ ──► ctrl = q* + (kv/kp)·q̇* + τ/kp ──► attuatori PD ──► MuJoCo
                      (copia di lavoro di MjData)                                                (gravità, contatti, urti)
```

- **Non scrive mai lo stato del solver.** `BodyIK` crea un proprio `MjData` di lavoro. A ogni
  `solve()` ci copia `qpos`/`qvel` misurati, ci fa i suoi calcoli (`mj_kinematics`,
  `mj_comPos`, Jacobiani) e alla fine lo riporta allo stato misurato. Il solver vero riceve solo
  `ctrl`. Per questo **nessun vincolo fisico può essere violato dall'IK**: se il bersaglio è
  dentro un altro corpo, contro un limite o oltre la forza dei motori, il corpo fisico
  semplicemente non ci arriva. Il test «stato non modificato» lo controlla bit a bit.
- **Dichiara cosa è realizzabile.** La risposta contiene, per ogni volontà, l'errore residuo e
  i motivi: `fuoriPortata`, `limiteArticolare`, `contatto` (bloccata da un altro segmento),
  `saturazione` (comando oltre la forza dell'attuatore).

### 11.2 API

```ts
interface MotionIntent {
  node: string;            // sito o corpo, es. 'palmo_sx', 'testa', 'piede_dx'
  point?: Vec3;            // punto locale (solo corpi)
  position?: Vec3;         // dove deve stare [m, mondo]
  velocity?: Vec3;         // con position: feedforward; da sola: riferimento integrato
  acceleration?: Vec3;     // da sola: velocità e posizione integrate a passo fisso
  axis?: { local, toward, towardRate?, weight? };  // allinea un asse locale a una direzione
  weight?: number;         // priorità relativa
  tolerance?: number;      // errore accettato per dichiararla realizzabile (default 1 cm)
}
solve({ tick, intents, joints?, posture?, postureWeight?, feedforward?, loads?, clearance? }): IKSolution
```

- `joints` limita i giunti che l'IK può muovere: nomi o gruppi di `JOINT_GROUPS` (`braccio_sx`,
  `collo`, `schiena`, `gamba_dx`, …). Per default sono tutti i giunti attuati sulla catena dei
  nodi richiesti, **escluso il bacino** (`root_z` è la stabilizzazione dichiarata ed è comandato
  dalla corsa). Gli altri giunti restano dove il solver li misura.
- `IKSolution.jointTargets` è pronto per `engine.applyActuation`. `joints[nome]` contiene
  `q`, `qd`, `qdd`, `tau`, `ctrlBias = τ/kp`.

### 11.3 Algoritmo, passo per passo

1. **Riferimenti nel mondo** (`reference`). Con `position` si usa così com'è. Con sola velocità o
   sola accelerazione c'è un integratore per nodo, chiave `id ?? node`. Alla prima richiesta, o
   dopo un'interruzione di più di un tick, parte dalla posizione e dalla velocità **misurate** del
   nodo (J·q̇); poi avanza **una sola volta per tick**. Il controllore può chiamare l'IK due volte
   nello stesso tick (§10), e la seconda chiamata non deve integrare di nuovo.
2. **Posizione** (ciclo iterativo). Si parte «a caldo» dalla soluzione del tick precedente: al
   massimo 10 iterazioni, di solito 1–2. A freddo si parte dalla postura preferita, se c'è, e si
   fanno al massimo 60 iterazioni. Il punto di partenza decide il **ramo** della soluzione: per
   esempio, per lo stesso palmo esistono configurazioni con il gomito aperto o chiuso. In ogni
   iterazione:
   - righe di compito: per un punto, errore `p* − x` (limitato a 0,15 m per iterazione) e
     Jacobiano traslazionale `mj_jacSite`/`mj_jac`; per un asse, errore `a × a*` (vettore di
     rotazione) e Jacobiano rotazionale;
   - righe di distanza minima: per ogni coppia di segmenti che il modello fa collidere e il cui
     moto relativo dipende dai giunti liberi, se `mj_geomDistance` < `clearance`, una riga
     `n·(J₂ − J₁)·Δq = clearance − d` con peso 10⁴ (di fatto un vincolo rigido). Le coppie
     lontane sono scartate prima con le sfere che racchiudono le geometrie;
   - **minimi quadrati pesati e smorzati** con postura nello **spazio nullo**:
     `Δq = z + (JᵀWJ + λ²I)⁻¹·JᵀW·(e − J·z)`, dove `z` è un passo verso la postura preferita. La
     postura muove solo ciò che il compito lascia libero, quindi non lascia errore residuo sul
     compito; λ² = 10⁻⁵. Il sistema è risolto con Cholesky (`solveSPD`);
   - **insieme attivo dei limiti**: se un giunto già al limite verrebbe spinto oltre, lo si
     blocca e il passo viene ricalcolato, così lo sforzo passa agli altri giunti della catena.
     Il passo è poi limitato a 0,15 rad per giunto e tagliato ai limiti con margine di 0,02 rad;
   - arresto per convergenza (errore < 0,1 mm) o per **stallo**: se il passo non muove più nulla,
     per esempio con la richiesta oltre un limite, ulteriori iterazioni sono inutili.
3. **Proiezione finale** sulle sole distanze minime: la posa restituita non compenetra mai.
4. **Velocità**: `q̇* = J⁺·(v* − J_altri·q̇_misurata)`. Il termine `J_altri·q̇` è il moto che i
   giunti **non** liberi danno già al nodo, per esempio il tronco che oscilla con la corsa: i
   giunti liberi forniscono solo la differenza. Per gli assi, la velocità angolare richiesta è
   `ω = t × ṫ / |t|²` se il bersaglio si muove (`towardRate`), altrimenti zero. Le coppie già
   alla distanza minima non possono avvicinarsi; i giunti al limite non possono spingere oltre;
   |q̇| ≤ 25 rad/s.
5. **Accelerazione** (se richiesta): `q̈* = J⁺·(a* − J̇·q̇*)` con `mj_jacDot`.
6. **Feedforward di coppia** (`feedforward`): `'gravity'` usa `mj_rne` a velocità e
   accelerazione nulle (coppie che reggono il peso); `'dynamics'` usa `mj_rne` con q̇* e q̈*. I
   carichi noti sul nodo (`loads`, per esempio la reazione del pallone sulle mani) aggiungono
   −Jᵀ·f. τ è limitato all'intervallo di forza dell'attuatore e diventa uno scostamento del
   riferimento: τ/kp.
7. **Comandi e diagnostica**: `ctrl = q* + (kv/kp)·q̇* + τ/kp`. Un attuatore è segnalato in
   saturazione se `kp·(ctrl − q) − kv·q̇` supera `forcerange`. Restano la distanza minima tra
   segmenti nella soluzione e la coppia più vicina.

### 11.4 Prestazioni

Le chiamate MuJoCo costano microsecondi (`mj_kinematics` ≈ 1 µs, `mj_jacSite` ≈ 3 µs); il costo
è soprattutto JavaScript. Due accorgimenti contano:
- le proprietà dei binding (`model.nv`, `model.geom_rbound`, …) passano per WASM **a ogni
  accesso**, quindi le dimensioni vengono lette una volta nel costruttore;
- le coppie rilevanti per un insieme di giunti liberi vengono messe in cache, e quale giunto muove
  quale corpo è precalcolato in una tabella.

Lo sguardo costa ≈ 0,1 ms per tick; le due braccia (modalità sperimentale) ≈ 1 ms.

### 11.5 Uso nel prototipo: `ik/bodyIntents.ts`

- **`BodyIKGaze`** (attivo): volontà sull'asse +X del corpo `testa` (la visiera) verso il
  pallone, con il solo `collo` libero e la velocità del pallone come `towardRate`. Restituisce
  `{q, qd, feasible}`. Misurato: soluzione esatta all'impatto, ma il collo fisico resta indietro
  di 0,06–0,10 rad perché deve flettersi a ≈ 7 rad/s con un attuatore da 80 N·m. Risultato:
  2–7° di scarto (VALIDATION).
- **`BodyIKArmSolver`** (sperimentale, `ik.armSolver = 'generic'`): le braccia del palleggio come
  volontà sui due palmi (posizione, velocità e accelerazione verticali), mano verticale, postura
  preferita (`preferredArm`, gomiti aperti) e reazione del pallone in feedforward (`gripLoad`,
  aggiornata dal simulatore dopo ogni passo). La mano verticale è una seconda volontà risolta con
  i **soli polsi liberi**, cioè rispetto al braccio misurato: è lo stesso principio di
  `wristForVerticalHand` (§8.4), espresso con l'API generica. Non supera la validazione: il
  pallone non raggiunge la velocità di rilascio (7,34 contro 7,85 m/s). L'IK analitica di default
  ha una dinamica su cui piano di contatto e presa sono stati tarati (§10.6).

---

## 12. La macchina a stati: `machine/simMachine.ts`

### 12.1 Albero completo

```
sim
├─ loading ── LOADED ──► ready          LOAD_FAILED ──► error (fatale)
├─ ready ──── START ───► running        FAULT ──► halted
├─ running  ∥ (parallelo)
│   ├─ locomotion
│   │   ├─ leftStance  ─ absorb → pushOff
│   │   ├─ flightAfterLeft
│   │   ├─ rightStance ─ absorb → pushOff
│   │   └─ flightAfterRight
│   ├─ juggle
│   │   ├─ free  ∥ (parallelo)
│   │   │   ├─ ball: falling (iniziale) | rising
│   │   │   └─ arms: raising (iniziale) → load → anticipate | land | lowering → rest → raising
│   │   │        (KDP-72, palleggio in salto: vedi PALLEGGIO.md; il racconto seguente descrive la
│   │   │         variante sul posto `palleggioSulPosto()`, raising → anticipate dopo 450 tick)
│   │   └─ handling: contact → push → release
│   └─ hist (history profonda)
├─ paused ─── START ───► running.hist   RESET ──► ready
├─ halted ─── RESET ───► ready
└─ error ──── RESET ───► ready (solo se non fatale)
```

Transizioni ereditate da `running`: `PAUSE → paused`, `RESET → ready`, `DIVERGED → error`,
`FAULT → halted`.

### 12.2 Il principio: un solo evento guidato dalla fisica

Tutte le transizioni interne a `running` scattano su `TICK`, il cui payload è una
`TickObservation`:

```ts
{ tick, time, ballZ, ballVz, handBall, grip, ballFloor, releaseReady, timeToCatch,
  gait: { support, stanceProgress } }
```

Le guard sono funzioni pure di `(context, event)`. Non ci sono timer (`after`) né servizi
asincroni: i timeout sono contati in tick simulati (`contactTimedOut` confronta
`obs.tick − contactStartTick` con `timeoutTicks` = 200). La macchina quindi funziona allo stesso
modo a 0,25×, a 1× e in un test che esegue 60 000 tick in un ciclo `for`.

Il context contiene i parametri dei guard già convertiti in tick e metri (`timeoutTicks`,
`missHeight`, `durationTicks` — ogni tempo nominale del palleggio in tick —, `raiseLead`), passati
come `input` da `createSimActor`. La macchina non importa la configurazione: la sua struttura
(stato iniziale e uscite della regione `arms`) è compilata dallo storyboard del palleggio con
`createSimMachine(def)` (vedi `PALLEGGIO.md`, «Storyboard → statechart»); `simMachine` è la
macchina della definizione di base.

### 12.3 Sottomacchina `locomotion`

Segue il generatore di passo, non i contatti misurati:

- `leftStance.absorb → pushOff` quando `stanceProgress ≥ 0,5` (punto più basso: da qui il
  ginocchio spinge invece di ammortizzare);
- `leftStance → flightAfterLeft` quando `support === null`. La transizione è sul padre
  `leftStance`, quindi vale da qualunque sottofase. In volo `stanceProgress` è null, quindi la
  guard del figlio `absorb` è falsa e non toglie la precedenza al padre;
- `flightAfterLeft → rightStance` quando `support === 'dx'`, e così via.

I piedi **realmente** al suolo (dai contatti del solver) sono calcolati a parte da `Simulation` e
mostrati nell'HUD: la validazione verifica che coincidano con il riferimento (0% di tick con due
piedi a terra, 27,8% in volo).

### 12.4 Sottomacchina `juggle`

**Transizione di riserva** su `juggle`: `ballOnGround` → `#sim.halted` con fault
`ballOnGround`. Sta sul padre, quindi scatta solo se nessuno stato interno ha una transizione
abilitata. In pratica un pallone che cade supera prima la soglia `missed` (1,63 m) e viene
segnalato come `ballMissed`: `ballOnGround` resta come rete di sicurezza.

**`free`** (pallone libero) è parallelo, con due transizioni proprie in ordine di priorità:

1. `handBall` (contatto mani-pallone nel solver) → `handling` e `markContactStart` (salva il tick
   nel context);
2. `missed` (pallone sotto `missHeight` = 2,08 − 0,10 − 0,35 = 1,63 m senza contatto) →
   `halted` con fault `ballMissed`.

Attenzione alla priorità (§2.2): le transizioni delle regioni figlie vengono provate **prima**
di quelle di `free`. Se nello stesso tick arrivano il contatto e, per esempio, la fine della
risalita, vincerebbe `raising → anticipate` e il contatto andrebbe perso per un tick. Per questo
tutte le guard delle regioni figlie includono `calm(ctx, e)` ("nessun contatto e pallone non
perso"). Quando c'è un evento del pallone le figlie non hanno transizioni abilitate e scatta
quella di `free`. Il contatto ha quindi **sempre** la precedenza sulle braccia; un test lo
verifica.

- **Regione `ball`**: `rising → falling` quando `vz < 0` (apice). Parte da `falling` perché
  all'avvio il pallone viene lasciato cadere da fermo da 3,6 m.
- **Regione `arms`**:
  Le uscite seguenti sono quelle della definizione di base, generate da `phases.*.advance`
  (`catchSoon`, `standDown`, `elapsed` con guard parametrica `elapsed`); una variante le cambia.
  - `lowering` (braccia che scendono dopo il rilascio):
    1. `catchSoon` → `raising` (volo breve: si risale senza finire la discesa);
    2. `elapsed(lowerDuration)` (450 tick trascorsi) → `rest`;
  - `rest` → `raising` quando `catchSoon`: il tempo balistico all'impatto è ≤
    `raiseLead = raiseDuration + prepMargin` = 0,70 s **e** il pallone non è previsto
    irraggiungibile (`obs.catchUnreachable`, dal piano d'inseguimento del tick precedente). Con il
    pallone destinato a essere perso le braccia restano in `rest`, nell'oscillazione della corsa,
    senza alzare le mani; se il piano torna `tracking` la risalita riparte;
  - `raising` → `anticipate` dopo 450 tick;
  - `anticipate`: nessuna uscita propria. Si esce solo con il contatto (transizione di `free`).

  Parte da `def.initial` (base: `raising`, perché all'avvio le braccia sono lungo i fianchi e
  devono salire). `markArmStart` salva il tick d'ingresso nella fase (ogni transizione nominale e
  l'ingresso in `contact`/`push`/`release`); il controllore lo usa per blend e durate.

**`handling`** (pallone nelle mani):

- `contact` (frenata), in ordine:
  1. `contactTimedOut` → `halted` (`contactTimeout`);
  2. `missed` → `halted`;
  3. `ballRisingNoContact` → `free` (rimbalzo verso l'alto senza presa: il ciclo continua come
     un volo);
  4. `ballRising` (`vz ≥ 0`, il pallone è fermo o sale) → `push`.
- `push` (spinta): timeout; `releaseReady` → `release`; `noHandBall` → `free` (pallone perso
  durante la spinta).
- `release`: timeout; `noHandBall` (nessun contatto e presa spenta) → `free`.

Il ritorno a `free` usa un **target multiplo**:

```ts
const TO_FREE_AFTER_THROW = ['#sim.running.juggle.free.ball.rising', '#sim.running.juggle.free.arms.lowering'];
```

Entra in `free` attivando insieme `ball.rising` e `arms.lowering` invece dei rispettivi stati
iniziali.

### 12.5 Pausa con history profonda

`hist: { type: 'history', history: 'deep' }` è figlio di `running`. `paused.on.START` punta a
`#sim.running.hist`: alla ripresa XState riattiva **esattamente** le foglie attive prima della
pausa (es. `rightStance.pushOff` + `free.ball.falling` + `free.arms.rest`). Senza history si
ripartirebbe dagli stati iniziali, incoerenti con lo stato fisico congelato.

### 12.6 Azioni

- `markContactStart`, `markArmStart`, `clearContact`: `assign` sul context.
- `setFault`: azione **parametrizzata** (`{ type: 'setFault', params: { reason } }`). Se l'evento
  è un `FAULT` esterno usa il motivo dell'evento, altrimenti quello dei parametri.
- `setError`: salva il messaggio. `fatal = true` solo per `LOAD_FAILED`: senza WASM non c'è nulla
  da resettare, quindi `error.RESET` ha una guard che lo impedisce.
- `clearAll`: entry di `ready`. Pulisce fault ed errori a ogni reset.

### 12.7 Funzioni di lettura

Lo snapshot XState è un oggetto annidato, scomodo da interrogare. Le funzioni esportate lo
convertono:

- `activePaths(value)`: elenco delle foglie attive come percorsi
  (`running.juggle.free.arms.rest`, `running.locomotion.leftStance.absorb`, …).
- `topState`, `jugglePhase` (fase delle braccia: da `free.arms` o da `handling`), `ballPhase`,
  `locomotionPhase`.
- `regionStates`: uno stato per regione logica (`app`, `locomotion`, `ball`, `arms`). In
  `handling` la regione `ball` non esiste: viene riportata come `'held'` e le braccia come
  `handling.contact` ecc. Serve al registro delle transizioni.
- `stateTree()`: percorre `machine.root` (la definizione compilata) e produce l'albero statico
  per la UI, senza il nodo history. L'albero mostrato è quindi sempre allineato al codice.

`JugglePhase = ArmPhase | HandlingPhase` è il tipo che il controllore riceve: fonde le due
sottomacchine in un'unica "fase delle braccia".

---

## 13. Il tick: `sim/simulation.ts`

`Simulation` possiede `PhysicsEngine`, `JuggleController`, l'attore XState e `Telemetry`. Il
costruttore:

1. crea il motore e verifica `timestep === config.dt`;
2. misura la sommità della testa in posa eretta (riferimento del target e dell'asse);
3. crea `BodyIK` (§11) e, secondo `config.ik`, i risolutori di volontà (`BodyIKGaze`, e
   `BodyIKArmSolver` se `armSolver = 'generic'`); crea il controllore con i rapporti `kv/kp`
   letti dal modello e con quei risolutori;
4. risolve per nome siti dei palmi, spalle, tronco e indirizzi dei giunti delle braccia;
5. usa l'attore ricevuto (dal runtime) o ne crea uno;
6. `resetPhysics()`, sottoscrive l'attore per il registro delle transizioni e invia `LOADED`.

### 13.1 Fase 1 — osservazione

```ts
const contacts = e.observeContacts(true);
const p = e.ballPosition(); const v = e.ballVelocity(); const head = e.headTop();
const on = (f) => contacts.samples.some((c) => (c.bodyA === f && c.bodyB === 'world') || …);
this.feet = …;                                   // piedi al suolo misurati
this.timeToCatch = ballisticTimeTo(p.z, v.z, catchHeight, g);
const gait = gaitAt(e.time, athlete);
```

I contatti letti sono quelli **dell'ultimo `mj_step`**. `ballisticTimeTo` risolve
`z + vz·t − ½·g·t² = zc` e prende la radice positiva più grande (il pallone che **scende** a
`zc`); restituisce Infinity se non ci arriverà mai.

### 13.2 Fasi 2–3 — pre-calcolo, decisione, ricalcolo

```ts
const pre = this.controller.compute({ …, phase: phaseBefore, … });
this.send({ type: 'TICK', obs: { …, releaseReady: pre.releaseReady, … } });
const out = phase === phaseBefore ? pre : this.controller.compute({ …, phase }, true);
```

C'è una dipendenza circolare: la macchina ha bisogno di `releaseReady` (lo calcola il
controllore), e il controllore ha bisogno della fase (la decide la macchina). La soluzione:

1. il controllore calcola con la fase **corrente** e fornisce `releaseReady`;
2. la macchina riceve `TICK` e magari cambia fase;
3. se la fase è cambiata, il controllore **ricalcola** i comandi per la nuova fase
   (`recompute = true`). Il primo tick della nuova fase usa già i riferimenti giusti: per esempio
   al primo tick di `contact` nasce subito il piano.

Se dopo `TICK` lo stato non è più `running` (fault o errore), presa e forza esterna vengono
spente e il tick termina **senza** chiamare `mj_step`.

### 13.3 Fase 4 — attuazione, presa, assistenza

```ts
e.applyActuation(out.command);
e.setGrip(out.grip && (e.gripActive || contacts.handBall));
const assist = e.gripActive && (phase === 'contact' || phase === 'push') ? out.horizontalAssist : ZERO;
e.setBallExternalForce(assist);
```

- **La presa si accende solo su contatto reale**: il controllore la chiede (`out.grip`), ma la
  si attiva solo se il solver ha rilevato un contatto mani-pallone (o se è già attiva). Le mani
  devono davvero arrivare al pallone.
- **L'assistenza esiste solo con presa attiva in `contact`/`push`**. In tutti gli altri casi la
  forza esterna viene azzerata esplicitamente a ogni tick.
- `flightAssistViolations` conta i tick in cui presa o forze esterne risultano attive fuori da
  quelle fasi. Deve restare 0 ed è un criterio di validazione.
- **Ripristino del contatto** dopo il rilascio: appena la distanza mani-pallone supera 5 mm, o al
  più dopo 10 tick, `restoreHandContact()`.

### 13.4 Fase 5–6 — passo e misure

```ts
const preBad = e.findNonFinite();
const warnBefore = e.instabilityWarnings().count;
if (!preBad) e.step();
const fBall = e.ballNonGravityForce();
this.graspDisturbance = gripThisTick ? { x: fBall.x − assist.x, y: fBall.y − assist.y, z: 0 } : ZERO;
if (gripThisTick && |fBall| > gripForceLimit) { e.setGrip(false); …; gripForceLimitHits++; }
```

- **Limite di forza della presa**: se la forza non gravitazionale sul pallone supera 400 N, la
  presa viene rilasciata e l'evento contato. Nella validazione non succede mai (picco 371 N).
- Con le braccia sull'IK generica, `armSolver.gripLoad` riceve la stessa forza (mani→pallone)
  per il feedforward del tick successivo.
- `status()` riporta anche `gaze` (`ok`/`limit`/`off`, dall'ultima volontà di sguardo) e i
  contatti tra segmenti dell'ultimo passo (`isSelfContact`: nessuno dei due corpi è `world` o
  `pallone`) con la compenetrazione massima.
- `graspDisturbance` = forza orizzontale misurata meno l'assistenza applicata = forza dovuta al
  vincolo e ai contatti. Il controllore la compensa al tick successivo.

`targetReachable()` (chiamato da `start()`) verifica che il target **massimo** estraibile
(6,40 m) richieda una velocità di rilascio ≤ 12 m/s. Altrimenti la simulazione non parte e va in
`halted` con `targetUnreachable`.

### 13.5 Integrità numerica

Dopo il passo: NaN/Inf prima o dopo, oppure un nuovo avviso di instabilità MuJoCo, producono
`DIVERGED` con un messaggio diagnostico. La macchina va in `error`, la simulazione si ferma e lo
stato rimane quello che ha prodotto l'errore: nessun reset nascosto.

### 13.6 Metriche di ciclo: `trackCycle`/`closeCycle`

Un **ciclo** va da un primo contatto al primo contatto successivo:

- al primo `handBall` con ciclo assente o in volo: chiude il ciclo precedente e ne apre uno
  nuovo, memorizzando il target appena estratto;
- in contatto: aggiorna l'ultimo tick di contatto (contatto **o** presa: la durata è misurata dai
  contatti e dal vincolo effettivi, non dal nome dello stato), tick di presa, picco di forza;
- quando la fase diventa libera: segna l'inizio del volo con velocità e quota di rilascio;
- in volo: apice, errore orizzontale massimo, tick con presa (deve essere 0), se le braccia sono
  arrivate a riposo, quota minima dei palmi, momento in cui le braccia erano pronte
  (`readyAt`);
- `closeCycle` produce `CycleMetrics`, tra cui `apexError = apex − target` (ogni ciclo è
  confrontato con il **suo** target) e `readyLead` (anticipo delle braccia pronte sull'impatto).

### 13.7 Registro delle transizioni

`logTransitions` è sottoscritto all'attore. A ogni snapshot calcola `regionStates` e, per ogni
regione cambiata, registra `{tick, time, region, from, to, event}`. Il nome dell'evento viene da
`this.lastEvent`, impostato da `send()` subito prima di `actor.send`: funziona perché XState
notifica i sottoscrittori in modo sincrono.

In pausa la configurazione XState è solo `paused` (le foglie di `running` sono nella history).
Per non registrare finte uscite da tutte le regioni, il registro conserva gli ultimi stati di
corsa, pallone e braccia e registra solo il cambio della regione `app`. `pausedPaths` permette
all'HUD di mostrare le fasi conservate (simbolo ◐). `pathsToValue` ricostruisce un valore
annidato da quei percorsi per riusare le funzioni di lettura.

### 13.8 Funzioni di modulo

- `createSimActor(config)`: converte i parametri in tick/metri, crea e avvia l'attore.
- `ballisticTimeTo` (vedi sopra).
- `feedforwardRatios(engine)`: legge `actuator_gainprm[0]` (kp) e `−actuator_biasprm[2]` (kv)
  dal modello compilato. Lo stride è calcolato, non assunto.

---

## 14. Tempo reale e passo fisso: `sim/fixedStep.ts`

La fisica deve avanzare a passo **fisso** (1 ms): con un passo variabile cambierebbero risultati
e stabilità. Il browser invece chiama `requestAnimationFrame` a intervalli irregolari.
`FixedStepAccumulator.advance(realDelta, step)` fa da tramite:

1. taglia `realDelta` a `[0, maxFrameDelta]` (0,1 s) e ignora valori non finiti;
2. lo moltiplica per `speed` (0,25 o 1) e lo somma all'accumulatore. **La velocità di
   riproduzione cambia il numero di passi per frame, non la loro durata**;
3. esegue passi finché c'è almeno un `dt` accumulato, al massimo `maxSubsteps` (100) e finché
   `withinBudget()` lo consente (tetto al tempo di calcolo, vedi `app/runtime.ts`);
4. se `step()` restituisce false (simulazione fermata), azzera l'accumulatore;
5. se dopo 100 passi resta ancora tempo, lo **scarta** (`droppedTime`): niente recuperi
   illimitati dopo un blocco del browser ("spirale della morte");
6. `eps = dt·1e-6` assorbe gli errori di arrotondamento della somma in virgola mobile.

---

## 15. Runtime del browser: `app/runtime.ts`

`AppRuntime` collega tutto nel browser.

- **Costruttore**: crea subito l'attore XState (stato `loading`), così la UI mostra lo stato di
  caricamento prima che il WASM sia pronto. Crea l'accumulatore e sottoscrive l'attore per
  pubblicare lo stato alla UI.
- **`init(host, loadSolver, xml)`**:
  1. carica il modulo WASM (`loadSolver` è iniettato: nei test e nel browser cambia solo il modo
     di trovare il `.wasm`);
  2. crea `Simulation` passando **lo stesso attore**. Se qualcosa fallisce invia
     `LOAD_FAILED` → stato `error` fatale con messaggio;
  3. crea `SceneView`. Un `WebGLUnavailableError` diventa un messaggio leggibile; la simulazione
     resta comunque utilizzabile;
  4. registra `visibilitychange` (tab nascosta → pausa);
  5. avvia **un solo** ciclo di frame.
- **`startFrameLoop`**: ciclo `requestAnimationFrame` creato una volta sola. `activeLoops` conta i
  cicli attivi; lo smoke test verifica che resti 1 dopo avvii e reset ripetuti. Avvia, Pausa e
  Reset cambiano solo lo stato della macchina, non creano né distruggono loop.
- **`onFrame(t)`**: calcola il delta, avanza la fisica solo se `running`, aggiorna gli anelli del
  target, disegna e calcola gli fps ogni secondo. Pubblica lo stato alla UI ogni 100 ms, o al frame
  successivo dopo un comando o un cambio di stato.
- **Tetto alla fisica.** In ogni frame la fisica può durare quanto il resto del frame precedente, e
  mai meno di 12 ms (`PHYSICS_BUDGET_MS`); il resto è scartato. Senza tetto, con un tick che costa
  quasi il tempo che simula, il frame dura `disegno / (1 − costo)`: con 0,89 ms per tick bastavano
  pochi millisecondi di disegno per scendere a 13 fps. Con il tetto rallenta la simulazione, non i frame.
  Se il solo disegno supera 100 ms il tetto non si applica.
- **Qualità adattiva** (`QualityGovernor`): se è il disegno a superare 22 ms per frame, toglie le
  ombre calcolate e poi riduce la risoluzione; l'HUD mostra «grafica ridotta». `adaptiveQuality = false` la spegne.
- **Impostazioni grafiche** (`setGraphics`): valida le modifiche con lo schema di `view/graphicsSettings.ts` e le
  passa a `SceneView.applyGraphics`, che ricostruisce solo ciò che è cambiato. Un limite sotto 60 fotogrammi
  dirada il solo disegno: il ciclo della fisica resta a 60 Hz. Se cambia l'antialiasing 4× la vista è ricreata.
- **HUD a 10 Hz.** L'attore XState emette uno snapshot a ogni evento, quindi a ogni
  tick (1000 al secondo). Prima ogni snapshot chiamava `publish`, che costava ≈ 0,7 ms e da solo
  occupava più tempo della fisica. Ora un semplice tick invalida solo la scena; comandi e cambi di
  stato chiamano `requestPublish`, che con il ciclo di frame attivo segna `hudDirty` e prima
  dell'avvio del ciclo (caricamento, errori) pubblica subito. Ogni pubblicazione ridisegna l'intero
  pannello Vue, quindi i numeri si aggiornano 10 volte al secondo; telemetria, transizioni e conteggi per stato restano registrati a ogni tick
  dalla simulazione.
- **`start`/`reset`** azzerano l'accumulatore. Senza, alla ripresa da una pausa lunga il primo
  frame proverebbe a recuperare tutto il tempo trascorso.
- **`publish`**: compone `RuntimeStatus` (stato della simulazione + fps, percentili della durata
  del tick, velocità, scheletro, modalità di stabilizzazione, tempo scartato). I percentili usano
  `telemetry.percentiles` e si ricalcolano al più ogni 0,5 s (`TICK_STATS_PERIOD_MS`): copiare e
  ordinare 4096 durate a ogni pubblicazione era la seconda voce del profilo. Si ricalcolano
  subito dopo un Reset e appena arrivano i primi campioni. Le ultime 10 transizioni mostrate
  vengono da `RingBuffer.lastN(10)`, senza copiare l'intero buffer.
- **`dispose`**: cancella il frame, rimuove il listener, libera vista e simulazione (che ferma
  l'attore e libera la memoria WASM).
- `FrameScheduler` è un'interfaccia iniettabile (default: `requestAnimationFrame`) per poter
  guidare i frame nei test.

---

## 16. Rendering: `view/sceneView.ts` e `view/textures.ts`

### 16.1 Configurazione

- Il canvas è creato dalla vista dentro il contenitore, con `role="img"` e `aria-label`.
  `new Engine(...)` è in un try/catch: se il contesto WebGL non si crea, rimuove il canvas e lancia
  `WebGLUnavailableError`, che l'interfaccia mostra come errore leggibile.
- Risoluzione: `setHardwareScalingLevel(1 / pixelRatio(...))`, con densità massima 1,5 e 2,5 milioni
  di pixel. Antialiasing 4× solo sotto densità 1,5. Questi e gli altri valori grafici di questa sezione sono i
  predefiniti di `graphicsSettings.ts`, modificabili dal pannello «Grafica».
- **`canvasTabIndex = -1`**: Babylon per default dà al canvas `tabindex=1`, un valore positivo che
  lo porterebbe *prima* di tutti i controlli nell'ordine di tabulazione (lo smoke test lo ha
  rilevato: il primo Tab finiva sul canvas invece che su «Avvia»). Con −1 il canvas non entra
  nell'ordine di tabulazione, come nella versione Three.js.
- **Assi**: `useRightHandedSystem = true` e un `TransformNode` radice (`mujoco`) con
  `rotation.x = −π/2`. Questa rotazione porta `(x, y, z)` MuJoCo in `(x, z, −y)` Babylon: Z
  diventa l'alto, ed è una rotazione propria (determinante +1), quindi la destrorsità resta la
  stessa. Tutte le mesh dei geom, i riferimenti e lo scheletro sono figli della radice: dentro la
  radice si lavora in coordinate MuJoCo senza conversioni. `toWorld()` serve solo per le cose che
  vivono fuori dalla radice: luci e camera.
- **Camera**: `ArcRotateCamera` con FOV 40°, inquadratura iniziale identica a quella della versione
  Three.js (posizione MuJoCo (9; −7,2; 3,9), punto osservato (0; 0; 3,15)), zoom con la rotella
  limitato a 1–40 m. `setCameraView(pos, target)` e `cameraView()` lavorano in coordinate MuJoCo
  (usate dallo smoke test per i primi piani).
- **Luci**: emisferica (cielo bianco, terra calda) + direzionale da (4; −3; 9) con ombre
  `ShadowGenerator` 1024², una lettura filtrata per pixel. Nessun riflesso speculare. I palloni nel
  deposito (a 50 m di quota) non proiettano ombra: allargherebbero la mappa a tutta quella distanza.

### 16.2 Mesh generate dal modello

`AthleteMesh` (`view/athleteMesh.ts`) scorre i geom di un atleta nel modello compilato, ne costruisce i
vertici da `geom_type` e `geom_size` e li unisce in **una sola mesh**. Ogni geom è un osso rigido: ogni
vertice segue un solo osso, senza pesi. Tutte le superfici stanno in un **atlante** 1024 × 512
(`packTiles`, con un bordo di 4 texel per riquadro). Un uomo costa così una draw call più una per le
ombre, invece di una per segmento e per passata. Un segmento nuovo nell'XML compare da solo, color
pelle finché non gli si associa una superficie in `surfaceOf`. I palloni sono mesh a parte.

Differenze di convenzione gestite:

- **Capsula**: in MuJoCo `size = [raggio, semilunghezza del cilindro]` lungo Z locale; in Babylon
  `CreateCapsule` vuole l'altezza **totale, calotte comprese** (`2·h + 2·r`) ed è lungo Y. Quindi
  `axisYtoZ()`: `rotation.x = +π/2` e bake dei vertici (Y → Z). Lo stesso per sfere (il polo va su
  Z, serve per le texture), cilindri, ellissoidi e anelli dei riferimenti.
- **Box**: MuJoCo usa semi-lati, Babylon lati interi (`2·s`); gli assi coincidono, nessuna rotazione.
- **Piano**: `CreateGround` 12×12 m (il piano MuJoCo è infinito), ruotato in XY.

Con lo scheletro attivo il corpo è semitrasparente con una passata di profondità preliminare, così non si
vedono le parti interne.

### 16.3 `render()`: copia delle pose

```ts
mesh.position.set(xpos[3g], xpos[3g+1], xpos[3g+2]);
quatFromMat(xmat.subarray(9g, 9g+9), mesh.rotationQuaternion);
```

(per i palloni). `geom_xmat` è la matrice di rotazione 3×3 per righe (convenzione `v' = R·v`). `quatFromMat` la
converte in quaternione con l'algoritmo standard (ramo sulla traccia o sull'elemento diagonale
maggiore, per stabilità numerica). I quaternioni di Babylon hanno la semantica matematica usuale,
quindi non serve alcuna trasposizione: la verifica è visiva (arti, testa e pallone orientati come
nel solver, vedi screenshot). La vista non ha fisica né interpolazione: mostra lo stato del solver
dopo l'ultimo tick del frame.

Inoltre:

- un anello schiacciato sul pavimento sotto il pallone (proiezione: si vede se il pallone deriva);
- con lo scheletro attivo: una sfera per ogni giunto in `xanchor` (salta il giunto libero del
  pallone) e un `LineSystem` fra l'origine di ogni corpo e quella del padre, aggiornato in place
  (`instance`). Entrambi hanno `renderingGroupId = 1`: Babylon disegna i gruppi in ordine e pulisce
  la profondità tra un gruppo e l'altro, quindi lo scheletro resta visibile sopra i corpi, che
  diventano semitrasparenti (`alpha = 0,35`).

### 16.4 Riferimenti visivi

`addReferences` disegna l'asse di palleggio tratteggiato (`CreateDashedLines`) e degli anelli
orizzontali (tori schiacciati, materiali emissivi non illuminati): target nominale (grigio),
estremi ±1 m della gaussiana, target del rilancio corrente (rosso) con tolleranza ±0,25 m (rosa),
sommità della testa eretta (viola). `addCourtLines` aggiunge le righe del campo sul parquet:
linea di fondo, laterali e d'attacco, solo decorative.

I marcatori a terra della squadra (ruolo, selezione, freccia, posto) sono quattro mesh con un'istanza
per uomo e colore per istanza: 4 draw call per qualunque numero di uomini.

Per ridurre le draw call gli oggetti statici sono uniti con `Mesh.MergeMeshes` dopo aver «cotto»
le trasformazioni nei vertici (`bakeCurrentTransformIntoVertices`):

- le quattro righe del campo sono una sola mesh (`linee_campo`), con matrice del mondo congelata;
- gli anelli sono due mesh: `anelli_fissi` (quattro anelli, matrice congelata) e `anelli_target`
  (i tre del rilancio corrente, costruiti attorno a quota 0). Colore e trasparenza sono per
  vertice (`VertexBuffer.ColorKind` RGBA, `hasVertexAlpha`) con un solo materiale piatto bianco:
  con l'illuminazione disattivata il colore finale è emissivo × colore del vertice, cioè il
  colore dell'anello. Stesso aspetto di prima, 2 draw call invece di 7.

`setTarget(z)`, chiamato a ogni frame, sposta la mesh `anelli_target` alla quota estratta.

### 16.5 Texture procedurali: `view/textures.ts`

Nessun file immagine: ogni texture è calcolata all'avvio da una **funzione di superficie**
`(lon, s, out) => void`, che per un punto della superficie scrive il colore RGB.

- `lon` ∈ (−π, π] è la longitudine attorno all'asse del geom, `s` ∈ [0, 1] la posizione lungo
  l'asse. Per le sfere `s` è la latitudine normalizzata.
- `bakeInto(image, width, tile, map, shader)` valuta la funzione su ogni texel di un riquadro dell'atlante;
  `bake(w, h, map, shader)` fa lo stesso per un'immagine intera. Niente normal map: costavano una
  lettura di texture e più calcoli per ogni pixel, pavimento compreso, per un effetto quasi invisibile.
- Il rumore (`noise3`, `fbm3`) è un *value noise* 3D con hash intero, **deterministico**: le
  texture sono identiche a ogni avvio.

**Dalle UV alla superficie, senza ipotesi sui builder.** Ogni builder di Babylon ha le sue
convenzioni UV (dove parte `u`, in che verso gira, dove sta `v = 0`). Invece di cablarle,
`detectSurfaceMap(positions, uvs)` le ricava dai vertici della mesh già orientata:

1. sui vertici della fascia centrale stima, per i due versi possibili, la fase `u0` come media
   circolare di `2π·u − verso·atan2(y, x)`, e tiene il verso con lo scarto minore;
2. il verso di `v` lungo l'asse viene dal segno della covarianza tra `v` e `z`;
3. registra l'intervallo effettivo di `v`.

Nella capsula di Babylon `v` è una lunghezza d'arco che esce da [0, 1] (per il tronco −0,52…0,94):
con le UV originali il 35 % della superficie avrebbe letto un bordo della texture. La vista quindi
riscrive `v` normalizzato sulla mesh prima di cuocere la texture.

**Dal frame del geom a quello del corpo.** Le funzioni del corpo umano ragionano in termini
anatomici: «davanti» (+x del corpo) e «distanza dal giunto». Ma MuJoCo, per un geom definito con
`fromto`, orienta l'asse z locale **da `to` verso `from`**. Lo si legge in `geom_quat` e lo
verifica `textures.test.ts`: il tronco (`fromto` verso l'alto) è ruotato di 180° attorno a x,
quindi la sua longitudine è specchiata e il suo +z punta in basso; braccia e gambe (`fromto` verso
il basso) hanno rotazione identica, quindi il loro +z punta verso il giunto. `inBodyFrame(shader,
geom_quat, geom_pos, alongFromJoint)` avvolge la funzione:

- se l'asse del geom è circa verticale, converte la longitudine nel frame del corpo ruotando il
  punto `(cos lon, sin lon, 0)` con le colonne della matrice del geom;
- per le capsule, se l'estremo +z guarda verso l'origine del corpo (`ez · (−geom_pos) > 0`),
  inverte `s`, così `s = 0` è sempre il giunto.

Così maniche, pantaloncini, calzettoni, polsini e numero di maglia finiscono al loro posto senza
eccezioni per nome. Le texture di sinistra e destra sono condivise (stessa forma, stesso frame):
il riquadro dell'atlante ha come chiave il nome senza suffisso e il quaternione.

**Il pallone.** `volleyballShader` riproduce il pallone classico a 18 pannelli. Si immagina un cubo
inscritto nella sfera: la faccia è l'asse con la componente maggiore in valore assoluto. Ogni
faccia è divisa in tre strisce parallele lungo un asse che ruota ciclicamente (faccia ±X divisa
lungo Y, ±Y lungo Z, ±Z lungo X), così strisce di facce adiacenti sono perpendicolari, come nel
pallone reale. Le cuciture sono i piani di separazione: bordi di faccia `|d_faccia| = |d_k|` e
bordi di striscia `d_split = ±d_faccia/3`. La distanza del punto dal piano dà la larghezza della
cucitura e il bordo appena più scuro del pannello. I punti trasversali sono periodici
lungo la cucitura. La pelle ha tre toni avorio alternati, grana fine e usura a bassa frequenza;
un pannello porta un marchio stampato. Siccome la texture segue la mesh, si vede la rotazione del
pallone calcolata dal solver.

**L'atleta.** Pelle, testa con capelli, attaccatura ondulata,
basette, sopracciglia, naso, bocca e orecchie (le funzioni sono simmetriche in `lon`,
quindi il verso della longitudine non conta), occhiali sportivi scuri per il geom `g_visiera`.
La maglia ha il colore di riferimento dell'uomo (`Kit.color`), con fasce, colletto e bordi dello stesso
colore scurito. Il numero (`Kit.number`) è bianco con contorno nero, davanti e dietro: ogni cifra è una
spezzata (`DIGITS`) e la distanza dal tratto decide bianco, contorno o maglia. Pantaloncini blu notte
con riga laterale, calzettoni con due righe, polsini e scarpe con banda blu e suola in para.

**Il parquet.** Doghe di acero larghe 10 cm e lunghe 0,5–1,5 m con giunti sfalsati per riga,
tono variabile per doga, venatura allungata e fughe scure. Tile di 2 × 2 m ripetuto su un quadrato di 80 m.

Costo: parquet 1024², pallone 512 × 256 e un atlante 1024 × 512 per uomo, calcolati una volta in
JavaScript.

### 16.6 Pulizia

`dispose()` scollega il `ResizeObserver` e i controlli della camera, chiama `scene.dispose()`
(mesh, materiali, texture, luci, ombre), poi `engine.dispose()` (contesto WebGL) e rimuove il
canvas. Il `ResizeObserver` chiama `engine.resize()` quando il contenitore cambia dimensione
(layout responsive).

---

## 17. Telemetria: `telemetry/telemetry.ts`

- **`RingBuffer<T>`**: array a capacità fissa. Oltre la capacità sovrascrive i più vecchi;
  `toArray()` restituisce gli elementi dal più vecchio al più recente. La memoria resta limitata
  per sessioni di qualunque durata.
- **`TelemetrySample`** (uno per tick): quota/velocità del pallone, errore orizzontale dall'asse,
  contatti, durata del contatto in corso, fase, stato, fase della corsa, stato del pallone, piedi
  al suolo, target, presa, assistenza, forza delle mani. Capacità 36 000 = ultimi 36 s a 1 kHz.
- **`CycleMetrics`**: un record per rilancio (§13.6). Capacità 512.
- **`TransitionRecord`** e contatori per stato: `stateTicks` (tick trascorsi in ogni foglia) e
  `stateEntries` (ingressi per regione:stato).
- `tickDurationsMs`: durata del calcolo di ogni tick (ultimi 4096), per i percentili p50/p95.
- `export(extra)`: JSON con metadati, percentili, cicli, contatori, transizioni e campioni.

---

## 18. Interfaccia Vue: `ui/`

### 18.1 `App.vue`

- `onMounted`: crea `AppRuntime` con callback `s => status.value = s`, lo espone in
  `window.__runtime` (sola lettura, per lo smoke test) e chiama `init`. Il WASM viene trovato
  con `locateFile: () => wasmUrl`: l'URL generato da Vite (`?url`) funziona sia in dev sia nella
  build. Il modello arriva come stringa (`?raw`).
- `shallowRef` per stato e runtime: Vue non rende reattivo in profondità l'oggetto `AppRuntime`.
  È fondamentale, perché un proxy reattivo attorno agli oggetti WASM e Babylon.js sarebbe costoso
  e potrebbe romperli.
- `onBeforeUnmount`: `dispose()`.
- Pulsanti: Avvia/Pausa/Riprendi (un solo pulsante, l'etichetta dipende dallo stato), Reset;
  radio per la velocità; checkbox per lo scheletro; esporta JSON (Blob + link temporaneo).
- HUD: `<dl>` con stato, fase della corsa, piedi, fase braccia, pallone, tempo all'impatto,
  target, quote, ultimo apice confrontato con il suo target, contatto, presa, assistenza, cicli,
  esito dello sguardo IK, contatti tra segmenti (numero e compenetrazione in mm),
  stabilizzazione. I fault compaiono in un `role="alert"`.
- Albero degli stati: `stateTree()` più due insiemi di **prefissi** dei percorsi attivi e
  conservati in pausa. Un nodo è attivo se un suo discendente è una foglia attiva. Ultime 8
  transizioni con etichette italiane.
- Caricamento (`role="status"`, `aria-live="polite"`) ed errori (`role="alert"`) in overlay sulla
  scena.

### 18.2 `StateTreeNode.vue`

Componente **ricorsivo** (si richiama per i figli). Marca il nodo attivo (●), conservato nella
history (◐) o inattivo (○). Per gli screen reader usa `aria-current` sulla foglia attiva e
testo nascosto. Gli stati paralleli hanno l'etichetta "∥ concorrenti".

### 18.3 `i18n/it.ts`

Tutti i testi in un oggetto con chiavi, italiano predefinito. Le mappe `states`, `phases`,
`ballPhases`, `locomotionPhases`, `nodes`, `faults` traducono i nomi tecnici di XState.

---

## 19. Cronologia di un palleggio

Valori tipici per un target di 5,40 m (dalla validazione). I tempi sono relativi al primo
contatto.

| t [s] | Fisica | Macchina (`juggle`) | Controllore |
|---|---|---|---|
| −0,70 | pallone in discesa, a 0,70 s dalla quota di presa | `rest → raising` (`catchSoon`) | interpola dalla posa di riposo alla ricezione in 0,45 s; la schiena si inclina, il collo si estende |
| −0,25 | | `raising → anticipate` (450 tick) | mani ferme in ricezione davanti alla fronte |
| −0,03 | pallone a ~8 m/s, poco sopra le mani | `anticipate` | discesa sincronizzata: le mani accelerano verso il basso fino a ~4,8 m/s |
| 0 | il solver rileva contatto mani-pallone | `free → handling.contact` | `makePlan`: estrae il **nuovo target**, frenata su 10 cm |
| 0 | | | `Simulation` accende la presa (contatto reale) e l'assistenza orizzontale |
| ~0,04 | pallone fermo nel punto più basso | `contact → push` (`vz ≥ 0`) | spinta ricalcolata da `zLow`: ~200 m/s² su 16 cm |
| ~0,08 | velocità del pallone ≈ quella necessaria | `push → release` (`releaseReady`) | `grip = false`, assistenza 0, mani frenano |
| ~0,08 | pallone libero, più veloce delle mani | `release → free{ball.rising, arms.lowering}` | ritrazione: mani 12 cm sotto la presa, poi verso i fianchi |
| ~0,09 | superfici separate > 5 mm | | contatto mani-pallone ripristinato |
| ~0,53 | | `lowering → rest` | braccia lungo i fianchi, oscillazione con la corsa, schiena eretta |
| ~0,90 | apice ~5,40 m | `ball: rising → falling` | |
| ~1,0 | | `rest → raising` | … e il ciclo si ripete (periodo ~1,75 s) |

In parallelo, indipendentemente, la sottomacchina `locomotion` ruota ogni 0,37 s fra appoggio
sinistro, volo, appoggio destro, volo.

---

## 20. Test e validazione

| Comando | Cosa esegue |
|---|---|
| `npm run typecheck` | `vue-tsc --noEmit` (TypeScript + template Vue) |
| `npm test` | Vitest su `tests/` (67 test), in Node |
| `npm run validate` | `scripts/validate.test.ts`: 5 s di riscaldamento + 60 s misurati, scrive `validation/results.json` |
| `npm run build && npm run smoke` | `scripts/smoke.mjs`: build di produzione in Chromium headless (Playwright, GPU software SwiftShader) |

I test usano **il vero WASM di MuJoCo** in Node (`tests/helpers.ts` carica il modulo una sola
volta e legge l'XML dal disco). Non ci sono mock del solver.

- `kinematics.test.ts`: IK ↔ FK, mano verticale, bersagli fuori portata, corsa (appoggi alternati
  con volo), velocità di rilascio.
- `controller.test.ts`: distribuzione e riproducibilità dei target, `toBodyFrame`, apertura dei
  gomiti ridotta solo quanto serve, tempo balistico, fasi del passo.
- `machine.test.ts`: la macchina pilotata con osservazioni sintetiche (nessun solver): sequenze
  di corsa e di palleggio, interruzione della discesa, precedenza del contatto, history in pausa,
  timeout in tick, errori, START ripetuti, albero degli stati.
- `solver.test.ts`: modello compilato coerente con la configurazione, inerzie e limiti validi,
  volo balistico puro, rilevamento di NaN, palleggio completo nei limiti, pausa e reset
  deterministici, anomalie leggibili, divergenza → errore.
- `telemetry.test.ts`: ring buffer, percentili, accumulatore a passo fisso.
- `performance.test.ts` (solver reale): viste in cache che leggono e scrivono la stessa memoria del
  solver e si ricreano dopo la crescita dell'heap; avvisi di instabilità rilevati anche con il
  conteggio in cache; `lastN`; un frame con 50 tick pubblica lo stato dell'HUD una sola volta.
- `bodyIK.test.ts` (solver reale): coppie sorvegliate, raggiungimento, stato del solver non
  modificato, anello chiuso con i soli attuatori, bersaglio fuori portata, compenetrazione
  impedita (palmo verso la coscia, due palmi nello stesso punto), velocità con differenze finite,
  accelerazione integrata una volta per tick, sguardo e sua velocità angolare, limite dichiarato,
  carichi −Jᵀ·f, braccia come volontà, stato IK nella simulazione completa.
- `textures.test.ts`: mappa UV ricavata dalle primitive reali di Babylon (longitudine esatta,
  verso dell'asse, `v` della capsula fuori da [0, 1]); frame del geom → frame del corpo con il
  `geom_quat` reale di MuJoCo (tronco ruotato di 180°, arti con `s = 0` al giunto); numero e
  manica al posto giusto; pallone con esattamente 18 pannelli separati da cuciture (conteggio
  delle componenti connesse) e cuciture incassate rispetto ai pannelli.

La validazione lunga controlla 22 criteri (rilanci consecutivi, apice rispetto al target del
ciclo, errore orizzontale, durata del contatto, forze, limiti articolari, nessuna forza in volo,
balisticità, corsa, braccia a riposo, postura all'impatto, transizioni, compenetrazione tra
segmenti < 3 cm). Esiti in
[VALIDATION.md](VALIDATION.md).

---

## 21. Indicazioni per la review

Punti in cui il codice fa scelte non ovvie o in cui un revisore può trovare margini di
miglioramento. Nessuno è un difetto noto: la validazione passa.

**Accoppiamenti e stato nascosto**

- `JuggleController.compute` ha effetti collaterali e può essere chiamato due volte per tick.
  Il flag `recompute` protegge le stime a differenze finite e l'integrazione del piano. I campi
  `prevPhase`, `lastPose`, `fromPose`, `lastLean` invece si aggiornano in entrambe le chiamate,
  ed è voluto: la seconda chiamata vede il cambio di fase e parte dalla posa della prima. È il
  punto più delicato da modificare.
- `PhysicsEngine.setGrip` modifica l'`MjModel` (`geom_conaffinity`, `eq_data`) a runtime. È
  ripristinato in `reset()` e dopo la separazione, ma è stato che non compare in `MjData`.
- L'attore XState è condiviso fra `AppRuntime` e `Simulation`: entrambi lo sottoscrivono. Il
  registro delle transizioni si basa sulla notifica sincrona di XState v5 (`lastEvent`).

**Scelte di modellazione**

- La sottomacchina `locomotion` segue il **riferimento** della corsa (catena aperta sul tempo),
  non i contatti misurati. I piedi misurati sono a parte. Con un corpo non vincolato andrebbe
  invertito il rapporto.
- L'assistenza orizzontale compensa il disturbo misurato al passo precedente: c'è un ritardo di
  un tick, trascurabile a 1 kHz.
- `timeToCatch` è puramente balistico (solo gravità): corretto qui perché il volo è balistico per
  costruzione.

**Cinematica inversa generica (§11)**

- È cinematica differenziale con minimi quadrati smorzati, non un ottimizzatore vincolato: con
  richieste in conflitto dà un compromesso pesato e può fermarsi in un minimo locale. Il ramo
  dipende dalla postura preferita e dalla partenza a caldo.
- Le distanze minime sono righe di peso 10⁴ più una proiezione finale, non disuguaglianze vere:
  una coppia entra nel calcolo solo sotto `clearance`.
- `warm` e gli integratori sono stato interno per giunto e per nodo: due chiamanti che usano gli
  stessi giunti nello stesso tick si influenzano (succede con braccia e polsi in
  `BodyIKArmSolver`, ed è voluto).
- Costanti nel modulo: margine ai limiti 0,02 rad, passo 0,15 rad o m per iterazione, λ² = 10⁻⁵,
  |q̇| ≤ 25 rad/s, 10 o 60 iterazioni.
- La modalità `armSolver = 'generic'` non supera la validazione (§11.5): è lasciata come punto
  di partenza e non è usata per default.

**Costanti nel codice** (non in `SimulationConfig`): `aSync = 250` m/s² e la soglia di
ripristino del contatto (5 mm / 10 tick) in controller e simulation; il margine `0,35 m` di
`missHeight` in `createSimActor`; i clamp dei riferimenti (`−0,45`, `±0,38`, `[−1,55, 1,15]`);
`SWIVEL_ROT_LIMIT`/`SWIVEL_ABD_MIN`; il passo `h` delle differenze finite (4 ms e 5 ms).

**Piccole incoerenze**

- `AppRuntime.publish(_force)` non usa il parametro. (I due calcoli dei percentili ora coincidono:
  `publish` usa `telemetry.percentiles`.)
- L'export JSON contiene solo gli ultimi 36 s di campioni per tick (capacità del ring buffer),
  mentre cicli e transizioni coprono più tempo.

**Prestazioni**

- A ogni tick `observeContacts` crea oggetti JS per ogni contatto (campioni con nomi dei corpi)
  e `findNonFinite` scorre `qpos/qvel/qacc` due volte. Con questo modello (p95 ≈ 0,1 ms) non è
  un problema; con modelli più grandi andrebbe rivisto.
- `controller.compute` ricostruisce mappe e oggetti a ogni chiamata (`targets`, `mapPose`). È
  codice leggibile più che ottimizzato.

---

## 22. Glossario

| Termine | Significato |
|---|---|
| **MJCF** | Formato XML dei modelli MuJoCo. |
| **DOF** | Grado di libertà (degree of freedom). |
| **qpos / qvel / qacc** | Posizioni, velocità, accelerazioni nelle coordinate dei giunti. |
| **ctrl** | Comando di un attuatore; qui l'angolo (o la quota) desiderato. |
| **PD** | Controllore proporzionale-derivativo: forza = kp·errore + kv·errore di velocità. |
| **Feedforward** | Parte del comando calcolata in anticipo dalla traiettoria desiderata (qui la velocità), non dall'errore. |
| **IK / FK** | Cinematica inversa (dalla posizione della mano agli angoli) / diretta (dagli angoli alla posizione). |
| **Swivel** | Rotazione del gomito attorno alla retta spalla-polso. |
| **Volontà (intent)** | Richiesta su un nodo del corpo (posizione, velocità, accelerazione, asse) risolta da `BodyIK`. |
| **Jacobiano** | Matrice che lega le velocità dei giunti alla velocità di un punto (o alla velocità angolare di un corpo): v = J·q̇. |
| **Minimi quadrati smorzati (DLS)** | Soluzione di J·Δq ≈ e che aggiunge un piccolo termine λ² per restare stabile vicino alle singolarità. |
| **Spazio nullo** | Movimenti dei giunti che non cambiano il compito (ridondanza): lì si insegue la postura preferita. |
| **Classe `segmento`** | Default MJCF che fa collidere fra loro i segmenti del corpo. |
| **Tick** | Un passo di fisica (1 ms). |
| **Frame** | Un ciclo di disegno del browser. |
| **Statechart** | Macchina a stati con gerarchia, parallelismo e history. |
| **Guard** | Condizione booleana che abilita una transizione. |
| **History profonda** | Pseudo-stato che ripristina l'ultima configurazione completa di foglie. |
| **Presa temporanea** | Vincolo di lunghezza del tendine palmo-pallone-palmo, attivo solo nel contatto. |
| **Asse di palleggio** | Verticale del punto ideale di ricezione, davanti alla fronte: dal KDP-65 segue posizione e yaw del corpo. |
| **Punto ideale di ricezione** | Offset fisso nel riferimento del corpo (0,03 m avanti alla testa eretta) portato nel mondo con la posa corrente. |
| **Yaw** | Rotazione del corpo attorno alla verticale Z [rad], da +X verso +Y. |
| **Deriva** | Velocità orizzontale casuale aggiunta a ogni rilancio durante la presa. |
| **Respawn** | Comparsa di una nuova palla dopo la perdita (corpo `pallone`, generazione nuova); la palla persa passa al deposito e resta nel mondo. |
| **Deposito dei palloni a terra** | 8 corpi liberi predefiniti (`pallone_a_terra_N`) che continuano il moto delle palle perse; inattivi, sono parcheggiati a 50 m con gravità compensata. |
| **Pallone libero** | Pallone non più in gioco: contatti con i parametri della classe `pallone_rimbalzo` (rimbalzo elastico, attrito, rotolamento). |
| **Apice** | Quota massima raggiunta dal centro del pallone in un volo. |

---

## 23. Locomozione, inseguimento e recupero (KDP-65)

Questo capitolo riassume, file per file, cosa cambia rispetto ai capitoli precedenti. API, parametri,
ciclo di vita e misure sono in [LOCOMOZIONE.md](LOCOMOZIONE.md).

### 23.1 Nuovi moduli

- **`locomotion/planarMotion.ts`** (TypeScript puro, nessuna dipendenza): contratti `BodyId`,
  `PlanarPose`, `PlanarTwist`, `PlanarAccel`, `MotionLimits`, `Heading`, `MotionIntent`,
  `MotionPolicy`. `BodyMotionController` è lo stato e l'integratore di **un** corpo: `update(tick,
  posaMisurata, intenzione, limiti, dt)` integra il riferimento una sola volta per tick (stesso
  tick = risultato in cache), con velocità e accelerazioni limitate e rotazione lungo il percorso
  breve. `BodyMotionSystem` raccoglie più corpi per identità (nessun singleton). `applyPolicy`
  applica i permessi della postura (traslare, ruotare).
- **`locomotion/mujocoRoot.ts`**: `MujocoPlanarRoot` legge la posa del root (`qpos` di
  `root_x/y/yaw`) e scrive `a_root_x/y/yaw` con feedforward di velocità (kv/kp) e d'inerzia
  (diagonale della matrice d'inerzia CSR `M` del solver diviso kp).
- **`controller/intercept.ts`**: `descendingRootTime` (radice futura discendente della quota di
  ricezione) e `planIntercept`, funzione pura che restituisce stato (`tracking`, `unreachable`,
  `noPrediction`), punto previsto, bersaglio del bacino e intenzione `goTo`.

### 23.2 Moduli modificati

- **`athlete.xml`**: giunti `root_x`, `root_y` (slide ±5,5 m) e `root_yaw` (hinge illimitato) con i
  rispettivi attuatori PD; finecorsa dell'adduzione di spalla rigido (`solreflimit 0,004`). 32
  giunti, 37 DOF, 31 attuatori.
- **`gait.ts`**: `gaitAt(t, cfg, motion?)` accetta il moto del bacino nel suo riferimento. I piedi
  in appoggio arretrano alla velocità del corpo e ruotano con lo yaw (rotazione d'anca); le gambe
  sono risolte da `legIK` (IK 3D: flessione, abduzione, ginocchio). Senza moto il passo è identico
  a prima. `LegTargets` ha in più `abd`, `rot` e `inv`, che il controllore comanda con feedforward.
- **`targets.ts`**: `DriftSampler`, deriva orizzontale per rilancio (gaussiana per asse, modulo
  troncato, seme proprio).
- **`controller.ts`**:
  - l'asse (`axis`) è ricalcolato a ogni tick da `ControllerInput.bodyPose` e `idealOffset`;
  - palmi, ritrazione e verticale della mano usano l'asse laterale del corpo (`lateral`);
  - `makePlan` estrae la deriva (o quella forzata dallo scenario) e la somma al riferimento
    orizzontale `vxr/vyr`, che parte dalla velocità dei palmi prima dell'urto (`vxc/vyc`,
    costante 30 ms);
  - le mani hanno il feedforward della velocità orizzontale (`palmVxy`);
  - la nuova fase `recover` usa il profilo continuo di `lowering`; se le braccia erano già basse
    (`rest`/`lowering`) la `retractPose` coincide con la posa d'ingresso, quindi niente ritrazione
    alla quota di presa e nessuna risalita verso il pallone perso;
  - `abandonBall()` pulisce il piano e la sincronizzazione del ciclo perso.
- **`simMachine.ts`**: regione `juggle.recovery` (`dropping` → `grounded` → `respawn`), evento
  `BALL_RESPAWNED`, motivi di perdita `missed`/`floor`/`contactTimeout`, contatori `losses` e
  `respawns`. `halted` resta solo per `targetUnreachable`; la divergenza porta sempre a `error`.
- **`simulation.ts`**, ordine del tick:
  1. osservazione, con la posa misurata del root;
  2. calcolo preliminare del controllore, con il moto del tick precedente per il passo;
  3. `TICK` alla macchina;
  4. ciclo di vita: alla perdita `onBallLost` (che rende il pallone libero, `setBallLoose(true)`),
     al passaggio in `respawn` `respawnBall`, che prima passa la palla persa al deposito
     (`retireBall`, evento `retired`) e poi invia `BALL_RESPAWNED`;
  5. eventuale ricalcolo del controllore;
  6. **locomozione**: postura → politica, intenzione (`planIntercept` in automatico, comando in
     manuale), `motion.update` una volta per tick, comandi del root uniti all'attuazione;
  7. presa, assistenza, resistenza dell'aria dei palloni a terra (`applyGroundBallDrag`), passo
     del solver, metriche.

  Nuove metriche di ciclo: `drift`, `effectiveDrift`, `releaseVelocityXY`, `bodyTravel`, `lost` e
  `generation`; `horizontalError` è ora la distanza dal punto ideale al contatto. Nuovi campioni:
  posa del corpo, postura, esito dell'inseguimento, generazione. Eventi `telemetry.ballEvents`.
- **`physics/engine.ts`**: `respawnBall(p)` e `retireBall(generation)`, le uniche scritture dirette
  dello stato fuori dal reset, documentate. `retireBall` copia posizione, orientamento e velocità
  della palla persa in un corpo del deposito (`groundSlots`), azzera la sua compensazione di gravità
  e lo registra come attivo (con il deposito pieno ricicla il più vecchio). `setBallLoose(on)` scambia
  i parametri di contatto del geom `g_pallone` (priority, condim, attrito, solref, solimp) tra quelli
  del palleggio e quelli della classe `pallone_rimbalzo`, letti dal modello. `groundBalls()`,
  `isGroundBallActive()`, `isGroundBallBody()` servono a simulazione, IK, scena e test.
- **`model/athlete.xml`**: classe `pallone_rimbalzo` (contatto elastico tarato), coppia esplicita
  `g_pallone`–`pavimento` con gli stessi parametri, deposito `pallone_a_terra_1…8` e `<statistic>`
  fissata ai valori del solo atleta con il pallone (vedi LOCOMOZIONE.md §10).
- **`ik/bodyIK.ts`, `ik/bodyIntents.ts`**: il gruppo `bacino` comprende tutto il root (escluso dai
  giunti liberi di default); gli assi «mano verticale» dell'IK generica ruotano con lo yaw. Le coppie
  sorvegliate escludono anche i palloni a terra.
- **`view/sceneView.ts`**: guide sul nodo `guide_ricezione`, che segue il punto ideale; marcatori
  del punto previsto e del bersaglio; freccia dell'orientamento; camera che segue l'atleta
  (`setMotion`). I palloni a terra usano la texture del pallone e sono visibili solo se il corpo del
  deposito è attivo; il pavimento disegnato è di 80 m.
- **`app/runtime.ts`, `ui/App.vue`, `i18n/it.ts`**: modalità automatica/manuale, intenzione
  manuale, scenario «palla irraggiungibile», HUD di locomozione e ciclo di vita (con «Palloni persi
  in campo»), testi italiani.

### 23.3 Dove guardare in review

- Separazione framework/caso di studio: `planarMotion.ts` non importa nulla del progetto;
  `intercept.ts` usa solo i suoi contratti.
- Un solo `motion.update` per tick: lo garantisce la cache su `tick` nel controllore del moto, ed è
  verificato nei test.
- Nessuna forza in volo né a palla persa: `flightAssistViolations` e `lostBallForceViolations`
  sono verificati a ogni tick nella validazione.
- Respawn: `Simulation.respawnBall`, `PhysicsEngine.retireBall` e `PhysicsEngine.respawnBall`,
  chiamati solo nello stato `recovery.respawn`.

---

## 24. Squadra e passaggi (KDP-67/68)

Regole, parametri, verifiche e limiti sono in [SQUADRA.md](SQUADRA.md). Qui la mappa per la review,
file per file.

**`model/team.ts` — `buildTeamXml(baseXml, ids)`.** Genera il modello di squadra dal testo di
`athlete.xml`: estrae il blocco `<body name="bacino">` (con annidamento, ignorando i commenti) e lo
replica con il prefisso `u{k}_` sugli attributi `name` (l'uomo 1 non ha prefisso); replica per uomo
esclusioni di contatto, coppia mano-mano, tendine `t_presa` (solo i siti dei palmi prendono il
prefisso, `centro_pallone` è condiviso), vincolo `presa` e attuatori. Allarga le guide del root a
±40 m, ingrandisce pavimento e memoria. Con `[1]` restituisce il testo originale: la modalità singola
compila lo stesso identico modello.

**`physics/engine.ts`.** Il costruttore riceve i prefissi degli atleti e per ciascuno risolve mani,
vincolo di presa, sommità della testa e sottoalbero dei corpi (`athletes`, `bodyAthlete`).
`observeContacts` conta i contatti mani-pallone per atleta (`handBallBy`). `setGrip(on, who)` attiva
la presa del solo atleta `who` e la **rifiuta** se un altro la tiene già (`gripHolder`). `reset` accetta
le posizioni dei giunti da applicare prima del calcolo delle pose (formazione). `adoptState(old)` copia
per nome lo stato del vecchio modello nel nuovo (cambio di N).

**`ik/bodyIK.ts` — `new BodyIK(engine, prefix)`.** Giunti, attuatori e nodi dell'atleta servito sono
esposti senza prefisso (le volontà del palleggio restano `palmo_sx`, `testa`, …); le coppie di segmenti
sorvegliate sono solo quelle del suo corpo. Gli altri atleti non entrano nell'IK: i contatti fra uomini
sono del solver fisico.

**`machine/simMachine.ts`.** Stessa macchina, due osservazioni facoltative nel `TICK`: `standDown`
(non sei il ricevitore: niente risalita delle braccia, e da `raising`/`anticipate` si torna a
`lowering`) e `ballHeld` (la palla bassa è in mano a un altro: non è una perdita). Assenti nella
modalità singola, quindi i guard si comportano come prima.

**`controller/controller.ts`.** `throwTarget`: con un destinatario il riferimento orizzontale del
rilancio converge sul suo punto di ricezione invece che sul punto ideale proprio. In `makePlan`, se la
velocità orizzontale necessaria supera `team.maxPassSpeed` la quota del rilancio viene alzata (ricerca
per bisezione del tempo di volo) fino a `team.maxPassApex`, poi la velocità è limitata.

**`sim/player.ts` — `Player`.** Tutto lo stato di un uomo: attore XState con il proprio registro delle
transizioni, `JuggleController` (costruito una volta, con risolutori di braccia e sguardo indiretti così
che IK e modello possano essere ricostruiti sotto di lui), `BodyIK`, `MujocoPlanarRoot` con i nomi
prefissati, `BodyMotionController`, intenzione manuale, piano d'inseguimento, postura, piedi. `bind`
lo collega a un modello compilato; `actuate` scrive i comandi sugli attuatori di quell'uomo.

**`sim/simulation.ts` — `Simulation`.** Coordinatore: possiede il solver, il pallone, la telemetria,
l'RNG dei destinatari e i ruoli. In `tick`:

1. contatti e stato del pallone una volta per tutti; ruoli dal tick precedente: chi gestisce la palla
   (`handlerIndex`) e il ricevitore (`updateInterceptor`: punto di ricaduta balistico, più vicino,
   spareggio per identità, isteresi, blocco quando ha le braccia su);
2. contatto «valido» solo per chi gestisce la palla o, con la palla libera, per il ricevitore;
3. per ogni uomo: controllore (decisione di rilascio) e `TICK` alla sua macchina con le osservazioni
   proprie (`handBall`, `grip`) e di squadra (`ballHeld`, `standDown`);
4. perdita (una per generazione) e nuova palla (quando nessuno è più in `dropping`/`grounded`);
5. al primo contatto di un ciclo: estrazione del destinatario e `throwTarget` al controllore del
   lanciatore; ricalcolo dei controllori che hanno cambiato fase;
6. locomozione per uomo: inseguimento per il ricevitore, `goTo` verso il posto (orientamento al centro)
   per gli altri, comandi manuali per l'uomo selezionato in manuale;
7. presa esclusiva, assistenza del solo uomo in presa, `mj_step`, carichi delle mani, limite di forza;
8. metriche del ciclo «contatto → volo → contatto successivo» di chiunque (lanciatore, destinatario,
   ricevitore effettivo) e telemetria.

`setPlayerCount` ricompila il modello, trasferisce lo stato (`adoptState`), crea o ferma gli uomini e
ricollega gli altri; prima dell'avvio colloca tutti in formazione. Le proprietà della modalità singola
(`controller`, `root`, `axis`, `status()`…) si riferiscono all'uomo selezionato.

**`view/sceneView.ts`, `app/runtime.ts`, `ui/App.vue`.** La scena ricostruisce le mesh con
`setEngine` quando cambia il modello (il runtime lo controlla a ogni frame), costruisce per ogni uomo la divisa con il suo colore e numero, e
disegna ruoli e posti con `setTeam`. Il runtime espone `setPlayerCount` e `selectPlayer`; l'interfaccia
aggiunge il pannello Squadra e la tabella dei ruoli.

Punti da guardare in review: l'ordine delle operazioni nel `tick` (con N = 1 è quello di prima, la
validazione lo conferma bit per bit), la regola di sblocco del ricevitore, `adoptState` (cosa viene
copiato e cosa no) e il comportamento quando si toglie chi ha la palla.
