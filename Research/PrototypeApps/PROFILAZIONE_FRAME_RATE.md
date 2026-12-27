# Profilazione del frame rate dei due prototipi

Prima misura: 14 dicembre 2026, su `ThreeJS_MuJoCo_XState` e `BabylonJS_MuJoCo_XState` al commit
`1a3d0a0`, senza modificare il codice. Aggiornamento del 15 dicembre 2026: le correzioni del
**livello 0, punti 1–3** sono applicate in entrambe le versioni. Le misure prima/dopo sono nella
sezione [Dopo le correzioni](#dopo-le-correzioni-15-dicembre-2026). Il resto del documento descrive
la misura iniziale.

## Configurazioni grafiche a confronto, versione Babylon (27 dicembre 2026)

Tutti i parametri grafici si cambiano dal pannello «Grafica». Misura con 6 uomini in corsa, canvas 1200×839,
rendering software (2 core, nessuna GPU), 8 s per caso, riduzione automatica spenta: vale solo come confronto.

| Configurazione | fps | Draw call | Triangoli |
|---|---:|---:|---:|
| Versione precedente | 2,1 | 26 | — |
| Predefinita | 2,4 | 26 | 128 000 |
| Minima | 14,4 | 15 | 40 000 |
| Leggera | 11,7 | 25 | 74 000 |
| Alta | 1,6 | 26 | 212 000 |
| Massima | 0,6 | 30 | 593 000 |

## Calo a 13 fps, versione Babylon (27 dicembre 2026)

**Causa: fisica e disegno insieme superavano il tempo di un fotogramma, e da lì il ritardo si autoalimentava.**
Un tick simula 1 ms. Se ne costa `c`, un fotogramma dura `disegno / (1 − c)`, finché non raggiunge il limite di
100 tick. Con 6 uomini `c` valeva 0,72 in Chromium su questa macchina: a 60 Hz sono 11,9 ms di fisica, più circa
4,8 ms di JavaScript per disegno e HUD, cioè tutti i 16,7 ms disponibili. Appena oltre, il frame rate crolla.

| Intervento | Prima | Ora |
|---|---|---|
| Un uomo = una mesh con ossa rigide e un atlante; marcatori a terra come istanze | 269 draw call con 6 uomini, 51 con uno | **26** e **13** |
| Tick con 1 / 4 / 6 uomini in Chromium (senza disegno) | 0,22 / 0,49 / 0,72 ms | **0,19 / 0,38 / 0,53 ms** |
| JavaScript per disegnare, 6 uomini | 3,1 ms | **1,3 ms** |
| `scene.isReady()` a ogni fotogramma (introdotto con la modifica precedente) | 0,8 ms | solo quando la scena si ferma |
| HUD | a ogni fotogramma | 10 volte al secondo |
| Normal map, riflessi speculari, filtro ombre 3×3 | attivi | tolti; ombra con una lettura per pixel |
| Mappa delle ombre | 17 × 43 m, per i palloni nel deposito a 50 m di quota | solo uomini e palloni in campo |
| Tempo di fisica per fotogramma | fino a 100 tick | tetto: 12 ms, o quanto il resto del fotogramma |
| Se il disegno supera 22 ms per fotogramma | niente | via le ombre calcolate, poi risoluzione al 70 % |

Le ottimizzazioni del tick non cambiano la simulazione: traiettorie e telemetria di 25 s con 1, 3 e 6 uomini
sono identiche bit per bit. Il tetto rallenta la simulazione, non i fotogrammi, quando la CPU non basta.

**Misure con rendering software** (`npm run gpu-load`, 2 core, nessuna GPU; `validation/gpu-load-*.json`), a
qualità piena. Valgono solo come confronto:

| In corsa | fps prima | fps ora | Tempo simulato / reale prima | ora |
|---|---:|---:|---:|---:|
| Densità 1, 1 uomo | 3,8 | 4,5 | 0,38 | 0,30 |
| Densità 1, 4 uomini | 2,0 | 2,7 | 0,20 | 0,18 |
| Densità 1, 6 uomini | 1,4 | 2,3 | 0,14 | 0,13 |
| Densità 2, 1 uomo | 3,8 | 5,8 | 0,38 | 0,32 |
| Densità 2, 4 uomini | 2,1 | 4,8 | 0,21 | 0,20 |
| Densità 2, 6 uomini | 1,4 | 4,9 | 0,14 | 0,14 |

Qui i pixel li calcola la CPU, che li contende alla fisica: per questo il guadagno è limitato e il tempo
simulato non migliora. **Su una GPU reale non è stato misurato.**

## Occupazione della GPU, prima serie di misure, versione Babylon (27 dicembre 2026)

**Cause trovate e misure applicate** (`src/view/renderPolicy.ts`, `src/view/sceneView.ts`, `src/app/runtime.ts`).
Simulazione e fisica non cambiano.

| Causa | Prima | Ora |
|---|---|---|
| Scena ridisegnata anche da ferma (pronta o in pausa) | ogni frame, stesso carico della corsa | nessun disegno finché non si muove la camera o cambia qualcosa |
| Schermi oltre 60 Hz | un disegno per ogni aggiornamento dello schermo | cadenza regolare, mai sotto 60: 120→60, 144→72, 240→60 |
| Schermi ad alta densità | fino a 2 pixel per pixel CSS, con antialiasing 4× | massimo 1,5 e 3,2 milioni di pixel in totale |
| Ombre sul pavimento | filtro 5×5 | filtro 3×3, bordo appena più netto |

**Misure** (`npm run gpu-load`, Chromium con SwiftShader, finestra 1600×900; i file `validation/gpu-load-*.json` contengono ora la serie qui sopra).
Il tempo del processo GPU qui è CPU: vale come confronto, **non è una misura su GPU reale**.

| Scena | Processo GPU, s/s prima | dopo | Fotogrammi/s prima | dopo |
|---|---:|---:|---:|---:|
| Ferma, 1 uomo | 1,93 | **0** | 2,7 | 0 |
| Ferma, 4 uomini | 1,93 | **0** | 1,0 | 0 |
| In corsa, densità 2, 1 uomo | 1,91 | 1,71 | 1,6 | 4,2 |
| In corsa, densità 2, 4 uomini | 1,86 | 1,75 | 0,7 | 2,0 |

In corsa SwiftShader usa comunque tutta la CPU disponibile: il guadagno si legge nei fotogrammi. A densità 2 il
canvas passa da 4,03 a 2,26 megapixel (−44 %). Il limite di frequenza è verificato solo con test automatici,
perché questo ambiente non ha uno schermo oltre 60 Hz.

**Cosa resta:** in un fotogramma il pavimento pesa circa il 30 % e le ombre circa il 15 % (misura in SwiftShader).
Se la GPU reale resta troppo occupata, i passi successivi sono spegnere le ombre o la normal map del parquet.

## Dopo le correzioni (15 dicembre 2026)

**Cosa è cambiato** (identico nelle due versioni; fisica, controllo, IK e macchina a stati invariati):

- **HUD una volta per frame** (`src/app/runtime.ts`). La sottoscrizione all'attore segna solo
  l'HUD come da aggiornare; `onFrame` lo pubblica al più una volta per frame. I percentili p50/p95
  del tick si ricalcolano al più ogni 0,5 s. Le ultime 10 transizioni si leggono con
  `RingBuffer.lastN(10)`, senza copiare l'intero buffer (`src/telemetry/telemetry.ts`).
- **Viste MuJoCo in cache** (`src/physics/views.ts`, usate da `engine.ts` e `ik/bodyIK.ts`). Le
  viste su `qpos`, `qvel`, `xpos`, `ctrl`… si creano una volta e si ricreano solo se l'heap WASM
  cresce e le stacca. Solo per i campi a dimensione fissa; `efc_*` e `contact` restano letti
  direttamente.
- **Riferimenti statici uniti** (`src/view/sceneView.ts`). Anelli del target, assi e righe del
  campo sono uniti in poche mesh con matrici congelate. Draw call per frame: Three.js 60 → 50,
  Babylon 56 → 48. Aspetto invariato (screenshot dello smoke test aggiornati).
- **Test nuovi** (`tests/performance.test.ts`): `lastN`, coerenza delle viste in cache con le
  letture dirette, HUD pubblicato al più una volta per frame.

**Risultati della simulazione identici.** `npm run validate` (60 s simulati) dà gli stessi valori
di prima in entrambe le versioni, criterio per criterio: 22/22 superati, stessi rilanci, apici,
contatti e forze. In `validation/results.json` cambiano solo data e durata del tick.

**Misure prima/dopo** (stesso ambiente: 2 core, Chromium 160 headless, SwiftShader). Prima:
`validation/profile-swiftshader-prima.json`; dopo: `validation/profile-swiftshader.json`.

| Misura | Three.js prima | Three.js dopo | Babylon prima | Babylon dopo |
|---|---:|---:|---:|---:|
| fps, scena completa | 6,2 | **8,2–10,1** | 2,6–2,8 | **3,8–5,3** |
| Tempo simulato / reale, scena completa | 0,62× | 0,71–0,83× | 0,26–0,28× | 0,35–0,44× |
| HUD, ms per frame (scena completa) | 101 | **0,1–1,5** | 154 | **0,2–2,7** |
| fps, solo fisica (render disattivato) | 32,6 | **48,5–50,5** | 32,3 | **48,3–48,6** |
| Tempo simulato / reale, solo fisica | 0,87× | **0,99–1,01×** | 0,87× | **0,99–1,01×** |
| Draw call per frame | 60 | **50** | 56 | **48** |
| Tick p50 / p95 in Node (`validate`, 65 000 tick) | 0,176 / 0,289 ms | **0,153 / 0,246 ms** | 0,176 / 0,273 ms | **0,151 / 0,240 ms** |

Gli intervalli sono i valori dei due scenari equivalenti della stessa esecuzione («riferimento»
e «profilo CPU: riferimento»; idem per «solo fisica»). Danno un'idea del rumore, che qui resta
del ±15–20 %.

**Come leggere i numeri:**

- **L'HUD non è più un costo:** da 100–150 ms a 0,1–2,7 ms per frame. Era la correzione decisiva.
- **Senza rendering la simulazione ora va in tempo reale** in entrambe le versioni, con un margine
  (≈ 49 fps lato JS, 5 ms di fisica per frame).
- **Con il rendering, qui, resta sotto il tempo reale.** Non per l'HUD: SwiftShader occupa i 2 core
  e il tick rallenta da 0,25 a ≈ 1 ms. È un limite di questo ambiente senza GPU, non delle app.
- **Viste in cache: −13 % sul tick in Node**, contro il −20–30 % che avevo stimato. In browser,
  nel solo scenario «solo fisica», la differenza sul tick (0,23–0,28 ms) resta nel rumore.
  Nel profilo CPU il ponte embind è sceso ma non sparito: restano le chiamate alle funzioni
  MuJoCo (`mj_*`) e alcuni accessi a campi variabili.
- **Unione dei riferimenti statici:** −8/−10 draw call. In software l'effetto da solo è nel rumore.
  In Babylon, togliere del tutto anelli e assi porta ancora a 44 draw call: sono le 4 mesh unite.

**Cosa resta da fare, se serve:** misurare su una macchina con GPU (`npm run profile -- --gpu --headed`).
Solo se resta sotto l'obiettivo, valutare il Web Worker (livello 0, punto 4) o i compromessi
visivi del livello 1. Il confronto «HUD a ogni tick» nel nuovo profilo non riproduce il costo di
prima, perché anche `publish` ora è più leggero; per il «prima» vale il file `-prima`.

## Risposta breve (misura iniziale)

- **Per migliorare il frame rate non serve sacrificare nessuna funzionalità core.** La prima causa
  di lentezza è l'aggiornamento dell'HUD, che parte **a ogni tick di fisica**: 1000 volte al
  secondo invece di una volta per frame. Da solo costa più della fisica.
- Con l'HUD aggiornato una volta per frame:
  - Babylon passa da **2,8 a 5,1 fps**, Three.js da **6,2 a 8,3 fps**, in questo ambiente senza GPU;
  - senza rendering, la simulazione va **in tempo reale**: 0,97–1,00× contro 0,87×.
- **Fisica, controllo, IK e macchina a stati stanno nel budget dei 60 fps.** In browser un tick
  costa 0,21–0,28 ms se la CPU non è contesa. A dt = 1 ms sono 3,5–4,7 ms per frame a 60 fps,
  circa il 25 % di un core.
- **Ombre, normal map, texture e risoluzione qui non spostano il frame rate**: le variazioni
  restano nel rumore della misura. Il rendering software (SwiftShader) paga il **numero di draw
  call**, non i pixel. Su una GPU vera il quadro è diverso e **non l'ho misurato**: lo script
  sotto permette di rifare la misura su una macchina con GPU.
- Compromessi da **non** accettare: dt = 2 ms, che fa fallire il contatto, e la rimozione delle
  collisioni tra segmenti del corpo, che riporta le compenetrazioni.

## Ambiente e metodo

- **Ambiente:** container con **2 core** (quota cgroup 200000/100000) su AMD EPYC 9354P.
  - Chromium 160.0.8195.19 headless (Playwright), senza GPU: WebGL tramite ANGLE + SwiftShader
    (Vulkan software). Viewport 1400×900, canvas 1000×839.
  - Una pagina WebGL vuota qui gira a 50–60 fps: il limite di 2–6 fps viene dalle app.
- **Script:** `npm run profile`, nuovo in entrambe le cartelle. Compila una build non minificata
  (`vite.profile.config.ts` → `dist-profile/`, librerie in chunk separati) e la apre in Chromium.
  Per ogni scenario parte da una pagina pulita: Reset → Avvia → 2 s di riscaldamento → 6 s di misura.
  - **Strumentazione:** il wrapper attorno a `AppRuntime` misura per frame il tempo in
    `Simulation.tick` (fisica + controllo + IK + XState + telemetria), in `view.render` e in
    `publish` (HUD), le draw call WebGL e la velocità della simulazione rispetto al tempo reale.
  - **Profilo CPU:** registrato via CDP, con il tempo «self» aggregato per libreria e per funzione.
  - **Risultati:** `validation/profile-swiftshader-prima.json` di ciascuna app (prima delle
    correzioni); `npm run profile` scrive ora `validation/profile-swiftshader.json`.
- **Gli scenari cambiano solo la vista o l'HUD**, oppure escludono un componente per misurarne il
  costo. La fisica non viene mai toccata.
- **Rumore:** ±10–15 % tra esecuzioni ripetute dello stesso scenario, per la contesa dei 2 core con
  SwiftShader. Leggo come significative solo differenze più grandi.

## Risultati

### BabylonJS (56 draw call per frame, 41 k vertici, 33 texture ≈ 32 MB in GPU)

| Scenario | fps | Fisica ms/frame | HUD ms/frame | Render JS ms/frame | Tempo sim. / reale |
|---|---:|---:|---:|---:|---:|
| Riferimento (impostazioni attuali) | 2,8 | 170 | 154 | 12 | 0,28× |
| Solo fisica (render disattivato) | 32,3 | 6,7 | 19,7 | — | 0,87× |
| Solo render (simulazione in pausa) | 3,2 | — | 0,04 | 10 | — |
| **HUD una volta per frame** | **5,1** | 102 | 0,8 | 15 | **0,46×** |
| **HUD una volta per frame + solo fisica** | **43,1** | 8,3 | 0,6 | — | **0,97×** |
| Senza ombre (35 draw call) | 3,2 | 115 | 158 | 15 | 0,32× |
| Senza normal map | 2,8 | 171 | 168 | 1,6 | 0,27× |
| Senza texture (colori piatti) | 2,8 | 116 | 212 | 11 | 0,28× |
| Risoluzione 50 % | 2,7 | 88 | 227 | 17 | 0,27× |
| Risoluzione 75 % | 2,7 | 123 | 196 | 32 | 0,27× |
| Ombre off + normal map off | 3,0 | 125 | 168 | 1,1 | 0,30× |
| Ombre off + normal map off + 75 % | 2,8 | 141 | 207 | 1,1 | 0,28× |
| Senza anelli e assi di riferimento (44 draw call) | 3,4 | 86 | 191 | 5 | 0,34× |
| HUD per frame + ombre off + normal map off | 5,3 | 102 | 0,5 | 8,5 | 0,51× |
| Scheletro visibile (65 draw call) | 3,0 | 135 | 170 | 2,2 | 0,30× |

### Three.js (60 draw call per frame, 24 k triangoli, nessuna texture)

| Scenario | fps | Fisica ms/frame | HUD ms/frame | Render JS ms/frame | Tempo sim. / reale |
|---|---:|---:|---:|---:|---:|
| Riferimento (impostazioni attuali) | 6,2 | 51 | 101 | 0,8 | 0,62× |
| Solo fisica (render disattivato) | 32,6 | 6,4 | 19,6 | — | 0,87× |
| Solo render (simulazione in pausa) | 13,2 | — | 0,03 | 1,7 | — |
| **HUD una volta per frame** | **8,3** | 88 | 2,2 | 4,3 | **0,75×** |
| **HUD una volta per frame + solo fisica** | **49,1** | 5,7 | 1,0 | — | **1,00×** |
| Senza ombre (39 draw call) | 7,5 | 38 | 89 | 0,6 | 0,75× |
| Risoluzione 50 % | 7,4 | 36 | 94 | 0,7 | 0,73× |
| Risoluzione 75 % | 6,7 | 39 | 102 | 0,7 | 0,67× |
| HUD per frame + ombre off | 9,5 | 71 | 5,0 | 6,0 | 0,79× |
| Scheletro visibile (89 draw call) | 5,8 | 46 | 119 | 0,8 | 0,58× |

Nota: la colonna «Fisica» varia molto tra scenari anche se la fisica è identica. Non dipende dalla
fisica: con il rendering attivo SwiftShader occupa i 2 core e il tick rallenta da 0,25 ms a 1–1,7 ms.
Il dato pulito è quello degli scenari «solo fisica».

### Dove va il tempo di un tick (profilo CPU, solo fisica, Babylon e Three.js concordi)

- **HUD (`AppRuntime.publish`) a ogni tick: ≈ 70–75 % del tempo del thread principale.**
  - `simMachine` emette uno snapshot a ogni evento `TICK`, e `actor.subscribe(() => this.publish(true))`
    chiama l'HUD 1000 volte al secondo.
  - Ogni chiamata copia e **ordina 4096 durate dei tick** per calcolare p50/p95 (il comparatore
    anonimo è la seconda voce del profilo).
  - Poi copia **fino a 4096 transizioni** (`telemetry.transitions.toArray().slice(-10)`) e
    ricostruisce lo stato per Vue.
  - Costa ≈ 0,7 ms a chiamata. A 60 fps sarebbero ≈ 600 ms di CPU al secondo: da solo rende
    impossibili i 60 fps **su qualunque macchina**, GPU o no.
- **Tick vero e proprio, 0,21–0,28 ms:**
  - solver MuJoCo WASM (`mj_collision`, `mj_kinematics`, `mj_solveLD`, …): circa ⅓;
  - controllore e IK in JS (`solve`, `collisionRows`, `pointJacobian`, `armIKSwivel`, `freeDofs`): circa ⅓;
  - ponte JS↔WASM di embind (`get`, `makeClassHandle`, `__emval_take_value`, `toWireType`,
    `wasm-to-js`) e GC: il resto. Ogni accesso come `this.data.qpos` crea una nuova vista
    sull'heap WASM.
  - XState: 1–2 %. Vue: 1–2 %.

### Rendering in software: cosa costa davvero

Esperimenti a simulazione ferma su Babylon (codice in `BabylonJS_MuJoCo_XState/validation/profile-scenari-pausa.json`):

| Scena disegnata (in pausa) | fps |
|---|---:|
| Scena completa | 3,2 |
| Ombre, texture e normal map spente, risoluzione 50 % | 4,75 |
| Senza anelli, assi e righe del campo | 5,0 |
| Solo atleta e pallone | 6,5 |
| Solo anelli, assi e righe | 7,0 |
| Nessuna mesh (solo sfondo) | 43 |

In SwiftShader il costo cresce con il numero di oggetti disegnati, non con pixel, texture o ombre.
Questi numeri **non sono rappresentativi di una GPU**: lì 35–60 draw call e 41 k vertici costano
frazioni di millisecondo. Babylon in software costa ~4 volte più di Three.js a parità di draw call,
perché ha shader più ricchi (normal map, PCF) e più aggiornamenti di uniform per oggetto. È un dato
di questo ambiente, non una previsione per la GPU.

## Compromessi possibili, in ordine di convenienza

### Livello 0: correzioni senza compromessi (consigliate)

1. **HUD una volta per frame.** Misurato.
   - Cosa cambia: la sottoscrizione all'attore segna solo lo stato come da aggiornare, e `onFrame`
     pubblica una volta per frame.
   - Percentili: calcolati al più ogni 0,5 s, oppure con un istogramma incrementale invece di
     copiare e ordinare 4096 valori.
   - Transizioni: le ultime 10 si leggono dal ring buffer senza `toArray()` completo.
   - Effetto: fps ×1,3–1,8 qui; simulazione in tempo reale quando il rendering non satura la CPU.
   - Nessun effetto sulla simulazione. L'HUD non può comunque mostrare più di un valore per frame,
     e telemetria, transizioni e conteggi restano registrati a ogni tick come ora.
2. **Viste MuJoCo in cache.** Stimato, non misurato.
   - Cosa cambia: le viste `Float64Array` su `qpos`, `qvel`, `xpos`, `geom_xpos`, `ctrl`… si
     creano una volta sola, invece di ripassare da embind a ogni accesso.
   - Va gestita la ricreazione se l'heap WASM cresce, che stacca le viste.
   - Effetto atteso: −20–30 % sul tick, risultati numerici identici.
3. **Meno draw call per gli oggetti statici.** Misurato rimuovendoli.
   - Cosa cambia: anelli, assi e righe del campo uniti in poche mesh, con matrici e materiali congelati.
   - Effetto in Babylon: 56 → ≈ 44 draw call, 2,8 → 3,4 fps in software. Aspetto identico.
4. **Fisica in un Web Worker.** Intervento architetturale, non misurato.
   - Cosa cambia: il worker esegue tick, controllore, IK e XState a passo fisso. Il thread
     principale riceve per frame solo le pose dei geom (≈ 64 × 12 numeri) e lo stato dell'HUD.
   - Effetto: la simulazione resta in tempo reale anche se il rendering scende sotto i 10 fps.
     Oggi sotto i 10 fps l'accumulatore (`maxFrameDelta` 0,1 s, 100 sotto-passi) la rallenta per
     progetto.
   - Stesso codice deterministico, stessi risultati. È l'intervento più costoso della lista.

### Livello 1: compromessi visivi (solo se dopo il livello 0 la GPU di riferimento non basta)

Da decidere **dopo** una misura su GPU con `npm run profile -- --gpu --headed`. Qui non hanno
dato guadagni misurabili.

- **Ombre:** shadow map da 1024 a 512, solo atleta e pallone come caster, oppure solo il disco
  sotto il pallone (già presente).
  - Babylon: 56 → 35 draw call. Three.js: 6,2 → 7,5 fps in software.
  - Perdita: il contatto visivo dei piedi col pavimento.
- **Normal map solo sul pallone**, togliendole a corpo e parquet. Perdita: rilievo di cuciture e tessuti.
- **Risoluzione adattiva** quando il frame supera il budget (in Babylon `SceneOptimizer` o
  `setHardwareScalingLevel`, in Three.js `setPixelRatio`).
  - Su schermi ad alta densità con GPU integrata di solito è la leva più efficace.
  - Qui non conta, perché SwiftShader non è limitato dai pixel.
- **Capsule meno tassellate** (24 → 16 segmenti) e **texture a risoluzione dimezzata** (da 32 MB
  a ≈ 8 MB in GPU). Utili per memoria e GPU mobili, irrilevanti qui.
- **Scheletro:** in Babylon ricostruisce le linee a ogni frame (+9 draw call), in Three.js
  aggiunge 29 draw call. Costa solo quando è attivo.

### Livello 2: compromessi sulla simulazione (sconsigliati)

- **dt = 2 ms:** dimezza il costo della fisica, ma lo scenario si ferma dopo 0,65 s per timeout del
  contatto (misura in `VALIDATION.md`). **Non accettabile.**
- **Collisioni tra segmenti del corpo disattivate:** riportano compenetrazioni fino a 10 cm.
  **Non accettabile.**
- **IK dello sguardo a frequenza ridotta** (es. ogni 4 tick): fa risparmiare una parte dell'IK, ma
  cambia la risposta del collo, che è già al limite all'impatto. Andrebbe rivalidata, e non serve
  se si applica il livello 0.

## Prossimi passi proposti

1. ~~Applicare il livello 0, punti 1–3, in entrambe le versioni e rieseguire `validate`, `smoke` e
   `profile`.~~ Fatto il 15 dicembre 2026: vedi [Dopo le correzioni](#dopo-le-correzioni-15-dicembre-2026).
2. Misurare su una macchina con GPU: `npm run profile -- --gpu --headed`. Il risultato va in
   `validation/profile-gpu.json`.
3. Solo se la GPU di riferimento resta sotto l'obiettivo, scegliere tra il Web Worker (livello 0,
   punto 4) e i compromessi visivi del livello 1.

## Come ripetere la misura

```sh
cd Research/PrototypeApps/BabylonJS_MuJoCo_XState   # oppure ThreeJS_MuJoCo_XState
npm ci
npm run profile                        # SwiftShader, tutti gli scenari (~10 min a 2 core)
npm run profile -- --gpu --headed      # GPU reale, finestra visibile
npm run profile -- --only "HUD"        # solo gli scenari il cui nome contiene "HUD"
npm run profile -- --extra validation/profile-scenari-pausa.json   # scenari personalizzati (solo Babylon)
```
