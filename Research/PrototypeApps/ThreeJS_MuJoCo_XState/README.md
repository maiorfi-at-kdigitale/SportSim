# Prototipo: corsa sul posto e palleggio verticale (Three.js + MuJoCo + XState)

Applicazione browser locale: un atleta articolato corre sul posto e rilancia ripetutamente un
pallone da pallavolo sulla verticale della testa, con quota target `zTestaRiferimento + 2·H`
(≈ 5,40 m dal suolo). La fisica è calcolata dal **solver MuJoCo WASM ufficiale**
(`@mujoco/mujoco` 4.1.0, build single-thread); Three.js disegna le pose lette dal solver;
XState governa stati dell'applicazione e fasi del palleggio.

> Dimostrazione meccanica controllata: **non** è un modello clinico, né una simulazione di
> muscoli, né equilibrio libero o locomozione biomeccanicamente validata (vedi «Limiti»).

Specifica: [`SPEC.md`](SPEC.md). Esiti delle verifiche: [`VALIDATION.md`](VALIDATION.md).

## Avvio rapido

Requisiti: Node.js ≥ 20 (verificato con 24.24.0) e npm ≥ 10 (verificato con 11.19.1). Nessun
backend, nessun servizio remoto, nessuna CDN a runtime: il `.wasm` è servito localmente da Vite.

```sh
cd Research/PrototypeApps/ThreeJS_MuJoCo_XState
npm ci                 # installazione pulita dal lockfile (versioni fissate)
npm run dev            # http://127.0.0.1:5173
```

| Comando | Cosa fa |
| --- | --- |
| `npm run typecheck` | `vue-tsc --noEmit` su sorgenti, test e script |
| `npm test` | Vitest: unità (IK, ring buffer, passo fisso, macchina XState) + test con il solver reale |
| `npm run validate` | 5 s di riscaldamento + 60 s simulati con il solver reale → `validation/results.json` |
| `npm run build` | typecheck + build di produzione in `dist/` |
| `npm run preview` | serve `dist/` su http://127.0.0.1:4173 |
| `npm run smoke` | smoke test in Chromium reale (Playwright) sulla build → `validation/smoke.json` + screenshot |

Per lo smoke test serve il browser di Playwright: `npx playwright install chromium`. Su macchine
senza le librerie di sistema di Chromium vedi la nota in `VALIDATION.md`.

## Interfaccia

Italiano predefinito (`src/i18n/it.ts`). Controlli: **Avvia / Pausa / Riprendi**, **Reset**,
velocità **0,25× / 1×** (cambia solo quanto tempo simulato si consuma per frame, non `dt`),
**scheletro e giunti** on/off, **esporta telemetria JSON**. HUD: stato, fase, tempo simulato,
quota target, quota reale del pallone, riferimento testa (eretta) e testa attuale, apice e
contatto dell'ultimo ciclo, contatto in corso, presa attiva, assistenza orizzontale, modalità di
stabilizzazione, fps e durata tick p50/p95. Nella scena: asse verticale tratteggiato sulla testa,
anello rosso alla quota target con anelli ±0,25 m, anello viola al riferimento testa, anello
ciano a terra sotto il pallone. Camera orbitabile (trascina / rotella).

Accessibilità: pulsanti e controlli nativi con etichette, ordine di tabulazione logico (il primo
Tab porta su «Avvia»), focus visibile (contorno arancione), regioni `role=status/alert` per
caricamento ed errori, contrasti scuri su fondo chiaro, layout a colonna sotto 900 px,
animazione dello spinner disattivata con `prefers-reduced-motion`.

Stati leggibili: caricamento WASM con messaggio, errore di caricamento (fatale), WebGL non
disponibile (messaggio esplicito), anomalie del palleggio (pallone a terra, pallone mancato,
contatto oltre 200 ms, target irraggiungibile) e divergenza numerica (NaN/Inf o avvisi di
instabilità di MuJoCo). In nessun caso la simulazione si resetta da sola: serve **Reset**.
Il cambio di scheda (tab nascosta) mette in pausa.

## Architettura

```
src/
  model/athlete.xml       MJCF versionato (atleta + pallone + presa + attuatori)
  model/config.ts         SimulationConfig tipizzata + releaseSpeed()
  physics/engine.ts       PhysicsEngine: init modello, passo, contatti, attuazione, presa, snapshot, dispose
  controller/gait.ts      corsa saltellata sul posto (appoggio singolo + fase di volo)
  controller/kinematics.ts IK/FK analitica del braccio
  controller/controller.ts JuggleController: riferimenti articolari, piano di contatto, rilascio, assistenza
  machine/simMachine.ts   statechart XState (app + regioni concorrenti corsa/palleggio)
  telemetry/telemetry.ts  RingBuffer, campioni per tick, CycleMetrics, export JSON
  sim/simulation.ts       Simulation: un tick = osserva → macchina → controllore → solver
  sim/fixedStep.ts        accumulatore a passo fisso con limite di sottopassi
  app/runtime.ts          unico ciclo requestAnimationFrame, pausa su tab nascosta, export
  view/sceneView.ts       Three.js: geometrie dai geom del modello, luci, pavimento, riferimenti, scheletro
  ui/App.vue              HUD e controlli (Vue 3)
```

Contratti principali (in `physics/engine.ts`, `model/config.ts`, `telemetry/telemetry.ts`):
`SimulationConfig`, `ActuationCommand {tick, jointTargets}`, `ContactSample {tick, bodyA, bodyB}`,
`SimulationSnapshot {tick, time, bodyPoses, ballPosition, ballVelocity}`,
`CycleMetrics {apex, contactDuration, horizontalError, assisted, …}`.
Corpi, giunti, geom, siti, tendini, vincoli e attuatori sono risolti **per nome** con
`mj_name2id`; nessun indice presunto.

Sequenza di un tick (`Simulation.tick`, passo fisso `dt`):

1. legge dal solver contatti (con forze `mj_contactForce`), stato del pallone, testa e spalle;
2. il controllore valuta la decisione di rilascio; la macchina XState riceve `TICK` con
   l'osservazione e aggiorna la fase (eventi e timeout sono contati in **tick simulati**);
3. il controllore calcola i riferimenti degli attuatori per la fase corrente;
4. il simulatore attiva/disattiva la presa (solo dopo contatto reale) e l'assistenza orizzontale
   (solo con presa attiva in `contact`/`push`), poi esegue `mj_step`;
5. controlli di integrità (NaN/Inf prima e dopo il passo, avvisi BADQPOS/BADQVEL/BADQACC di
   MuJoCo, limite di forza della presa) e registrazione della telemetria.

Il renderer non è autorevole: a ogni frame copia `geom_xpos`/`geom_xmat` (e `xanchor`/`xpos`
per lo scheletro) dal solver. `dispose()` libera modello/dati WASM, buffer, geometrie,
materiali e contesto WebGL.

Loop: un solo `requestAnimationFrame` creato all'inizializzazione; Avvia/Pausa/Reset cambiano
solo lo stato della macchina (verificato: `activeLoops = 1` dopo avvii e reset ripetuti).
L'accumulatore consuma al massimo `maxFrameDelta = 0,1 s` reali per frame e al massimo
`maxSubstepsPerFrame = 100` passi; l'eccesso viene scartato (niente recuperi illimitati).

## Convenzioni

- Unità SI; MuJoCo Z-up. **Anche Three.js è configurato Z-up** (`Object3D.DEFAULT_UP = (0,0,1)`,
  `camera.up = (0,0,1)`): le pose del solver sono usate senza conversione di assi.
- L'atleta guarda verso +X; sinistra = +Y (suffisso `_sx`), destra = −Y (`_dx`).
- Quaternioni nell'ordine MuJoCo (w, x, y, z).
- «Testa di riferimento» = sito `sommita_testa` in posa eretta a t = 0 (1,80 m). Il target
  (centro del pallone) è fisso: `zTarget = zTestaRiferimento + 2·H = 5,40 m`, indipendente dal
  sobbalzo della corsa. **Non** è 2H dal suolo.
- Errore orizzontale = distanza in XY tra centro del pallone e sommità **attuale** della testa.

## Parametri principali (`src/model/config.ts`)

| Parametro | Valore | Note |
| --- | --- | --- |
| `dt` | 0,001 s | 0,002 s proposto dalla specifica, scartato: instabile con la presa (vedi VALIDATION) |
| H, massa corpo | 1,80 m, 75,35 kg | dimostrativi, non calibrazione anatomica |
| pallone | Ø 0,21 m, 0,27 kg | guscio sottile (`shellinertia`), giunto libero senza smorzamento |
| g | 9,81 m/s² | nessuna resistenza dell'aria (`density = viscosity = 0`) |
| frequenza passi | 2,7 passi/s | `athlete.stepFrequency` |
| appoggio / volo per passo | 65 % / 35 % (0,241 s / 0,130 s) | `athlete.stanceFraction`: nessun doppio appoggio |
| ginocchio all'atterraggio, calcio del tallone, spinta di punta | 0,35 rad, +1,3 rad, 0,30 rad | `touchdownKnee`, `kneeLift`, `toePush` |
| apertura gomiti (swivel) | 0,40 rad | `athlete.elbowSwivel`: gomiti a ≈ 0,55 m (spalle 0,38 m) |
| quota di presa / frenata / spinta | 2,10 m / 0,10 m / 0,16 m | centro pallone |
| `contactGoal` / `contactTimeout` | 0,120 s / 0,200 s | obiettivo progettuale / mancato rilancio |
| `gripForceLimit` | 400 N | oltre: presa rilasciata e evento registrato |
| `assistMaxHorizontal` | 40 N | PD `assistKp = 2000 N/m`, `assistKd = 60 N·s/m` |
| `maxReleaseSpeed` | 12 m/s | oltre: target irraggiungibile |

Velocità di rilascio prevista: `vRilascio = sqrt(2·g·(zTarget − zRilascio))`; dalla quota di
rilascio misurata (≈ 2,05 m) servono ≈ 8,1 m/s (da 1,80 m servirebbero 8,40 m/s). È una
previsione balistica usata per decidere *quando* rilasciare: dopo il rilascio il pallone è
lasciato al solver.

## Modello MJCF

18 corpi (mondo, bacino, tronco, collo, testa, omero/avambraccio/mano ×2, coscia/tibia/piede ×2,
pallone), 22 geom primitivi (capsule, sfere, box), 29 giunti (34 DOF), 28 attuatori.
Masse esplicite per geom, inerzie calcolate da MuJoCo (tutte positive, verificato nei test).

| Giunto | Corpo | Tipo | Asse | Intervallo |
| --- | --- | --- | --- | --- |
| root_z | bacino | slide | 0 0 1 | −0,25 … 0,10 m |
| lombare_flex / lombare_lat | tronco | hinge | Y / X | −17°…29° / ±17° |
| collo_flex | collo | hinge | Y | ±23° |
| spalla_abd / spalla_flex / spalla_rot (×2) | omero | hinge | ±X / −Y / ±Z | −29°…92° / −46°…178° / ±57° |
| gomito (×2) | avambraccio | hinge | −Y | 0°…149° |
| polso_flex / polso_dev (×2) | mano | hinge | −Y / ±X | −92°…69° / ±23° |
| anca_flex / anca_abd / anca_rot (×2) | coscia | hinge | −Y / ±X / ±Z | −29°…109° / −23°…34° / ±34° |
| ginocchio (×2) | tibia | hinge | Y | 0°…138° |
| caviglia_flex / caviglia_inv (×2) | piede | hinge | −Y / ±X | −34°…46° / ±17° |
| pallone_libero | pallone | free | — | libero (6 DOF) |

Tutti i giunti dell'atleta hanno limiti e smorzamento; ogni attuatore è un **motore articolare
di posizione PD** (`general`, `forcelimited`, intervallo di forza finito), **non un muscolo**.
Il controllore aggiunge il feedforward di velocità spostando il riferimento
(`ctrl = q* + (kv/kp)·q̇*`). Filtri di collisione: pavimento↔piedi, pavimento↔pallone,
mani↔pallone; gli altri segmenti non collidono.

## Stabilizzazione dichiarata

**Bacino vincolato**: l'unico grado di libertà del bacino rispetto al mondo è la traslazione
verticale `root_z`, attuata; rotazioni e traslazioni orizzontali sono bloccate. La corsa è una
**corsa leggera saltellata sul posto**: ogni passo (2,7 passi/s) è un appoggio su un solo piede
seguito da una breve fase di volo con entrambi i piedi staccati, così il peso passa da un piede
all'altro con un piccolo saltello. Il riferimento del bacino è una parabola balistica in volo
(accelerazione −g) e un avvallamento sinusoidale in appoggio (ammortizzazione e spinta), con
velocità continua all'atterraggio e allo stacco. La gamba d'appoggio è risolta con IK (caviglia
sotto l'anca, piede piatto, spinta di punta allo stacco); la gamba libera calcia indietro il
tallone e si distende per atterrare. Misurato nel solver dai contatti piede↔suolo: 28 % dei tick
in volo, 72 % in appoggio singolo, 0 % in doppio appoggio, 162 cambi di piede in 60 s;
oscillazione verticale del bacino ≈ 7,4 cm, sollevamento dei piedi ≈ 0,29 m. È un riferimento
cinematico imposto ai giunti e allo slide del bacino: il corpo non si regge da solo,
**non è equilibrio libero né locomozione validata**. La modalità è mostrata nell'HUD.

**Gomiti aperti**: l'IK del braccio usa i 4 gradi di libertà (abduzione, flessione e rotazione
della spalla, gomito) e ruota il gomito di 0,40 rad attorno alla retta spalla-polso verso
l'esterno; il polso resta sul bersaglio e i due giunti del polso mantengono la mano verticale.
Il riferimento di abduzione è limitato a −0,45 rad (limite del giunto −0,50 rad).

## Presa temporanea e assistenza (dichiarate)

Il palleggio usa il contatto reale mani↔pallone per **innescare** il ciclo e due assistenze
esplicite, limitate alla fase di contatto e registrate per ogni ciclo:

1. **Presa temporanea** (vincolo nel solver): tendine spaziale `palmo_sx → centro pallone →
   palmo_dx` con vincolo di uguaglianza sulla lunghezza (somma delle due distanze), inattivo di
   default. Si attiva solo al primo contatto reale rilevato dal solver nelle fasi
   `contact`/`push`, con la lunghezza corrente (nessun salto di posizione). Sostiene il pallone in
   verticale: la frenata e la spinta sono prodotte dal **movimento delle braccia attuate** che
   seguono un piano a accelerazione costante (frenata su 0,10 m, spinta su 0,16 m con
   smussamento finale). Durante la presa il contatto mani↔pallone è sospeso (niente doppio
   conteggio) e viene ripristinato appena le superfici si separano dopo il rilascio.
   *Limite di forza*: 400 N (misurati dall'accelerazione del pallone calcolata dal solver; picco
   osservato ≈ 377 N, mediana ≈ 205 N). *Rilascio*: quando la velocità verticale misurata raggiunge quella
   necessaria (con anticipo di mezzo passo). *Durata*: misurata dai contatti/vincoli effettivi,
   63–68 ms nella validazione; oltre 200 ms → anomalia «mancato rilancio».
2. **Assistenza orizzontale**: con la presa attiva, la posizione orizzontale del pallone tra i
   palmi è libera; una forza PD orizzontale (≤ 40 N, componente verticale sempre 0) la porta su un
   riferimento che fa ricadere il pallone sull'asse della testa dopo un volo. Impulso registrato
   per ciclo (0,03–0,12 N·s, contro ≈ 4 N·s di impulso verticale fornito dalle braccia).

In volo nessuna forza esterna e nessun vincolo agiscono sul pallone (verificato a ogni tick:
0 tick violati su 28 685 di volo; accelerazione del pallone = g entro 1e-14 m/s²).

## Limiti scientifici

- Proporzioni e masse plausibili ma non calibrate; geometrie primitive; nessun tessuto molle.
- Attuatori PD con guadagni scelti per la stabilità numerica, non coppie fisiologiche.
- Bacino vincolato (vedi sopra); la corsa saltellata (fase di volo inclusa) è cinematica imposta
  ai giunti e allo slide del bacino, non generata da un controllo d'equilibrio: la fase di volo
  dell'atleta è un riferimento, non un salto prodotto dalle sole gambe.
- Presa e assistenza orizzontale sono artifici di controllo dichiarati: il palleggio reale usa
  dita cedevoli e controllo visuo-motorio. L'ammortizzazione della presa dipende dal `solref`
  scelto (0,01 s), non da misure.
- Nessuna rotazione/effetto del pallone controllato, nessuna aerodinamica.
- Solo Chromium testato (vedi VALIDATION); 60 fps sono un obiettivo, non una garanzia.

## Versioni e licenze

| Pacchetto | Versione | Licenza | Uso |
| --- | --- | --- | --- |
| @mujoco/mujoco | 4.1.0 | Apache-2.0 | solver (build single-thread `mujoco.js` + `mujoco.wasm`) |
| three | 0.187.0 | MIT | rendering |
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
verificata (`DoubleBuffer(n)`/`GetView()`, `data.warning` come vista da non eliminare).
Modello, codice e geometrie del prototipo sono originali. `node_modules/` e `dist/` non sono
versionati.
