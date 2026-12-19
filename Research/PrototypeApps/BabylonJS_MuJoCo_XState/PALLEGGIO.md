# Fondamentale palleggio: storyboard modulare (KDP-69 / KDP-70) e palleggio in salto (KDP-72)

La descrizione del gesto (fasi, posture, posizionamento atleta/palla, meccanica del colpo, tempi)
non è più distribuita tra `SimulationConfig.juggle`, `SimulationConfig.athlete`, `JuggleController`,
`simMachine` e `postureFor`: vive in una **definizione tipizzata e immutabile** che il runtime
consuma realmente. La fisica (MuJoCo), l'orchestrazione (XState) e il rendering (Babylon.js) non
cambiano.

```
src/fundamentals/contract.ts   contratto generico: PhaseStep, intenzioni, avanzamento, varianti, validazione
src/fundamentals/palleggio.ts  PALLEGGIO: storyboard + parametri (unità SI), derivePalleggio()
src/fundamentals/adapters.ts   palleggio → tempi/soglie dei guard, postura di locomozione, inseguimento
src/machine/simMachine.ts      createSimMachine(def): statechart compilata da initial + advance nominali
src/controller/gestureState.ts stato del gesto PER ATLETA (mai nella definizione)
src/controller/controller.ts   JuggleController: esegue la tavola della fase corrente
src/controller/jump.ts         profilo verticale del salto (bacino + gambe a piedi pari) dai parametri
```

Direzione delle dipendenze: `controller`, `machine`, `sim` e `model/config` dipendono da
`fundamentals`; `fundamentals` non importa né controllore né statechart né solver (nessun ciclo).
La statechart non è più la fonte del tipo di fase: `JugglePhase = PalleggioPhase`.

## Storyboard (palleggio in salto, KDP-72)

| Fase | Tronco | Locomozione | Gambe | Mani | Transizione | Presa / assistenza | Avanzamento (in ordine di precedenza) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `lowering` | eretto | `run` | `run` | `toRest` | `lowerDuration` | no | `catchSoon` → raising; durata `lowerDuration` → rest |
| `rest` | eretto | `run` | `run` | `rest` | — | no | `catchSoon` → raising |
| `raising` | in salto | `receive` | `run` | `toReady` | `raiseDuration` | no | `standDown` → lowering; `restWindow` → lowering; `jumpSoon` → load |
| `load` | in salto | `receive`* | `load` | `toReady` | `loadDuration` | no | `standDown` → lowering; durata `loadDuration` → anticipate |
| `anticipate` | in salto | `receive`* | `air` | `sync` | — | no | `standDown` → lowering; `handBall` → contact |
| `contact` | in salto | `hold` | `air` | `carry` | — | sì / sì | `ballRisingNoContact` → land; `ballRising` → push |
| `push` | in salto | `hold` | `air` | `carry` | — | sì / sì, rilascio sulla velocità | `releaseReady` → release; `noHandBall` → land |
| `release` | in salto | `hold` | `air` | `separate` | — | no | `noHandBall` → land |
| `land` | in salto | `receive`* | `run` | `high` | `highBlend` | no | `standDown` → lowering; `chase` → lowering; `jumpSoon` → load; durata `highHold` → raising |
| `recover` | eretto | `run` | `run` | `toRest` | `lowerDuration` | no | `ballRespawned` → rest |

\* In volo (dallo stacco all'atterraggio) la locomozione è sempre `hold`, anche in modalità manuale:
il corpo non trasla né ruota senza appoggio, qualunque sia la fase (anche `recover`). L'inseguimento
valuta la raggiungibilità con la politica della fase (il blocco è temporaneo).

Ciclo nominale con volo lungo (target di default, ~1,8 s di volo): `raising → load → anticipate →
contact → push → release → land → raising → (restWindow) lowering → rest → raising …`. Con volo breve
(ripetizioni ravvicinate) le braccia non scendono: `land → raising → load …` oppure `land → load`.

Eventi nuovi (nominali, compilati nella regione `arms`):

- `jumpSoon`: impatto previsto alla **quota di contatto in salto** entro `jumpLead = loadDuration +
  airTime/2 - contactBeforeApex`. Non dipende dalla raggiungibilità del corpo (le mani inseguono il
  pallone entro `trackRange`); `standDown` lo blocca.
- `restWindow`: impatto previsto (finito) oltre `lowerDuration + raiseDuration + prepMargin`: c'è tempo
  per scendere a riposo e risalire. Con il pallone già sotto la quota di contatto non scatta.
- `chase`: pallone previsto irraggiungibile **oltre la portata delle mani** (osservazione `ballFar`:
  `unreachable` e distanza dal bersaglio del corpo > `trackRange`): braccia giù e corsa.

Intenzioni nuove: tronco `aerial` (inclinazione `posture.aerialLean`, sguardo verso il pallone),
mani `high` (posa di ricezione sopra la fronte solidale con la quota del corpo), gambe `run` / `load`
/ `air` (vedi `contract.ts`). Le uscite dalla gestione verso il pallone libero (`noHandBall`,
`ballRisingNoContact`) hanno destinazione configurabile tra le fasi libere (base: `land`).

Le perdite del pallone (`ballLost`: a terra, mancato, contatto oltre `contactTimeout`) valgono in
ogni fase e portano a `recover`. Gli eventi del solver hanno sempre precedenza sui tempi nominali
(guard `calm` della statechart): un contatto reale o una perdita interrompono qualunque
transizione temporizzata.

### Salto: quota verticale del corpo, mani, inseguimento e solver

- **Profilo** (`jump.ts`, tempo dall'ingresso in `load`): discesa cosinusoidale a `-loadDepth` in
  `descentFraction·loadDuration` (velocità nulla agli estremi; accelerazione verso il basso < g,
  vincolo validato da `derivePalleggio`: in appoggio il bacino non può scendere più in fretta della
  caduta libera, altrimenti i piedi si staccano) → spinta cubica fino allo stacco con
  `v0 = g·airTime/2` → volo balistico (accelerazione `-g`, apice `g·airTime²/8`) → atterraggio
  ammortizzato in `landDuration` (da `-v0` a fermo, velocità continua) → appoggio bipodale. Posizione
  e velocità continue in ogni raccordo (test). Gambe a piedi pari risolte con l'IK della gamba
  (caviglie sotto le anche); in volo la gamba conserva la geometria dello stacco.
- **Corpo cinematico dichiarato**: il bacino segue il riferimento con lo slide `root_z` (attuatore
  PD, range esteso a −0,30…0,40 m in `athlete.xml`): in volo è l'attuatore a sostenere la parabola,
  non un impulso dei piedi. I piedi però si staccano e ritoccano davvero il suolo nel solver
  (contatti misurati: `feet = none` in volo). Durante il salto il bacino non trasla.
- **Il volo non si interrompe**: se una fase con `legs: 'run'` arriva in volo (es. palla persa), si
  completa l'atterraggio e poi le gambe tornano alla corsa (transizione `legBlend`). Nelle
  transizioni corsa ↔ salto la miscela degli angoli è vincolata: la gamba non è mai più lunga della
  quota dell'anca (altrimenti il suolo iperestenderebbe il ginocchio).
- **Mani solidali con il corpo**: `toReady`, `high` e la discesa sincronizzata (`sync`, prima
  dell'avvio) aggiungono l'elevazione comandata del bacino ai bersagli dei palmi; in presa (`carry`)
  il riferimento resta nel mondo (riferimento integrato del pallone), l'IK usa le spalle misurate.
- **Inseguimento e statechart**: tempo d'impatto (`catchSoon`, `jumpSoon`, `restWindow`), punto di
  ricezione (`planIntercept`), comparsa della nuova palla e stima del volo del passaggio usano la
  **quota di contatto in salto** `catchHeight + contactLift` (adattatore `palleggioContactHeight`).
  Senza fasi di salto raggiungibili (`reachablePhases`) l'elevazione è 0.
- **Sincronizzazione**: all'ingresso in `load` il controllore ricalcola il tempo d'impatto: se il
  caricamento parte in ritardo accorcia la discesa (al più per intero) così il contatto resta nella
  fase ascendente del volo invece che nell'accosciata.
- **Palla fisica**: nessuna modifica a presa, assistenza o contatti. La presa si attiva solo dopo un
  contatto reale rilevato dal solver e solo in `contact`/`push`; l'assistenza orizzontale solo in
  presa. Il pallone non viene mai riposizionato (test: spostamento per passo coerente con la velocità).

### Palleggio sul posto (variante)

`palleggioSulPosto()` deriva dalla base la versione precedente a KDP-72 (nessuna fase di salto
raggiungibile, gambe in corsa, tronco `receive` con `backLean`, rilascio → `lowering`): stesso
controllore e stessa statechart, cambia solo la definizione. Serve da confronto e dimostra che il
salto vive nello storyboard.

### Storyboard → statechart (KDP-71)

`createSimMachine(def)` (usata da `createSimActor` con `config.palleggio`) compila dalla definizione:

- **fase iniziale**: `def.initial` è lo stato iniziale della regione `juggle.free.arms`;
- **avanzamenti nominali**: per ogni fase con pallone libero (`lowering`, `rest`, `raising`,
  `anticipate`) gli avanzamenti `catchSoon`, `standDown` e `elapsed` (qualunque chiave di
  `timing`, convertita in tick da `palleggioMachineParams().durationTicks`) diventano le transizioni
  `TICK` della fase, nello stesso ordine di precedenza. Un `advance: []` toglie davvero l'uscita.

Restano **strutturali e prioritari** gli avanzamenti fisici: `handBall` → contact (regione `free`,
qualunque fase libera), `ballRising`/`ballRisingNoContact`, `releaseReady`, `noHandBall`,
`ballRespawned`, più le perdite (a terra, mancato, timeout di contatto). Ogni guard nominale include
`calm`, quindi un contatto o una perdita nello stesso tick vincono sulla durata o su `catchSoon`.

Varianti **rifiutate** (errore esplicito in `derivePalleggio` e, per definizioni costruite a mano,
in `createSimMachine`/`createSimActor`; mai ignorate):

- `initial` diversa da una fase con pallone libero (es. `contact`, `push`, `recover`);
- avanzamento nominale da una fase di gestione o di recupero, verso una fase non libera, o verso
  sé stessa;
- avanzamenti fisici diversi da quelli di riferimento della fase (rimossi, aggiunti, deviati o
  riordinati), es. `anticipate.advance` senza `handBall` → contact, `release` → `rest`.

`armStartTick` è il tick d'ingresso nella fase corrente dello storyboard: aggiornato a ogni
transizione nominale e anche all'ingresso in `contact`, `push` e `release` (prima solo per discesa e
risalita), così blend e durate di qualunque fase partono dall'ingresso effettivo. Il comportamento
della definizione base non cambia (nessun blend in quelle fasi).

Intenzioni delle mani: `toRest` dalla posa d'ingresso (ritrazione di `posture.retractDrop` sotto la
quota di presa, poi riposo con decadimento `timing.retractDecay`), `rest` oscillazione con la corsa,
`toReady` interpolazione in spazio giunti verso la posa di ricezione (`reception.readyDrop` sotto la
quota di presa), `sync` discesa sincronizzata (`stroke.syncRatio`, `syncDepth`, `syncAcceleration`),
`carry` riferimento integrato di frenata (`cushionDepth`) e spinta (`pushStroke`, `pushTaper`),
`separate` mani ferme `posture.releaseDrop` sotto l'ultima quota dei palmi.

## Chi consuma cosa

| Consumatore | Dalla definizione |
| --- | --- |
| `JuggleController.compute` | tavola della fase: `hands`, `body.trunk`, `blend`, `interaction.grip/assist/releaseOnSpeed`; parametri `reception`, `posture`, `timing`, `stroke`, `interaction` |
| `JuggleController` (costruttore, `makePlan`) | `target`, `drift`, `stroke`, `reception.catchHeight` |
| `createSimActor` → `createSimMachine(def)` | `initial`, `phases.*.advance` nominali (struttura); `palleggioMachineParams`: `durationTicks` (tutti i `timing`), `contactTimeout`, `raiseDuration + prepMargin`, soglia di pallone mancato |
| `Simulation` (locomozione) | `postureFor(fase, gesto)` = `phases[fase].body.locomotion` |
| `Simulation` (inseguimento, respawn, presa) | `reception.catchHeight`, `reception.contactForward`, `interaction.gripForceLimit`, `stroke.releaseHeight/maxReleaseSpeed` |
| `Player` | variante per uomo dei soli semi (`target.seed`, `drift.seed`); l'uomo 1 usa la definizione della configurazione |

`planIntercept` resta il modulo generico: riceve `catchHeight` dall'adattatore.

## Varianti (revisione di posture e tempi)

```ts
import { derivePalleggio } from './src/fundamentals/palleggio';
const rivisto = derivePalleggio({
  params: { posture: { backLean: 0.25 }, timing: { raiseDuration: 0.35 } },
  phases: { rest: { body: { trunk: 'receive' } } },
});
new Simulation(mj, xml, { ...DEFAULT_CONFIG, palleggio: rivisto });
```

La variante è una copia validata e congelata: la base `PALLEGGIO` non cambia, il controllore non
si modifica. Una definizione incoerente (fase o durata inesistente, assistenza senza presa, tempi
negativi) o fuori dalle varianti supportate dalla statechart (vedi sopra) viene rifiutata con un
errore esplicito. Esempi supportati: `derivePalleggio({ initial: 'rest' })` (l'attore parte a riposo
e risale con `catchSoon`), `phases.rest.advance = []` (nessuna risalita: la palla viene persa e
recuperata, sicurezza invariata), `raising` → `anticipate` dopo `contactGoal` invece di `raiseDuration`.

### Blend del tronco

Se una fase ha `blend`, il tronco interpola dall'inclinazione comandata **all'ingresso della fase**
(`GestureState.fromLean`, acquisita a ogni cambio di fase) verso l'intenzione `body.trunk`. Prima di
KDP-71 l'acquisizione avveniva solo entrando in fasi `toRest`/`toReady` (logica delle braccia): un
blend in `rest` o `contact` partiva da una posa obsoleta, con salto del riferimento lombare. Le
braccia restano interpolate solo in `toRest`/`toReady` (le altre intenzioni delle mani non hanno
interpolazione dalla posa d'ingresso). La revisione non può trasformare contatti fisici
in animazioni della palla: la definizione descrive solo intenzioni del corpo e limiti di interazione;
il pallone resta mosso dal solver (contatti, vincolo di presa dopo contatto reale, assistenza
limitata solo nelle fasi che la ammettono).

## Stato per atleta e reset

La definizione è condivisa e immutabile (`deepFreeze`). Lo stato dell'esecuzione (piano di
contatto, sincronizzazione, pose di transizione, stime misurate) è un `GestureState` per
controllore; `reset()` lo sostituisce con uno nuovo (`createGestureState()`). Correzione inclusa:
prima del refactoring il reset non azzerava la velocità stimata delle spalle; ora il reset è
completo e il test verifica che la simulazione dopo un reset ripeta esattamente una partita nuova.

## Verifica del palleggio in salto (KDP-72)

- `tests/jump.test.ts` (13 test): profilo continuo (quota/velocità ai raccordi, stacco a `v0`, apice
  `g·T²/8`, accelerazione `-g` in volo, ammortizzazione); gambe; avvio del salto all'ingresso in
  `load` consumato dal controllore, sincronizzazione del caricamento tardivo, volo non interrotto da
  `legs: 'run'`, variante sul posto senza salto, reset a metà volo (stato del gesto iniziale e hash
  `qpos` identico a una partita nuova); nel solver: ogni contatto reale in volo (piedi staccati,
  bacino elevato di `contactLift`, |lombare| < 0,07 rad), presa mai fuori da contact/push, nessuna
  traslazione del bacino in volo (< 2 cm), nessun teletrasporto del pallone, mani sopra la testa
  in atterraggio, contatto < 0,15 s, errore d'apice < 0,25 m; ripetizioni ravvicinate (variante a
  palla bassa) senza discesa a riposo tra i contatti; variante con volo più lungo → elevazione
  misurata maggiore; squadra di 3 (salta solo il ricevitore, passaggi e ricezioni); palla
  irraggiungibile persa e recuperata, poi di nuovo contatti in volo.
- Test esistenti aggiornati alla nuova sequenza (statechart, storyboard, controllore, solver,
  recupero): stessi invarianti di sicurezza; dove il comportamento atteso è cambiato (es. braccia a
  riposo **oppure** mani alte in ogni volo, inseguimento misurato dalla posizione del rilancio) il
  test lo dichiara.

## Verifica dell'estrazione (KDP-70)

- **Comportamento preservato bit per bit**: hash SHA-256 di `qpos` (ogni 5 tick) e fase per
  quattro scenari deterministici, prima e dopo l'estrazione: singolo 12 s, palla resa
  irraggiungibile (`forceUnreachable`), squadra di 3 per 9 s, squadra di 2 con reset e pausa.
  Hash identici in tutti i casi.
- `tests/fundamentals.test.ts`: validità e immutabilità della definizione; attore reale
  (`createSimActor`) che consuma `initial` e avanzamenti modificati/rimossi/riordinati, con contatto,
  perdita e timeout prioritari; varianti non supportate rifiutate; blend del tronco da un ingresso
  inclinato in `rest`/`contact` (continuità; il test fallisce sul controllore precedente);
  simulazione completa con `initial: 'rest'` (nessuna perdita) e con `rest.advance = []` (perdite
  recuperate, nessun errore); adattatori; consumo da parte
  del controllore (tronco, posa di ricezione, presa/assistenza, corse di frenata e spinta);
  varianti che cambiano l'esecuzione nel solver (inclinazione misurata del tronco, tempi di
  risalita) senza perdere il pallone; isolamento tra atleti (nessun oggetto di stato in comune);
  reset deterministico.

## Evidenza video e limiti

Video (KDP-72): https://drive.google.com/uc?export=download&id=19m79GfxtKtSQrf60uW_qZIfhhGmItrvy
(240,42 s, 1920×1080, 25 fps; il filmato comprende più esercizi). Fotogrammi esaminati: 53,92–55,16 s
(32 fotogrammi consecutivi, ritaglio attorno all'atleta) più le osservazioni dell'Architect
([evidenza video](/KDP/issues/KDP-69#document-video-evidence)).

### Mappatura osservazioni → implementazione

| Osservazione (fotogrammi, ±0,04 s) | Implementazione | Natura del valore |
| --- | --- | --- |
| 53,92–54,08: ginocchia flesse, mani che salgono sopra la fronte | fase `load`: gambe `load` (discesa a `-loadDepth`), mani `toReady` solidali con il corpo, avviata da `jumpSoon` | stacco ~54,12 osservato; l'accosciata è già presente a 53,92, quindi l'inizio della discesa non è osservato: `loadDuration` 0,40 s e `loadDepth` 0,10 m sono **calibrazione** vincolata dalla fisica (discesa con accelerazione < g) |
| 54,12–54,44: fase aerea, tronco prevalentemente verticale, braccia alte in estensione | stacco a fine `load`; `anticipate`/`contact`/`push`/`release` con gambe `air`, tronco `aerial`; contatto prima dell'apice | `airTime` 0,32 s ≈ finestra osservata; `aerialLean` 0,04 rad e `contactBeforeApex` 0,03 s **calibrazione** |
| ~54,3–54,4: pallone sulle mani, poi in salita | contatto reale nel solver in volo (presa solo dopo contatto), spinta, rilascio sulla velocità | durata del contatto **non misurata** (nel modello ~0,09–0,11 s, da `stroke`) |
| 54,52–54,76: atterraggio ammortizzato, mani ancora alte | fase `land`: mani `high`, profilo di ammortizzazione con velocità continua | `landDuration` 0,24 s ≈ finestra osservata; profondità derivata (~0,06 m) **non misurata** |
| 54,84–55,12: nuova ripetizione in salto (palla bassa) | `land → raising → load` o `land → load` senza abbassare le braccia (`restWindow` falso) | dipende dall'altezza del rilancio: con il target di default (~1,8 s di volo) le braccia scendono; con una variante a palla bassa (`target.headMultiple` 0,7, ~1 s tra i contatti) restano alte |
| Riduzione dell'inclinazione del tronco | `aerialLean` 0,04 rad al posto di `backLean` 0,18 rad (sul posto) | misurato nel solver al contatto: \|lombare\| < 0,07 rad (test); validate: inclinazione all'impatto ~2,7° (prima > 5° per criterio) |

Non misurati e non dichiarati come fedeli: angoli articolari, altezza del salto (l'elevazione deriva
dal tempo di volo stimato con `g·T²/8` ≈ 0,13 m), quota e velocità del pallone, durata del contatto,
periodo delle ripetizioni (nel video ~0,7 s; nel modello ≥ ~1 s perché caricamento + volo +
ammortizzazione durano ~0,96 s e il rilancio deve avere un volo compatibile). Il target del rilancio di
default **non** è stato abbassato: altezza del pallone nel video non misurata e target legato a
passaggi di squadra e validazioni.

### Limiti fisici

- Corpo cinematico assistito: lo slide `root_z` sostiene il bacino in volo (nessuna conservazione
  della quantità di moto del corpo, nessuna reazione dei piedi allo stacco); la traslazione
  orizzontale in volo è nulla per scelta (salto verticale osservato), non per balistica.
- Nel modello le braccia non si estendono completamente sopra la testa come nel video: la posa resta
  quella di ricezione del prototipo (`catchHeight`, `readyDrop`) traslata con il corpo.
- Transitori d'impatto all'atterraggio: oscillazioni del bacino di pochi millimetri (velocità
  orizzontali di picco ~0,4 m/s per pochi millisecondi), assorbite dagli attuatori PD.
- Sguardo: con il tronco verticale il collo del modello lavora al limite di estensione
  (`collo_flex` −0,90 rad); all'impatto il pallone è a ~16° dall'asse dello sguardo (prima < 15°
  grazie all'inclinazione della schiena). Criterio della validate portato a < 20° e dichiarato.
- Transizione dalla corsa al caricamento: nella prima parte della discesa i piedi seguono ancora il
  passo (anche staccati, se la corsa era in volo); spinta e ammortizzazione sono in appoggio (validate).
- Ripetizioni ravvicinate molto strette (volo del pallone < ~0,8 s) possono portare a contatti in
  accosciata o oltre il timeout: la palla viene persa e recuperata (sicurezza invariata).

### KDP-69 / KDP-71 (storico)

Il primo video (https://www.youtube.com/watch?v=GXxtYzTAVEg) non era accessibile: nessun valore di
KDP-69/KDP-71 ne deriva. KDP-71: stessi hash `qpos` prima/dopo la correzione su quattro scenari.

Altri limiti: solo la regione delle braccia con pallone libero e la fase iniziale sono compilate
dallo storyboard; gestione (`contact`/`push`/`release`) e recupero restano strutturali (eventi e
ordine validati; la destinazione delle uscite verso il pallone libero è configurabile). Non è un
interprete generico di storyboard.
