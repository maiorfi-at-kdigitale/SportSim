# Fondamentale palleggio: storyboard modulare (KDP-69 / KDP-70)

La descrizione del gesto (fasi, posture, posizionamento atleta/palla, meccanica del colpo, tempi)
non è più distribuita tra `SimulationConfig.juggle`, `SimulationConfig.athlete`, `JuggleController`,
`simMachine` e `postureFor`: vive in una **definizione tipizzata e immutabile** che il runtime
consuma realmente. La fisica (MuJoCo), l'orchestrazione (XState) e il rendering (Babylon.js) non
cambiano.

```
src/fundamentals/contract.ts   contratto generico: PhaseStep, intenzioni, avanzamento, varianti, validazione
src/fundamentals/palleggio.ts  PALLEGGIO: storyboard + parametri (unità SI), derivePalleggio()
src/fundamentals/adapters.ts   palleggio → guard della statechart, postura di locomozione, inseguimento
src/controller/gestureState.ts stato del gesto PER ATLETA (mai nella definizione)
src/controller/controller.ts   JuggleController: esegue la tavola della fase corrente
```

Direzione delle dipendenze: `controller`, `machine`, `sim` e `model/config` dipendono da
`fundamentals`; `fundamentals` non importa né controllore né statechart né solver (nessun ciclo).
La statechart non è più la fonte del tipo di fase: `JugglePhase = PalleggioPhase`.

## Storyboard

| Fase | Tronco | Locomozione | Mani | Transizione | Presa / assistenza | Avanzamento (in ordine di precedenza) |
| --- | --- | --- | --- | --- | --- | --- |
| `lowering` | eretto | `run` | `toRest` | `lowerDuration` | no | `catchSoon` → raising; durata `lowerDuration` → rest |
| `rest` | eretto | `run` | `rest` | — | no | `catchSoon` → raising |
| `raising` | ricezione | `receive` | `toReady` | `raiseDuration` | no | `standDown` → lowering; durata `raiseDuration` → anticipate |
| `anticipate` | ricezione | `receive` | `sync` | — | no | `standDown` → lowering; `handBall` → contact |
| `contact` | ricezione | `hold` | `carry` | — | sì / sì | `ballRisingNoContact` → lowering; `ballRising` → push |
| `push` | ricezione | `hold` | `carry` | — | sì / sì, rilascio sulla velocità | `releaseReady` → release; `noHandBall` → lowering |
| `release` | ricezione | `hold` | `separate` | — | no | `noHandBall` → lowering |
| `recover` | eretto | `run` | `toRest` | `lowerDuration` | no | `ballRespawned` → rest |

Le perdite del pallone (`ballLost`: a terra, mancato, contatto oltre `contactTimeout`) valgono in
ogni fase e portano a `recover`. Gli eventi del solver hanno sempre precedenza sui tempi nominali
(guard `calm` della statechart): un contatto reale o una perdita interrompono qualunque
transizione temporizzata.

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
| `createSimActor` → statechart | `palleggioMachineParams`: `contactTimeout`, `lowerDuration`, `raiseDuration`, `prepMargin`, soglia di pallone mancato |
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
negativi) viene rifiutata con un errore esplicito. La revisione non può trasformare contatti fisici
in animazioni della palla: la definizione descrive solo intenzioni del corpo e limiti di interazione;
il pallone resta mosso dal solver (contatti, vincolo di presa dopo contatto reale, assistenza
limitata solo nelle fasi che la ammettono).

## Stato per atleta e reset

La definizione è condivisa e immutabile (`deepFreeze`). Lo stato dell'esecuzione (piano di
contatto, sincronizzazione, pose di transizione, stime misurate) è un `GestureState` per
controllore; `reset()` lo sostituisce con uno nuovo (`createGestureState()`). Correzione inclusa:
prima del refactoring il reset non azzerava la velocità stimata delle spalle; ora il reset è
completo e il test verifica che la simulazione dopo un reset ripeta esattamente una partita nuova.

## Verifica dell'estrazione

- **Comportamento preservato bit per bit**: hash SHA-256 di `qpos` (ogni 5 tick) e fase per
  quattro scenari deterministici, prima e dopo l'estrazione: singolo 12 s, palla resa
  irraggiungibile (`forceUnreachable`), squadra di 3 per 9 s, squadra di 2 con reset e pausa.
  Hash identici in tutti i casi.
- `tests/fundamentals.test.ts`: validità e immutabilità della definizione; corrispondenza di ogni
  avanzamento dello storyboard con una transizione della statechart; adattatori; consumo da parte
  del controllore (tronco, posa di ricezione, presa/assistenza, corse di frenata e spinta);
  varianti che cambiano l'esecuzione nel solver (inclinazione misurata del tronco, tempi di
  risalita) senza perdere il pallone; isolamento tra atleti (nessun oggetto di stato in comune);
  reset deterministico.

## Evidenza video e limiti

Video di riferimento: https://www.youtube.com/watch?v=GXxtYzTAVEg — titolo verificato via oEmbed
«Progressione didattica per il palleggio in salto nella pallavolo» (Angolo Tecnico Allenatori
Pallavolo Fipav FVG). Il player richiede l'accesso: **nessun fotogramma è stato osservato** e
nessun tempo, angolo o postura della definizione deriva dal video. Tutti i valori sono quelli del
prototipo precedente (`PALLEGGIO.source` lo dichiara). La revisione del movimento sul video
(osservazioni con riferimenti temporali) è demandata e si applicherà come variante o modifica
della definizione.

Altri limiti: la statechart resta scritta a mano; la corrispondenza con lo storyboard è verificata
da test, non generata. Il titolo del video indica un palleggio in salto: il prototipo esegue un
palleggio sul posto (con corsa saltellata), e il salto non è modellato.
