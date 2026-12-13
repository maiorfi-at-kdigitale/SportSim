# Stack JavaScript per un simulatore sportivo multisport

Data della ricerca: **13 dicembre 2026**. Destinazione: SportSim.

## 1. Esito della ricerca

Per il requisito descritto non basta scegliere un motore grafico: servono **dinamica articolata, controllo motorio, sequenze di abilità e regole sportive**. Nessuno dei candidati esaminati offre già un atleta completo capace di apprendere ed eseguire qualunque sport con muscoli fisiologicamente calibrati.

La raccomandazione architetturale è condizionata al significato attribuito a «muscoli»:

- **Muscoli come generatori espliciti di forza, con tendini e attivazione:** prima scelta da prototipare **MuJoCo tramite `@mujoco/mujoco` + Three.js + XState**. È il percorso più aderente al requisito biomeccanico, ma richiede competenze di modellazione e controllo e verifica dei binding web.
- **Forza, agilità e fatica come parametri di gameplay:** prima scelta da prototipare **Three.js + Rapier + XState**, con animazioni, IK e controllo fisico sviluppati nel dominio SportSim.
- **Priorità alla rapidità di costruzione di un gioco 3D integrato:** **Babylon.js + Havok + XState**, accettando un maggiore legame con le astrazioni del motore.

Queste sono valutazioni progettuali, non risultati di benchmark. Le capacità documentate e le fonti sono riportate nelle sezioni successive. Non è stata eseguita una simulazione comparativa né selezionata una versione definitiva da installare.

## 2. Perimetro, ipotesi e criteri

Si assume un prodotto **3D nel browser**, scritto in TypeScript, con possibilità futura di esecuzione senza rendering per test, replay o server. Si includono motori C++/Rust esposti a JavaScript via WebAssembly: escluderli eliminerebbe alcuni dei candidati più pertinenti. Un backend scientifico non JavaScript è trattato come alternativa, non come requisito.

Le fonti sono documentazione e repository ufficiali consultati alla data indicata. «Principali» indica una selezione rappresentativa per funzionalità ed ecosistema, non una classifica statistica per download o stelle. Le pagine correnti e i branch predefiniti sono modificabili: prima dell'implementazione occorre fissare versioni, hash WASM e licenze delle dipendenze effettivamente distribuite. Non si deducono prestazioni o stato di manutenzione dal solo numero di stelle.

| Criterio | Perché conta nel multisport |
| --- | --- |
| Articolazioni, limiti, motori e contatti | Gomito, spalla, anca e presa non hanno gli stessi gradi di libertà; una catena deve restare stabile sotto carico. |
| Modello muscolare | Un motore articolare che impone una coppia non equivale a muscoli antagonisti con dinamica di attivazione. |
| Controllo e concatenazione | Corsa, arresto, salto, impatto e recupero devono raccordarsi rispettando stato fisico e contatti. |
| Collisioni rapide | Palle, racchette e piedi possono attraversarsi tra due passi discreti; CCD e sottopassi vanno verificati. |
| Scalabilità | Un atleta composto da segmenti fisici costa più di una capsula; contano numero di corpi, vincoli e contatti simultanei. |
| Riproducibilità | Replay, regressioni e multiplayer richiedono tempo controllato, input ordinati e versioni fissate. |
| Integrazione e manutenzione | API TypeScript, gestione memoria WASM, debug, asset e distribuzione incidono sul costo reale. |

### Quattro livelli da non confondere

1. **Animazione scheletrica:** riproduce pose e clip; il movimento può essere esteticamente corretto senza essere prodotto da forze.
2. **Cinematica inversa (IK):** cerca angoli articolari per raggiungere un bersaglio, per esempio una mano sul pallone. Da sola non garantisce equilibrio, forza sufficiente o assenza di collisioni.
3. **Dinamica articolata:** integra masse, inerzie, coppie, vincoli e contatti. Un ragdoll passivo cade; un ragdoll attivo necessita di un controllore.
4. **Modello muscoloscheletrico:** aggiunge muscoli, tendini, attivazione e parametri calibrati. Anche qui coordinazione sportiva, fatica e abilità non emergono automaticamente.

Questa distinzione è la chiave di lettura del confronto, non una promessa di accuratezza scientifica.

## 3. Motori grafici e framework

| Tecnologia | Pro per SportSim | Contro e lavoro necessario | Impiego consigliato e fonti |
| --- | --- | --- | --- |
| **Three.js** (`three`, MIT) | Rendering 3D componibile; permette di mantenere indipendente il nucleo della simulazione. `AnimationMixer` gestisce animazioni e l'addon `CCDIKSolver` risolve catene IK su mesh scheletriche. | Non fornisce un sistema sportivo o un motore fisico completo. Mapping ossa/corpi, blend tra fisica e clip, asset pipeline e strumenti di authoring richiedono integrazione. | Prima scelta per un laboratorio di simulazione personalizzato. [Repository](https://github.com/mrdoob/three.js), [AnimationMixer](https://threejs.org/docs/pages/AnimationMixer.html), [CCDIKSolver](https://threejs.org/docs/pages/CCDIKSolver.html). |
| **Babylon.js** (`@babylonjs/core`, Apache-2.0) | Motore con scena, animazione, strumenti di debug e integrazione Havok. Il sistema ragdoll associa forme e vincoli alle ossa. | Le forme del ragdoll richiedono configurazione; la documentazione non prevede dimensionamento automatico. Il ragdoll non implementa da solo locomozione attiva o muscoli. | Ottimo candidato per un primo gioco 3D integrato. [Repository](https://github.com/BabylonJS/Babylon.js), [funzionalità](https://www.babylonjs.com/specifications/), [ragdoll](https://doc.babylonjs.com/features/featuresDeepDive/physics/ragdolls). |
| **PlayCanvas** (`playcanvas`, MIT per il motore) | Motore web e workflow con editor; fisica Ammo.js attraverso componenti. Utile quando la costruzione collaborativa delle scene è centrale. | Occorre distinguere motore open source e servizio editor. La pagina fisica indica il componente joint come alpha: verificare le funzionalità esposte prima di adottarlo per un corpo articolato complesso. | Alternativa se prevalgono esigenze di produzione visuale. [Motore](https://github.com/playcanvas/engine), [integrazione fisica](https://developer.playcanvas.com/user-manual/physics/). |
| **Phaser** | Framework adatto a giochi 2D; integrazione documentata di Arcade Physics e Matter. Riduce il lavoro per minigiochi sportivi a vista laterale. | Il modello 2D non rappresenta tutte le rotazioni e interazioni spaziali richieste. Arcade e Matter sono sistemi distinti; non vanno considerati intercambiabili per corpi articolati. | Prototipo didattico 2D, non candidato principale per il requisito 3D. [Documentazione fisica](https://docs.phaser.io/phaser/concepts/physics). |
| **PixiJS** | Buona opzione per interfacce e visualizzazioni; il sito corrente presenta anche un'offerta 3D, oltre all'ecosistema 2D. | Il rendering non risolve dinamica articolata e controllo motorio. La presenza del 3D non dimostra equivalenza con uno stack completo per atleti fisici. | HUD, editor di sequenze e viste tattiche; valutazione separata per il nuovo 3D. [Sito ufficiale](https://pixijs.com/). |

**React Three Fiber / React Three Rapier:** opportuni se l'applicazione usa React e servono componenti dichiarativi. `@react-three/rapier` integra Rapier nell'ecosistema React Three Fiber; non è un motore fisico alternativo. Per scelta progettuale, manterrei il tick fisico fuori dagli aggiornamenti di stato React ad alta frequenza. [Repository e requisiti di compatibilità](https://github.com/pmndrs/react-three-rapier).

## 4. Motori fisici utilizzabili da JavaScript

| Tecnologia | Pro | Contro e limiti rispetto al requisito | Valutazione |
| --- | --- | --- | --- |
| **Rapier** (`@dimforge/rapier3d`, Rust/WASM, Apache-2.0) | API JS/TS, corpi rigidi, articolazioni, CCD e snapshot. La documentazione distingue vincoli a impulsi e multibody; utile per separare catene anatomiche e prese temporanee. | Limiti e motori vanno verificati sul tipo di giunto e sulla versione scelta. Muscoli, equilibrio e abilità sportive restano codice di dominio. Le catene chiuse e i contatti richiedono attenzione numerica. | Preferito per il percorso gioco modulare. [Guida](https://rapier.rs/docs/), [articolazioni](https://rapier.rs/docs/user_guides/javascript/joints/), [formulazioni dei vincoli](https://rapier.rs/docs/user_guides/javascript/joint_constraints/), [CCD](https://rapier.rs/docs/user_guides/javascript/rigid_bodies/), [licenza](https://github.com/dimforge/rapier.js/blob/master/LICENSE). |
| **Havok for the Web** (`@babylonjs/havok`, WASM) | Integrazione ufficiale con Babylon.js; percorso coerente per oggetti, personaggi e ragdoll nello stesso ambiente. | Distribuzione del runtime, non disponibilità dell'intero sorgente del solver Havok. Le funzionalità dell'SDK nativo non sono automaticamente esposte nel plugin web. Nessun atleta muscolare pronto. | Preferito insieme a Babylon.js. Il pacchetto web è dichiarato **MIT**: non va confuso con condizioni commerciali di altri prodotti Havok. [Runtime](https://github.com/BabylonJS/havok), [documentazione e licenza web](https://github.com/BabylonJS/Documentation/blob/master/content/features/featuresDeepDive/physics/v2/usingHavok.md). |
| **Ammo.js / Bullet** (Emscripten) | Port di un motore fisico generalista; integrazione PlayCanvas già disponibile. Consente accesso a un'API vicina a Bullet e configurazioni fisiche avanzate quando esposte. | API di derivazione C++, lifecycle degli oggetti e gestione del binding più impegnativi. Solo ciò che è incluso in `ammo.idl` è disponibile: non assumere copertura completa di Bullet, inclusi specifici vincoli o deformabili. | Valido con esperienza Bullet o necessità già verificate nel binding. Eviterei di scegliere un pacchetto npm omonimo senza confrontarlo con la distribuzione upstream. [Repository e limiti API](https://github.com/kripken/ammo.js). |
| **JoltPhysics.js** (`jolt-physics`, Emscripten) | Port con API ampia, varianti WASM e build multithread. Candidato interessante per scene di gioco con numerosi oggetti e corpi articolati. | L'API segue C++; la copertura effettiva va verificata in `JoltJS.idl`. Setup WASM, memoria e threading aggiungono lavoro. Le prestazioni del motore nativo non sono un benchmark browser. | Challenger di Rapier nel prototipo, se il carico fisico diventa il collo di bottiglia. [Repository, entrypoint e binding](https://github.com/jrouwe/JoltPhysics.js). |
| **cannon-es** (`cannon-es`, MIT) | JavaScript/TypeScript, moduli ESM/CJS, debug accessibile senza attraversare un confine WASM. | Per questa ricerca non è verificata una copertura CCD e multibody equivalente ai candidati principali. Serve misurare stabilità di catene e collisioni veloci; semplicità di integrazione non implica sufficienza fisica. | Buono per prototipi semplici; non prima scelta per il corpo multisport. Il repository lo descrive come fork mantenuto di cannon.js, senza che ciò costituisca una garanzia sul ritmo futuro dei rilasci. [Repository](https://github.com/pmndrs/cannon-es). |
| **Matter.js** (`matter-js`) | Fisica 2D con corpi composti, attrito, restituzione e vincoli; accessibile per prove di meccanica e ragdoll planari. | Nessun grado di libertà fuori dal piano; non adatto a rappresentare integralmente un atleta 3D. | Utile per esperimenti ridotti o giochi sportivi 2D. [Funzionalità ufficiali](https://brm.io/matter-js/). |
| **Planck.js** (MIT) | Riscrittura JS/TS di Box2D, con API pensata per il web. Alternativa pertinente per meccanismi e interazioni 2D. | Il limite dimensionale resta; non va interpretato come un port completo delle versioni più recenti di Box2D senza verifica. | Confronto con Matter per un eventuale prodotto 2D. [Repository ufficiale](https://github.com/piqnt/planck.js). |

### Determinismo: una proprietà da delimitare

Rapier documenta determinismo cross-platform per la versione WASM/JS **a parità di versione, condizioni iniziali, ordine di creazione/rimozione e numero di passi**. Le operazioni applicative che inizializzano i dati devono essere anch'esse deterministiche; la documentazione cita le funzioni trascendenti JavaScript come possibile fonte di divergenza. Non è quindi una garanzia automatica sull'intero gioco. [Condizioni ufficiali](https://rapier.rs/docs/user_guides/javascript/determinism/).

Per gli altri candidati questa ricerca non stabilisce un'identica garanzia end-to-end. La proposta è usare replay verificati e, se necessario, snapshot autorevoli; non scegliere il lockstep multiplayer sulla sola reputazione del solver.

## 5. Muscoli e biomeccanica: candidati specialistici

### MuJoCo — candidato principale se i muscoli sono un requisito effettivo

MuJoCo integra dinamica articolata, contatti e attuatori; la documentazione descrive trasmissioni, tendini e modelli muscolari. Offre quindi un punto di partenza più vicino alla domanda rispetto a un semplice ragdoll. Occorre comunque costruire o importare il modello anatomico, parametrizzarlo e realizzare il controllo coordinato. Il fatto che il solver supporti muscoli non certifica un modello sportivo né fornisce automaticamente fatica o abilità. [Modello computazionale](https://mujoco.readthedocs.io/en/stable/computation/index.html).

**Accesso JavaScript aggiornato:** esiste il pacchetto ufficiale **`@mujoco/mujoco`**, con binding JS/TS e WebAssembly mantenuti da Google DeepMind. Il README li segnala ancora come lavoro in corso; descrive build single-thread e multithread, quest'ultima con isolamento cross-origin. Non è corretto presentare MuJoCo come accessibile al browser soltanto tramite port comunitari. [Binding ufficiali](https://github.com/google-deepmind/mujoco/blob/main/wasm/README.md).

**Pro:** corrispondenza maggiore con muscoli e attuatori; possibile riuso del modello per esperimenti di controllo. **Contro:** complessità scientifica, asset fisici diversi da quelli grafici, gestione dei contatti e tuning, verifica della compatibilità browser e delle API richieste. Il motore principale è Apache-2.0; modelli e asset vanno valutati separatamente. [Repository](https://github.com/google-deepmind/mujoco).

Il progetto storico `zalo/mujoco_wasm` oggi si presenta come suite dimostrativa basata sui binding ufficiali: utile come esempio di visualizzazione, non come dipendenza canonica da preferire al pacchetto ufficiale. [Stato del progetto](https://github.com/zalo/mujoco_wasm).

### OpenSim — riferimento specialistico, esterno allo stack JavaScript

OpenSim offre librerie C++, strumenti per cinematica inversa e controllo muscolare, binding Python/Java e licenza Apache-2.0. È pertinente per preparazione e analisi di modelli muscoloscheletrici. **Pro:** strumenti mirati al dominio biomeccanico. **Contro:** non è un framework JavaScript pronto per il browser; integrazione tramite elaborazioni offline o servizio dedicato, con conversione esplicita di dati e modelli. Non assumere che un modello OpenSim sia importabile senza perdita in MuJoCo. [Repository e strumenti](https://github.com/opensim-org/opensim-core).

## 6. Coordinazione delle azioni e comportamento

| Strumento | Pro | Contro e confine corretto |
| --- | --- | --- |
| **XState** (`xstate`) | Statechart e attori JS/TS per fasi, guardie, interruzioni e azioni concorrenti. Utile per esprimere preparazione → esecuzione → recupero. | Non calcola traiettorie o forze. Nel progetto gli avanzamenti temporali devono dipendere dal clock di simulazione, evitando timer di parete nelle sequenze da riprodurre. [Documentazione](https://stately.ai/docs/xstate/v5). |
| **Yuka** (`yuka`, MIT) | Goal, steering, navigazione e percezione indipendenti dal renderer; utile per decisioni e posizionamento degli avversari. | Le intenzioni di movimento vanno tradotte in comandi fisicamente realizzabili: lo steering non è locomozione muscolare. [Repository](https://github.com/Mugen87/yuka). |
| **Colyseus** | Framework multiplayer Node.js per organizzare sessioni e sincronizzazione; possibile supporto futuro al server autorevole. | Non sostituisce solver, predizione e riconciliazione del corpo. La sincronizzazione di un'intera posa per atleta deve essere misurata; non è richiesta per il primo prototipo locale. [Documentazione](https://docs.colyseus.io/). |

Una libreria IK risolve il raggiungimento geometrico, una statechart governa l'ordine delle fasi, un controllore produce comandi ai motori o ai muscoli e il solver risolve la dinamica. La loro composizione è il nucleo da sviluppare.

## 7. Architettura proposta per SportSim

La seguente è una proposta progettuale indipendente dalle API di un singolo fornitore. Iniziare con moduli nello stesso progetto, evitando servizi separati finché non emergono esigenze di carico o collaborazione.

```mermaid
flowchart LR
    UI[Input e interfaccia] --> Intent[Intenzioni e decisioni]
    Intent --> Skills[Abilità e sequenze]
    Skills --> Control[Controllo motorio]
    Control --> Physics[Adapter fisico e solver]
    Physics --> Sense[Contatti e stato corporeo]
    Sense --> Skills
    Sense --> Rules[Regole dello sport]
    Rules --> Skills
    Physics --> View[Pose interpolate e rendering]
    Physics --> Replay[Snapshot e telemetria]
```

| Modulo / contesto | Responsabilità e dati posseduti |
| --- | --- |
| Corpo e capacità | Segmenti, massa, inerzia, articolazioni, limiti, attuatori, capacità e stato di fatica. Le proprietà anatomiche sono separate dalle ossa della mesh. |
| Abilità motorie | Definizioni versionate di abilità, fasi, prerequisiti, obiettivi, contatti richiesti e condizioni di riuscita/fallimento. |
| Simulazione fisica | Clock fisso, corpi, collisioni, vincoli temporanei, integrazione e snapshot. Un solo solver governa i corpi che interagiscono nello stesso mondo. |
| Regole sportive | Campo, attrezzi ammessi, punteggio, falli, squadre e ciclo della partita. Non ridefinisce la dinamica del corpo. |
| Presentazione | Asset, camera, interpolazione, animazioni e debug; non decide l'esito autorevole di un impatto. |
| Replay e diagnostica | Versioni, seed, input, tick, snapshot e misure degli errori. |

**Contratti suggeriti**, da definire in TypeScript e validare ai confini: `ActionIntent(actorId, skillId, target, tick, commandId)`, `ActuationCommand(actorId, jointTargets | muscleActivations, tick)`, `ContactEvent(bodyA, bodyB, point, normal, tick)` e `SkillOutcome(actorId, skillId, result, tick)`. Forze o impulsi di contatto sono campi opzionali legati alle capacità del binding, non dati da inventare se non esposti.

Persistenza proposta: `BodyDefinition`, `SkillDefinition` e `SportDefinition` in dati versionati con unità SI e convenzioni di coordinate esplicite. Il replay registra anche versione del solver, hash degli asset fisici, passo temporale e ordine degli input. L'adapter comune non deve nascondere funzionalità essenziali: attivazioni muscolari MuJoCo e target articolari Rapier sono capacità diverse, non sostituzioni trasparenti.

### Esempio: raccogliere, preparare e lanciare un pallone

1. La decisione seleziona bersaglio e abilità; la statechart verifica disponibilità della mano e compatibilità della postura.
2. Avvicinamento e raggiungimento producono target per il controllore; i contatti reali stabiliscono se la presa è riuscita.
3. La presa crea un vincolo temporaneo con una forza massima progettata. L'animazione non rende il pallone figlio della mano come unica rappresentazione fisica.
4. La preparazione coordina appoggio, tronco e braccio; target e attuazione rispettano limiti e capacità.
5. Il rilascio rimuove il vincolo al tick deciso e conserva lo stato dinamico maturato. Un eventuale impulso assistito di gameplay va dichiarato, misurato e non sommato accidentalmente a un impulso già prodotto dal contatto.
6. Il recupero può riuscire, perdere equilibrio o essere interrotto da un avversario. Le transizioni dipendono da stato e contatti, oltre che dal tempo.

Le stesse primitive possono sostenere un tiro a canestro, un lancio o una ricezione; calcio e tennis richiedono altre configurazioni di contatto, non soltanto animazioni diverse. Aerodinamica, effetto Magnus, deformazione di palloni/reti e caratteristiche delle superfici restano modelli espliciti da aggiungere quando necessari.

## 8. Confronto finale degli stack

Valutazione qualitativa rispetto a questa domanda; «alto» non significa capacità già implementata.

| Stack | Corpo con muscoli espliciti | Rapidità prototipo gioco | Libertà del nucleo simulativo | Rischio dominante |
| --- | --- | --- | --- | --- |
| Three.js + MuJoCo + XState | Alto potenziale | Medio-bassa | Alta | Controllo motorio, calibrazione e maturità delle API web richieste |
| Three.js + Rapier + XState | Da sviluppare; usare coppie come approssimazione | Media | Alta | Stabilità del corpo attivo e integrazione animazione/fisica |
| Babylon.js + Havok + XState | Da sviluppare | Alta per scena e ragdoll | Media | Passaggio da ragdoll a atleta controllato |
| PlayCanvas + Ammo.js | Da sviluppare | Alta per authoring visuale | Media | Copertura dei componenti e binding necessari |
| Three.js + JoltPhysics.js | Da sviluppare | Media | Alta | Costo d'integrazione e verifica della build web |
| Phaser + Matter / PixiJS + Planck | Solo modello planare semplificato | Alta per 2D | Non copre il requisito 3D | Perdita di movimenti e contatti fuori dal piano |

Per il testo attuale, che cita espressamente i muscoli, **MuJoCo merita il primo esperimento tecnico insieme a un baseline Rapier**. Se il requisito accetta muscoli astratti come coppie massime e fatica di gameplay, Rapier diventa la raccomandazione principale. Babylon.js/Havok è la scelta alternativa quando il costo di costruzione del gioco pesa più della separazione del solver.

## 9. Prove necessarie prima della scelta definitiva

Non si propone di costruire subito tutti gli sport. Le seguenti prove rendono confrontabili i candidati e restano lavoro futuro, non attività già eseguite in questa ricerca.

| Prova | Scenario | Misure e decisione |
| --- | --- | --- |
| Corpo minimo | Bacino, tronco, gambe e braccia; equilibrio, caduta e recupero | Errore dei vincoli, penetrazione, instabilità, capacità di controllare la posa. Eliminare lo stack che non espone gli attuatori necessari. |
| Muscolo o motore | Flessione del gomito con carico e target variabili | Risposta a forza/attivazione, saturazione, ripetibilità; verificare se il modello muscolare richiesto è rappresentabile. |
| Impatto veloce | Pallone contro piede o racchetta, diverse velocità e passi | Contatti mancati, penetrazione, velocità e spin dopo impatto. Confrontare CCD e sottopassi a parità di scena. |
| Presa e lancio | Una e due mani, rilascio e interruzione | Deriva della presa, discontinuità di velocità, successo della sequenza; stress su catene chiuse. |
| Due sport | Tiro con le mani e calcio con rincorsa | Riutilizzo delle primitive senza modificare il nucleo fisico per ogni sport. |
| Carico crescente | 1, 2 e 10 atleti con geometria fisica identica tra candidati | Tempo del tick p50/p95, frame time, memoria, inizializzazione WASM e dimensione distribuita. |
| Replay | Stesso scenario, input e versioni su browser/dispositivi scelti | Hash quando ha senso, altrimenti errori numerici e deriva. Documentare esattamente la garanzia ottenuta. |

Budget iniziale **proposto**, non misurato: rendering a 60 fps (16,7 ms/frame), simulazione a passo fisso 1/120 s da confrontare con 1/60 s. Scegliere un dispositivo desktop e uno mobile di riferimento prima di fissare soglie di accettazione. Per un caso semplice si può adottare come prima soglia sperimentale un tick p95 inferiore a 4 ms sul desktop scelto; modelli muscolari possono richiedere passi più piccoli e budget diversi. Non estendere questi numeri a ogni sport senza misure.

Responsabilità suggerite per un eventuale seguito: Backend/nucleo simulativo per clock, adapter e replay; Frontend per rig, rendering e visualizzazione di contatti/forze; Tester per scenari riproducibili e browser matrix; Security per caricamento asset/WASM e confini multiplayer. Questa ricerca non crea né assegna task di implementazione.

## 10. Vincoli non funzionali da incorporare

Le seguenti sono raccomandazioni di progetto:

- **Tempo e resilienza:** tick fisso e rendering interpolato; limite ai sottopassi per evitare accumulo incontrollato; rilevare NaN, vincoli divergenti e comandi non validi, salvando uno snapshot diagnostico.
- **Prestazioni:** provare la simulazione in Worker, ridurre allocazioni nel ciclo e misurare trasferimento delle pose. WASM non garantisce da solo velocità maggiore; il costo del binding conta.
- **Distribuzione:** fissare JS e WASM della stessa versione. Per MuJoCo multithread servono `SharedArrayBuffer` e isolamento cross-origin come da [README ufficiale](https://github.com/google-deepmind/mujoco/blob/main/wasm/README.md); provare il fallback single-thread e l'impatto sugli asset esterni.
- **Osservabilità:** correlare `simulationId`, `actorId` e `tick`; registrare durata dei passi, contatti, errore di posa e transizioni fallite. Campionare la telemetria per non alterare il carico misurato.
- **Sicurezza:** validare dimensioni e contenuti di modelli/asset, limitare complessità e costi di caricamento. Nel multiplayer validare intenzioni sul server, imporre rate limiting e deduplicare `commandId`; credenziali e segreti restano lato server in vault.
- **Licenze e supply chain:** verificare il pacchetto effettivamente fissato, dipendenze, modelli anatomici, mesh e motion capture. Le licenze riportate qui riguardano i componenti indicati; servizi hosted e contenuti possono avere condizioni distinte.

## 11. Decisioni ancora aperte

Sport iniziali, livello di accuratezza fisiologica, numero massimo di atleti, hardware minimo e necessità multiplayer non sono specificati. Non impediscono questa comparazione, ma determinano l'esito del prototipo. La decisione tecnica da formalizzare successivamente in un ADR è soprattutto **muscoli espliciti oppure controllo a coppie con capacità astratte**; scegliere prima il renderer non risolve questo punto.

La consegna attuale è una ricerca documentale con pro/contro e fonti primarie. Non comprende validazione biomeccanica, benchmark, installazione di dipendenze o implementazione del simulatore.
