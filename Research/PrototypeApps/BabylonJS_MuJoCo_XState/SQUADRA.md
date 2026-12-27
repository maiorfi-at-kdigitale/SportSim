# Squadra: più uomini in cerchio e passaggi casuali (KDP-67 / KDP-68)

Da questa versione il numero di uomini si cambia dall'interfaccia (da 1 a 6, anche durante
l'esecuzione). Gli uomini stanno su un cerchio, guardano il centro e si passano **un solo pallone
fisico**: a ogni rilancio il destinatario è estratto a caso fra tutti, lanciatore compreso, e il
rilancio è diretto davvero verso di lui. Riceve chi è più vicino al punto in cui la palla ricadrà;
gli altri restano in formazione. Con un uomo il prototipo è quello di prima, identico bit per bit
(validazione di 60 s confrontata con `diff`, vedi `VALIDATION.md`).

Indice: [regole](#regole) · [architettura](#architettura) · [cambio del numero di uomini](#cambio-del-numero-di-uomini) ·
[interfaccia e scena](#interfaccia-e-scena) · [parametri](#parametri) · [verifiche](#verifiche) · [limiti](#limiti)

## Regole

**Formazione.** Per N uomini il cerchio ha circonferenza ≈ 5 m × N, quindi raggio
R = 5·N / (2π) (N = 2: 1,59 m; 3: 2,39 m; 4: 3,18 m; 5: 3,98 m; 6: 4,77 m). I posti sono
equispaziati; l'uomo 1 sta in (−R, 0) e guarda verso +X come l'atleta della modalità singola, gli
altri seguono in senso antiorario. Ogni uomo guarda esattamente il centro (yaw = direzione posto →
centro). Ogni aggiunta o riduzione ricalcola i posti di tutti (`src/sim/formation.ts`).

- **N = 1**: un cerchio di un solo punto non ha un centro da guardare. L'unico uomo sta nell'origine
  rivolto verso +X, cioè nella posa della modalità singola, e si comporta esattamente come prima.
- **Valori non validi**: `normalizePlayerCount` arrotonda all'intero più vicino e limita a [1, 6];
  i valori non numerici (testo, vuoto, NaN, ±∞) lasciano invariato il numero corrente. L'interfaccia
  rifiuta il campo vuoto con un messaggio d'errore (`role=alert`) e segnala quando ha arrotondato o
  limitato il valore.

**Destinatario e ricevitore** sono concetti distinti (`src/sim/passing.ts`):

- il **destinatario** è estratto al primo contatto di ogni ciclo (inizio della gestione del pallone)
  con distribuzione uniforme fra **tutti** gli uomini, lanciatore incluso (autopassaggio). Il
  controllore del lanciatore riceve il punto di ricezione del destinatario **nel suo posto in
  formazione** (`JuggleController.throwTarget`) e il riferimento orizzontale del rilancio converge lì,
  invece che sul proprio punto ideale. La traiettoria è quindi realmente diretta al destinatario: è
  la spinta delle mani in presa, con la stessa assistenza orizzontale limitata (≤ 40 N, solo in
  contatto/spinta) del palleggio singolo, a dare al pallone la velocità orizzontale. Nessuna posizione
  del pallone viene mai scritta per simulare un passaggio. L'estrazione usa mulberry32 con seme fisso
  (`PASS_SEED`), ri-inizializzato al reset; nei test si inietta un RNG (`SimulationOptions.random`);
- il **ricevitore** (intercettore) è l'unico uomo che interviene sulla palla in volo: quello il cui
  punto ideale di ricezione corrente è più vicino al **punto di ricaduta stimato** (previsione
  balistica alla quota di presa). Spareggio deterministico: a pari distanza (entro 1e-9 m) vince
  l'identità più bassa. Isteresi di 0,5 m (`INTERCEPTOR_MARGIN`): il ricevitore cambia solo se un
  altro è più vicino di almeno 0,5 m, e non cambia più quando ha già le braccia in risalita o in
  ricezione. Con la palla in mano il ricevitore è chi la gestisce; con la palla persa non c'è
  ricevitore. Di norma ricevitore e destinatario coincidono; non coincidono se il rilancio devia
  (deriva casuale, urti), se il passaggio è troppo lungo (vedi «Passaggi lunghi») o se la formazione
  è cambiata durante il volo.

**Esclusività.** Solo il ricevitore (o chi ha già la palla in mano) può avviare la gestione del
pallone: per gli altri il contatto mani-pallone resta un urto fisico (il pallone rimbalza) ma non
arriva alla loro macchina a stati come contatto. Il vincolo di presa è uno per uomo nel modello, ma
`PhysicsEngine.setGrip(true, i)` rifiuta l'attivazione se un altro uomo tiene già il pallone (presa
esclusiva); l'assistenza orizzontale è quella del solo uomo in presa. I contatori
`exclusivityViolations` (più di un uomo in gestione) e `gripRefusals` (prese rifiutate) restano a 0
in tutti i test e le prove.

**Chi non riceve** mantiene o recupera la formazione: intenzione `goTo` verso il proprio posto con
orientamento fisso verso il centro (stesso modulo di moto e stessi limiti della locomozione), braccia
a riposo nell'oscillazione della corsa. Il ricevitore usa l'inseguimento di prima
(`planIntercept`), il lanciatore dopo il rilascio torna al proprio posto. In modalità manuale l'uomo
selezionato esegue i comandi dell'interfaccia e non segue né palla né formazione.

**Passaggi lunghi.** Le mani reggono una spinta orizzontale fino a circa 4 m/s: con ~5 m/s la forza
nella presa supera il limite di 400 N e la presa si scioglie (misurato, vedi `VALIDATION.md`). Il volo
dura ≈ 1,6 s alla quota nominale, quindi un passaggio di 9,5 m (diametro con 6 uomini) richiederebbe
~5,8 m/s. Regola nel controllore (`makePlan`): se la velocità orizzontale necessaria supera
`team.maxPassSpeed` (3,6 m/s) il rilancio viene **alzato** quanto basta (al più fino a
`team.maxPassApex` = 6,4 m, cioè target nominale + scostamento massimo già previsto) per allungare il
volo; se nemmeno così basta la velocità è limitata a 3,6 m/s e il pallone ricade prima del
destinatario, dove lo prende il più vicino (o va perso e viene sostituito). La quota alzata è quella
registrata come target del ciclo.

**Palla persa e nuova palla.** Ogni uomo ha la propria macchina a stati e passa al recupero quando la
palla è persa per lui (a terra, o sotto la quota minima senza che nessuno la tenga: osservazione
`ballHeld`). La perdita è contata una sola volta per generazione. La nuova palla compare quando tutti
gli uomini in recupero sono arrivati a `respawn` (nessuno è ancora in `dropping` o `grounded`), sopra
il punto di ricezione in formazione di un destinatario estratto, e `BALL_RESPAWNED` va a tutti.

## Architettura

```
src/model/team.ts         modello MJCF di squadra generato da athlete.xml (prefissi u{k}_, N=1 invariato)
src/sim/formation.ts      cerchio, posti e orientamenti, normalizzazione di N (funzioni pure)
src/sim/passing.ts        RNG, estrazione del destinatario, scelta del ricevitore (funzioni pure)
src/sim/player.ts         Player: un uomo (attore XState, controllore, IK, root, moto, registro transizioni)
src/sim/simulation.ts     Simulation: coordinatore della squadra, unico solver, ciclo di vita del pallone
src/physics/engine.ts     atleti risolti per prefisso, contatti mani-pallone per atleta, presa esclusiva, adoptState
src/ik/bodyIK.ts          BodyIK(engine, prefix): giunti, coppie di segmenti e nodi del solo atleta servito
src/machine/simMachine.ts osservazioni facoltative `standDown` e `ballHeld` (assenti nella modalità singola)
src/view/sceneView.ts     setEngine (ricostruzione delle mesh), setTeam (ruoli e posti), maglie colorate
```

**Un solo solver, un solo pallone.** Tutti gli uomini sono nello stesso modello MuJoCo: il blocco
dell'atleta di `athlete.xml` è replicato con un prefisso per identità (uomo 1 senza prefisso, uomo k
con `u{k}_`), insieme a esclusioni di contatto, coppia mano-mano, tendine e vincolo di presa (palmi
dell'uomo + centro del pallone condiviso) e attuatori. Pallone attivo e deposito dei palloni a terra
non sono replicati. Gli uomini collidono tra loro con gli stessi filtri dei segmenti del corpo. Le
guide orizzontali del root passano da ±5,5 m a ±40 m (il cerchio è più largo), pavimento e memoria
del solver crescono con N. Per N = 1 il testo del modello è identico all'originale.

**Stato per uomo, nessuna condivisione.** `Player` contiene attore XState, `JuggleController`,
`BodyIK` con i risolutori di braccia e sguardo, adattatore del root, `BodyMotionController`,
intenzione manuale, piano d'inseguimento, postura, piedi e disturbo di presa. Ogni uomo ha anche la
propria sequenza di quote target e di derive (semi distinti; l'uomo 1 usa quelli originali). I nomi
usati dal controllore restano quelli dell'atleta singolo: `Player.actuate` li scrive sugli
attuatori, `BodyIK(engine, prefix)` espone giunti, attuatori e nodi senza prefisso e considera solo le
coppie di segmenti del proprio corpo. Il coordinatore possiede soltanto ciò che è unico: solver,
pallone, telemetria, ciclo di vita della palla, RNG, ruoli (lanciatore, destinatario, ricevitore) e i
contatori di squadra. Il ciclo fisico resta uno solo: un `tick` = osservazione per tutti → TICK a ogni
attore → perdita/nuova palla → estrazione del destinatario ai nuovi contatti → controllori →
locomozione per uomo → presa esclusiva e assistenza → `mj_step` → telemetria.

**Compatibilità.** `Simulation` conserva l'API della modalità singola: `controller`, `root`, `motion`,
`ik`, `axis`, `intercept`, `setLocomotionMode`, `setManualIntent`, `status()` si riferiscono all'uomo
selezionato (predefinito l'uomo 1), `actor` è l'attore dell'uomo 1 (stato dell'applicazione: tutti gli
attori ricevono gli stessi Avvia/Pausa/Reset). Il costruttore accetta un quinto argomento facoltativo
`{ players, random, passSeed }`. `status()` aggiunge `playerCount`, `formationRadius`,
`selectedPlayer`, `interceptor`, `destination`, `thrower`, `holder`, `landingPoint`, i conteggi dei
passaggi e `players[]` (posa, posto, distanza dal posto, fase e regioni della propria macchina,
intenzione, ruoli). Telemetria: campioni, transizioni e cicli hanno i campi `player`, `thrower`,
`destination`, `receiver` solo con più uomini; eventi del pallone `pass` e `formation`.

## Cambio del numero di uomini

`Simulation.setPlayerCount(valore)` (e `AppRuntime.setPlayerCount`) normalizza il valore, aggiunge o
toglie gli uomini con identità più alta e ricompila il modello con il nuovo numero di atleti:

- **prima dell'avvio** (o dopo un arresto): tutti vengono collocati direttamente in formazione, come
  dopo un reset;
- **in esecuzione o in pausa**: `PhysicsEngine.adoptState` copia nel nuovo modello, per nome, lo stato
  di tutto ciò che esiste in entrambi (posizioni e velocità dei giunti di chi resta e del pallone,
  `ctrl`, deposito dei palloni a terra con il loro stato, presa di chi tiene il pallone, tempo e
  tick). Chi resta mantiene attore, controllore e moto (stessa identità, stessa fase) e raggiunge il
  nuovo posto camminando; IK e adattatore del root si ricostruiscono sul nuovo modello (le partenze a
  caldo dell'IK ripartono). I nuovi uomini compaiono fermi **fuori dal cerchio**, sulla retta centro →
  posto, alla prima distanza ≥ 1,2 m da tutti gli altri, ed entrano nello stato della squadra (in pausa
  restano in pausa e riprendono con gli altri);
- **uomo tolto che teneva il pallone** (lanciatore in presa): il suo vincolo non esiste più, la presa
  si scioglie e il pallone prosegue libero; il ciclo prosegue come volo e il ricevitore viene scelto
  fra chi resta (o la palla è persa e sostituita). **Destinatario o ricevitore tolti**: i ruoli sono
  ricalcolati al tick successivo, il rilancio già in volo resta quello fisico;
- **uomo selezionato tolto**: torna selezionato l'uomo 1;
- **risorse**: gli attori degli uomini tolti sono fermati, la loro IK (MjData di lavoro) e il vecchio
  modello sono liberati; la scena ricostruisce le mesh dei corpi dal nuovo modello (pavimento, texture
  già cotte e camera restano). Il ciclo di frame resta uno solo (`activeLoops = 1`, verificato nei test
  e nel browser).

Il **Reset** riporta tutti in formazione con lo stesso numero di uomini.

## Interfaccia e scena

Pannello **Squadra**: campo numerico «Numero di uomini» (1–6, conferma con Invio o uscendo dal campo)
con pulsanti − / + (etichette accessibili «Togli un uomo» / «Aggiungi un uomo», disabilitati ai
limiti), messaggio di esito in una regione `status` (errore in `alert`), selettore «Uomo selezionato»
(HUD, telecamera che segue e comandi manuali si riferiscono a lui). Con più uomini il pannello **Ruoli
nella squadra** mostra raggio del cerchio, ultimo rilancio (lanciatore → destinatario), ricevitore
della palla in volo, rilanci / verso altri / ricevuti dal destinatario e una tabella (con intestazioni
di riga e colonna) con, per ogni uomo, colore della maglia, ruolo in testo, fase delle braccia e
distanza dal posto. L'HUD «Locomozione e pallone» diventa «… — uomo k».

Nella scena ogni uomo ha la maglia del suo colore (uomo 1 bianca) con il suo numero in bianco contornato di nero, un anello a terra per
il ruolo (viola = palla in mano, verde = ricevitore, arancio = destinatario estratto, grigio = in
formazione), un anello blu esterno se selezionato, la freccia dell'orientamento e una croce grigia sul
proprio posto in formazione. Asse tratteggiato, anelli di quota e marcatori dell'inseguimento seguono
il ricevitore. Cambiando N la camera reinquadra il cerchio. Il colore non è mai l'unico veicolo
d'informazione: ruoli e numeri sono anche in testo nella tabella.

## Parametri

| Parametro | Valore | Dove |
| --- | --- | --- |
| Arco di circonferenza per uomo | 5 m | `SLOT_ARC` (`sim/formation.ts`) |
| Uomini | 1–6 | `MIN_PLAYERS`, `MAX_PLAYERS` |
| Seme dei destinatari | 20261219 | `PASS_SEED` (`sim/simulation.ts`) |
| Isteresi del ricevitore | 0,5 m | `INTERCEPTOR_MARGIN` |
| Distanza minima alla comparsa | 1,2 m | `SPAWN_CLEARANCE` |
| Velocità orizzontale massima del passaggio | 3,6 m/s | `team.maxPassSpeed` (`model/config.ts`) |
| Quota massima del passaggio alzato | 6,4 m | `team.maxPassApex` |
| Escursione del root nel modello di squadra | ±40 m | `TEAM_ROOT_RANGE` (`model/team.ts`) |

## Verifiche

- `tests/team.test.ts` (16 test, solver reale dove serve): geometria e orientamento del cerchio per
  N = 2…6, N = 1, normalizzazione dei valori non validi; estrazione uniforme e riproducibile del
  destinatario con RNG controllato, lanciatore incluso; ricevitore più vicino, spareggi, isteresi;
  modello di squadra (un solo pallone, atleti replicati, N = 1 invariato) e presa esclusiva; con 4
  uomini: collocazione iniziale, oggetti con stato mai condivisi, un solo inseguitore e un solo uomo in
  gestione a ogni tick, braccia alzate solo dal ricevitore, gli altri in formazione, fasi diverse nello
  stesso tick; con 3 uomini: ricezioni e rilanci fra uomini diversi, destinatario = ricevitore in oltre
  l'80 % dei casi, errore orizzontale alla ricezione < 15 cm, spostamento del pallone per tick < 2 cm
  (mai teletrasportato); RNG fisso: solo autopassaggi o sempre verso l'uomo 1; aggiunta in esecuzione
  (stato conservato, nuovi uomini fuori dal cerchio, tutti al nuovo posto), riduzione togliendo chi ha
  la palla in presa, cambio in pausa, valori non validi, ritorno a N = 1, reset, dispose; runtime con
  un solo ciclo di frame.
- `tests/machine.test.ts`: `standDown` (braccia giù e nessuna risalita per chi non riceve, risalita
  appena diventa ricevitore) e `ballHeld` (palla bassa in mano a un altro non è persa).
- Validazione lunga della modalità singola (`npm run validate`): risultati identici a prima.
- Prove di squadra di 60 s simulati e smoke test nel browser (`npm run smoke:team`): esiti in
  `VALIDATION.md`.

## Limiti

- **Tempo reale**: il tick cresce con N (Node 24: 0,31 ms con 2 uomini, 0,46 ms con 4, 0,62 ms con 6;
  1 uomo 0,18 ms). Nel browser, dove il tick costa di più, con 5–6 uomini la fisica può non stare nel
  tempo reale: l'accumulatore a passo fisso scarta il tempo in eccesso (la scena rallenta, `dt` non
  cambia). Per questo, e per i passaggi lunghi, il massimo è 6.
- **Passaggi lunghi con 6 uomini**: i passaggi lungo il diametro (9,5 m) restano oltre ciò che mani e
  presa riescono a lanciare anche alzando il rilancio; in 60 s simulati il 72 % dei rilanci arriva al
  destinatario (con 2–5 uomini 89–97 %) e alcune palle vanno perse (poi sostituite). Il limite di forza
  della presa (400 N) e la frenata in ricezione non sono stati modificati.
- **Comparsa dei nuovi uomini**: compaiono fermi fuori dal cerchio (non entrano camminando da fuori
  scena); è l'unico punto in cui un corpo viene collocato, come al reset.
- **Ricostruzione del modello**: cambiare N ricompila il modello MuJoCo (decine di ms) e ricostruisce
  le mesh della scena; la cinematica inversa riparte senza partenze a caldo.
- Valgono tutti i limiti della modalità singola (stabilizzazione assistita del bacino, presa e
  assistenza dichiarate, nessun equilibrio libero).
