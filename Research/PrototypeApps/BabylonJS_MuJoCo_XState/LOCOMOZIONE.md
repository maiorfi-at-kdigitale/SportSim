# Locomozione parametrica, inseguimento della palla e recupero

Estensione del prototipo Babylon.js (task KDP-65, specifica in KDP-64). La variante Three.js non è
stata modificata. L'atleta ora si sposta nel piano del suolo: insegue il punto in cui il pallone
arriverà alla quota di ricezione, perché ogni rilancio riceve una piccola deriva orizzontale casuale.
Se il pallone viene perso, cade fino al pavimento, ne compare uno nuovo dall'alto e il palleggio
riprende, senza fermare la simulazione e senza azzerare atleta, tempo o storico.

Il documento descrive i contratti riutilizzabili, i parametri con le unità, il ciclo di vita del
pallone, la verifica eseguita e i limiti. Gli esiti completi sono in [`VALIDATION.md`](VALIDATION.md)
(sezione «Locomozione e recupero») e nei file `validation/results.json`, `validation/locomotion.json`
e `validation/smoke.json`.

## 0. Postura reattiva, camminata a 360° e corsa orientata (KDP-75)

Sostituisce la «corsa saltellata sul posto» (fase di volo anche da fermi, piedi spostati con un
clamp laterale di 7 cm). Le sezioni seguenti restano valide per il modulo di moto generico; dove
descrivono il passo vecchio sono superate da questa.

### 0.1 Comportamento

| Velocità richiesta (dopo la politica) | Andatura | Orientamento | Appoggi |
| --- | --- | --- | --- |
| 0 | **attesa reattiva**: passi piccoli alternati sul posto (2,2 passi/s, piede alzato 4 cm), peso che passa da un piede all'altro, spostamento netto nullo; bacino 7 cm più basso e 2 cm dietro i piedi, busto +0,22 rad in avanti, braccia davanti e leggermente flesse | dell'intenzione | doppio appoggio (62 % della falcata per piede), **mai volo** |
| ≤ 4 km/h (1,11 m/s) | **camminata** in postura reattiva, direzione continua a 360° indipendente dallo sguardo (avanti, laterale, indietro, diagonali); 45° a destra visti dall'alto = −π/4 nel riferimento locale | dell'intenzione: **nessuno yaw imposto** verso la marcia | doppio appoggio (58 %, 52 % nei passi laterali), mai volo |
| > 4 km/h, corpo non allineato | **ri-orientamento** verso la direzione di viaggio (o il bersaglio), traslazione frenata: ≤ soglia·max(0,25; cos errore) | verso la direzione di viaggio | come la camminata |
| > 4 km/h, corpo allineato | **corsa** leggera in souplesse (2,8–3,2 passi/s) | verso la direzione di viaggio | appoggio singolo + **volo** |
| da corsa a ≤ soglia | **frenata** (decelerazione della politica), poi camminata/attesa e ritorno all'orientamento precedente la corsa (quello del fondamentale) | si continua a guardare dove si va finché la velocità supera la soglia | corsa finché la velocità realizzata è > soglia |

Le transizioni sono continue da ogni stato (attesa, camminata, rotazione, corsa, frenata,
palleggio/salto): fase integrata, pesi delle andature miscelati in 0,15–0,3 s, bersagli dei piedi a
velocità limitata, gambe del fondamentale (salto) miscelate come prima (`legBlend`).

### 0.2 Architettura

| Livello | File | Responsabilità |
| --- | --- | --- |
| Integratore generico (invariato nell'interfaccia) | `src/locomotion/planarMotion.ts` | riferimento con limiti; aggiunti solo `goTo.speed` (crociera facoltativa) e `cruiseSpeedFor` |
| Passo puro | `src/controller/stepping.ts` | cadenza, appoggio (`duty`), punto d'atterraggio, traiettoria d'oscillazione, quota e oscillazione laterale del bacino, IK della gamba dal piede nel mondo (suola piana, limite morbido d'estensione), braccia dell'andatura |
| **Stato locomotorio per atleta** | `src/controller/locomotionState.ts` (`AthleteLocomotion`, uno per `Player`) | intenzione → andatura e limiti (`plan`), fase/appoggi/postura (`advance`), osservazione per la statechart |
| Controllore del gesto | `src/controller/controller.ts` | usa i riferimenti di gambe e bacino dello stato locomotorio; compone postura e braccia con l'autorità del fondamentale |
| Coordinatore | `src/sim/simulation.ts`, `src/sim/player.ts` | per tick e per uomo: `advanceLocomotion` → controllore → statechart → `plan` → integratore → root (con l'oscillazione laterale del bacino) |

Nessuno stato condiviso fra atleti; pausa = nessuna chiamata (nulla cambia); `advance` e `update`
integrano una sola volta per tick; `Player.resetState` riporta l'attesa con i piedi dove sono.

### 0.3 Selezione dell'andatura, soglia, filtri e isteresi (espliciti)

- **Selezione** dalla velocità RICHIESTA dopo la politica (`plan`): `move` → `speed`; `goTo` → la
  crociera esplicita (`speed`, usata dall'inseguimento: la minima che arriva entro il 70 % del tempo
  all'impatto) oppure, senza crociera, la velocità di frenata `√(2·dec·d)`, che vale come intenzione
  di corsa solo oltre `minRunDistance` = 1 m (i piccoli riposizionamenti si camminano). Corsa se e
  solo se velocità richiesta **> soglia** (`walkRunThreshold` = 4/3,6 m/s): a 4 km/h esatti si cammina
  e il limite di velocità in camminata è la soglia stessa.
- **Nessuna banda d'isteresi sulla velocità** (violerebbe il comportamento a 4 km/h). Il rimbalzo è
  evitato da: (a) isteresi sull'**allineamento** (corsa ammessa sotto 0,25 rad di errore, persa sopra
  0,60 rad); (b) **ciclo di corsa** (volo) che entra quando la velocità realizzata (anticipata di 0,3 s)
  supera la soglia con la corsa richiesta e il corpo allineato, ed esce **solo al confine di passo**
  con velocità realizzata ≤ soglia; (c) **miscela continua** dei parametri (entrata in 0,15 s, uscita in
  0,3 s); (d) velocità che regola cadenza e postura a variazione limitata (6 m/s²).
- **Fase e appoggi seguono il moto realizzato**: la cadenza usa la velocità del riferimento integrato
  con i limiti (quello che il root insegue entro ~2 cm), non quella richiesta; la fase φ [passi] è
  **integrata** (`φ += cadenza·dt`), quindi non salta quando la cadenza cambia.
- **Direzione locale e rotazione**: in camminata il riferimento `local` resta vivo (la traslazione
  segue lo yaw istante per istante). Per la corsa la direzione locale è **agganciata** al mondo quando
  il comando grezzo cambia (non quando la postura impone temporaneamente l'arresto): ruotando verso
  la direzione di viaggio la direzione non si sposta, niente inseguimento circolare.
- **Ritorno all'orientamento**: con orientamento «mantieni» lo yaw di prima della corsa è
  ripristinato a velocità di camminata, solo quando il comando non chiede più di correre.

### 0.4 Appoggi ancorati, oscillazione e cadenza

- Ogni piede ha uno stato discreto: **appoggio** (caviglia ferma nel mondo nel punto d'atterraggio) o
  **oscillazione** (dal punto di stacco al punto d'atterraggio). Le gambe sono risolte con l'IK dalla
  posa MISURATA del bacino: il piede non segue il corpo; la FK delle gambe comandate ritrova
  l'appoggio entro 1e-6 m (test). Nessun clamp maschera lo slittamento: gli scarti imposti dai limiti
  d'escursione (`clamped`) sono restituiti, registrati in telemetria (`stanceClamp`) e misurati.
- **Punto d'atterraggio**: bacino estrapolato a metà del prossimo appoggio (velocità che converge verso
  quella desiderata con l'accelerazione corrente, yaw con la velocità di rotazione) più l'offset
  nominale del piede (±0,12 m, 0,02 m avanti; i piedi si allargano nei passi laterali per non
  incrociarsi), riportato nella zona raggiungibile rispetto al bacino previsto all'atterraggio; il
  bersaglio si sposta al più a 2 m/s (un cambio d'intenzione non fa saltare il piede in volo).
- **Oscillazione**: sollevamento 16·u²(1−u)², u = s^0,75 (picco al 40 %); traslazione tra il 10 % e il
  75 %, poi discesa verticale (atterraggio senza velocità orizzontale); in corsa la gamba libera segue
  il ciclo del video di riferimento (§0.4.1) e c'è la spinta di punta. Suola piana anche con anca ruotata/abdotta (`flatFootAnkle`); gamba mai tesa
  (estensione satura in modo morbido tra 0,78 e 0,812 m: niente singolarità dell'IK).
- **Cadenza** per escursioni raggiungibili: camminata 2,2–3,8 passi/s con escursione dell'appoggio
  v·2·duty/cadenza ≤ 0,44 m avanti, 0,36 m indietro, 0,30 m di lato (ellisse) e rotazione ≤ 0,8 rad per
  appoggio. **Accelerazioni**: la fase accelera fino a ×2,5 se il piede d'appoggio viene trascinato
  oltre l'escursione mentre l'altro è in volo; un piede d'appoggio oltre l'escursione con l'altro a
  terra si stacca in anticipo; all'avvio con moto laterale si stacca per primo il piede dal lato del
  moto (salto di fase di un passo nell'istante di doppio appoggio a oscillazione laterale nulla: gambe
  e quota del bacino invarianti).
- **Mai entrambi i piedi in oscillazione a piedi** (attesa, camminata, rotazione): un piede d'appoggio
  si stacca solo se l'altro è a terra, altrimenti l'appoggio si prolunga finché l'altro atterra. Alla
  ripresa dopo il salto (appoggi riancorati, fase ferma) uno stacco anticipato e uno a fine appoggio
  potevano cadere nello stesso tick: ~0,15 s di volo nel palleggio, ora escluso (test «ripresa della
  camminata dopo le gambe del fondamentale»). In corsa il volo resta parte del ciclo.
- **Bacino**: quota −crouch + oscillazione per passo (attesa 5 mm, camminata 1 cm); in corsa avvallamento
  in appoggio e parabola balistica in volo. Trasferimento del peso: oscillazione laterale ±1,2 cm
  (camminata ±1 cm, nulla in corsa e nel salto) sommata al riferimento del root, a media nulla.

### 0.4.1 Corsa dal video di riferimento (revisione del 20 dicembre 2026)

Riferimento: video di corsa lenta tecnica in vista laterale fornito dall'utente (9 s, 30 fps), con
fotogrammi estratti a 4 fps. Movimento osservato e riprodotto:

| Fase (avanzamento oscillazione s) | Video | Modello (`RUN_SWING` in `stepping.ts`) |
| --- | --- | --- |
| stacco (0) | anca estesa, ginocchio quasi teso, spinta di punta | anca −0,28 rad, ginocchio 0,5 rad, caviglia in flessione plantare |
| richiamo del tallone (0,3–0,45) | coscia quasi verticale, tibia orizzontale dietro, piede all'altezza del ginocchio opposto | ginocchio al massimo (`swingKneePeak` 1,75 rad) con anca ≈ 0,2 rad; piede rilassato rispetto alla tibia |
| spinta del ginocchio (0,6–0,8) | coscia che sale davanti mentre la gamba si distende | anca al massimo (`swingHipPeak` 0,62 rad) dopo il picco del ginocchio; suola parallela e punta su |
| atterraggio (0,9–1) | gamba quasi distesa davanti, piede che arretra leggermente sotto il bacino | ginocchio 0,3 rad; bersaglio fermo nel mondo raggiunto con velocità nulla |
| busto e testa | busto leggermente in avanti, sguardo avanti | lombare 0,2 rad avanti; il collo torna neutro (`headLevel`) invece dell'estensione di riposo del palleggio |
| braccia | gomito a ~90°, mano tra fianco e petto; gomito ben dietro il busto quando la coscia dello stesso lato spinge avanti | spalla −0,12 ± 0,45 rad, gomito 1,55 ± 0,18 rad (si chiude avanti, si apre dietro), tutto indietro a ψ ≈ 0,87 |

- La caviglia della gamba libera segue la traiettoria del modello (FK dei nodi interpolati con Hermite)
  nel riferimento del bacino; agli estremi si miscela con il punto di stacco (primo 30 %, verticale
  primo 12 %) e con il bersaglio d'atterraggio (ultimo 45 %), entrambi fermi nel mondo: posizione
  esatta allo stacco e all'atterraggio (test `runSwing.test.ts`). Prima, un «calcio del tallone»
  additivo negli angoli faceva coincidere i picchi d'anca e ginocchio (gamba raccolta alta davanti).
- Altezza minima della caviglia 8 cm a metà oscillazione: il ginocchio reale insegue il riferimento
  con qualche centesimo di secondo di ritardo e senza margine la punta toccava terra frenando la gamba
  (coppia d'anca in saturazione, misurato nel solver).
- Ampiezza: piena a `fullStrideSpeed` = 3 m/s, all'80 % alla soglia di 4 km/h (stessa forma).
- Transizioni: tutte le grandezze della corsa (traiettoria della gamba, caviglia, limiti d'escursione
  in oscillazione, busto, braccia con il loro ritardo di fase, testa) sono pesate dal peso della corsa,
  che varia con continuità (`blendTime`): da e verso attesa, camminata, rotazione, frenata e salto non ci
  sono salti di posa (test di continuità per peso → 0 e per s). La filmstrip
  `validation/filmstrip-corsa.png` (`npm run filmstrip`) mostra 12 fotogrammi laterali a 33 ms;
  `filmstrip-corsa-prima.png` è la corsa precedente.

### 0.5 Composizione con il fondamentale

- Tronco: dove lo storyboard chiede `trunk: 'upright'` (nessuna autorità) vale l'inclinazione
  dell'andatura (busto avanti); in ricezione e salto vale quella del fondamentale, con la sua
  transizione dall'ultima inclinazione comandata. Il collo compensa l'inclinazione in avanti (lo
  sguardo resta quello del fondamentale); in corsa la leggera estensione di riposo del palleggio si
  annulla con il peso della corsa (sguardo avanti come nel video).
- Braccia: dove lo storyboard non le comanda (`rest`, `toRest`) vale la postura dell'andatura
  (davanti e leggermente flesse in attesa/camminata; in corsa gomito a ~90° che si chiude avanti e si
  apre dietro, oscillazione ampia come nel video);
  discesa e risalita interpolano come prima da/verso questa posa.
- Gambe: con il salto del fondamentale le gambe sono del salto (`legsHeld`): lo stato locomotorio
  riancora gli appoggi ai piedi misurati e ferma la fase; al ritorno riparte dai piedi dove sono.
- Politiche: in ricezione (`receive`) la velocità massima è ora 4 km/h (si cammina con le mani alte).

### 0.6 Statechart, HUD, telemetria

- Regione `locomotion`: `ready | walking | turning | running | braking | jumping`, ciascuna con
  `doubleSupport | leftStance | rightStance` e `flight` solo in `running`, `braking`, `jumping`.
- HUD: «Andatura» e «Velocità richiesta (soglia corsa 4 km/h)» (con «in ri-orientamento»); «Andatura ·
  appoggio» nello stato della simulazione; albero degli stati e registro con le nuove etichette.
- Telemetria per tick: `locomotion` (andatura.appoggio), `gait`, `requestedSpeed`, `stanceClamp`.

### 0.7 Misure nel solver (`npm test` → `tests/gaitSolver.test.ts`, `npm run validate` → `validation/gait.json`)

**Definizione.** Slittamento = spostamento orizzontale, tra due tick consecutivi con il piede in
contatto col pavimento (contatti del solver, non i target analitici), del vertice più basso della suola
(perno del piede; il cambio di perno, cioè il rullare, è escluso). Velocità in mm/s; scorrimento per
appoggio = somma degli spostamenti in un contatto continuo (mm). Penetrazione = massima
compenetrazione piede-pavimento. Scenari con pallone parcheggiato lontano, avvio da fermo, camminate
con yaw 0,6 rad e direzione locale (`tests/gaitScenarios.ts`), `dt = 0,001 s`.

| Scenario | Modi | Volo (solver) | Slitt. mediana / p95 (mm/s) | Scorr. medio / max per appoggio (mm) | Penetr. max (mm) | Inseguim. max (cm) | Spost. netto (m) | Δyaw (rad) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| attesa | ready | 0,0 % | 4,0 / 8,5 | 3,3 / 4,5 | 2,8 | 1,4 | 0,00 | 0,00 |
| avanti 4 km/h | ready → walking | 0,4 % | 17,0 / 643 | 22,4 / 42,0 | 6,6 | 2,0 | 4,25 | 0,00 |
| laterale destra 4 km/h | ready → walking | 1,8 % | 48,6 / 445 | 26,0 / 40,8 | 7,1 | 2,3 | 4,26 | 0,00 |
| laterale sinistra 4 km/h | ready → walking | 1,8 % | 41,1 / 371 | 23,6 / 28,0 | 5,9 | 1,7 | 4,21 | 0,00 |
| diagonale 45° destra 4 km/h | ready → walking | 1,8 % | 66,8 / 364 | 22,0 / 48,1 | 6,3 | 1,9 | 4,24 | −0,02 |
| indietro 4 km/h | ready → walking | 0,8 % | 37,1 / 1069 | 14,5 / 36,5 | 3,9 | 2,2 | 4,24 | 0,02 |
| rotazione sul posto 1,5 rad/s (accelerazione di yaw) | ready → turning | 0,5 % | 21,4 / 110 | 16,9 / 28,4 | 4,1 | 1,8 | 0,01 | 5,86 |
| corsa orientata (comando indietro, 2,5 m/s), frenata e ritorno all'orientamento | ready → turning → running → braking → turning → ready | 16,3 % | 48,6 / 482 | 18,8 / 58,1 | 7,5 | 2,1 | 4,29 | 6,28 (π + π) |

Postura misurata in attesa: bacino abbassato 7,7 cm, flessione lombare 0,22 rad, flessione di spalla
0,40 rad, gomito 0,80 rad. Valori tutti finiti; ogni scenario termina in `running` senza perdite.
Generato il 20 dicembre 2026 (`validation/gait.json`, con la configurazione del passo); riga della corsa
rigenerata con la corsa del video (§0.4.1): prima volo 12,8 %, scorrimento 12,5 / 32,8 mm, penetrazione
10,6 mm. Il massimo per appoggio (58,1 mm) resta sotto la tolleranza di 60 mm ma con poco margine: è
l'appoggio lungo d'ingresso nella corsa (piede ancora della camminata, molto dietro al bacino).

**Tolleranze** (`tests/gaitSolver.test.ts`, tutte rispettate): attesa — spostamento netto < 2 cm,
escursione < 3 cm, mediana < 20 mm/s, scorrimento max per appoggio < 10 mm, nessun volo, appoggio
singolo > 30 % e doppio > 20 %; camminata (5 direzioni) — direzione entro 0,05 rad, yaw invariato
entro 0,05 rad, volo < 3 %, mediana < 80 mm/s, scorrimento medio < 35 mm e max < 80 mm per appoggio,
scarto dei limiti < 2 cm; rotazione — escursione < 5 cm, scorrimento medio < 30 mm e max < 60 mm;
corsa e frenata — sequenza dei modi, volo > 8 % e > 100 tick di `running.flight`, velocità finale
< 0,15 m/s, scorrimento medio < 30 mm e max < 60 mm; sempre penetrazione < 15 mm, salto massimo dei
target articolari < 0,35 rad per tick, inseguimento < 5 cm.

Il p95 della velocità di slittamento (fino a ~1 m/s nell'indietro) è l'urto dei primi millisecondi di
contatto; lo scorrimento integrato per appoggio resta in media 1,2–2,6 cm e al più 4,8 cm in moto (vedi §0.8). Il «volo» dell'1,8 % nei
passi laterali è dato da contatti persi per pochi ms dal piede in appoggio, non da fasi di volo
pianificate (il modo resta `walking`). Validazione lunga del palleggio (60 s, `results.json`): volo
1,0 % del tempo d'andatura, appoggio singolo 79,9 %, doppio 19,1 %, 37 cambi d'appoggio, nessuno stato
di corsa.

### 0.8 Limiti residui (dichiarati)

- Propulsione e sostegno restano **assistiti sul root** (§10): i piedi non spingono il corpo. Il passo è
  un riferimento cinematico coerente con il moto, non un controllo d'equilibrio.
- Lo slittamento residuo è concentrato nei primi ~20 ms dell'appoggio (urto di un piede rigido a
  riferimenti di posizione) e, in corsa, nell'entrata nel ciclo di corsa; nessun modello di attrito
  piede-suolo dedicato.
- Parametri (cadenze, escursioni, posture) plausibili ma non tarati su dati biomeccanici; la camminata
  laterale a 4 km/h è un passo accostato rapido (3,8 passi/s).
- La rotazione d'anca segue lo yaw fino a ±0,5 rad per appoggio: rotazioni più rapide di ~2,5 rad/s
  in camminata accorciano gli appoggi al limite della cadenza.
- Il salto del fondamentale parte dall'appoggio reattivo (piedi a ±12 cm, il salto li porta sotto le
  anche a ±9 cm) e la discesa di caricamento misurata è ~1 cm meno profonda di prima; i criteri del
  palleggio in salto restano tutti soddisfatti (VALIDATION).

## 1. Strati e responsabilità

| Strato | File | Dipende da | Responsabilità |
| --- | --- | --- | --- |
| Moto generico del corpo | `src/locomotion/planarMotion.ts` | niente (TypeScript puro) | contratti tipizzati, integratore del riferimento con limiti, politiche, conversioni di riferimento |
| Adattatore MuJoCo | `src/locomotion/mujocoRoot.ts` | `physics/engine.ts` | posa misurata del root, comandi degli attuatori del root |
| Passo con il corpo in moto | `src/controller/gait.ts` (`gaitAt(t, cfg, motion)`, `legIK`) | config | piedi in appoggio fermi nel mondo, rotazione d'anca con lo yaw |
| Inseguimento (caso di studio) | `src/controller/intercept.ts` | modulo generico | previsione del punto di ricezione, bersaglio del bacino, intenzione `goTo` |
| Deriva del rilancio | `src/controller/targets.ts` (`DriftSampler`), `controller.ts` (`makePlan`) | — | deriva orizzontale per rilancio, realizzata in presa |
| Ciclo di vita del pallone | `src/machine/simMachine.ts` (`juggle.recovery`), `src/sim/simulation.ts`, `PhysicsEngine.retireBall` / `respawnBall` | — | perdita, caduta e rimbalzi, pavimento, palla persa che resta nel mondo, nuova palla, ripresa |
| Coordinamento | `src/sim/simulation.ts` | tutti | politica dalla postura, un aggiornamento del moto per tick, telemetria |
| Interfaccia | `src/ui/App.vue`, `src/view/sceneView.ts`, `src/app/runtime.ts` | — | controlli manuali, scenario «palla irraggiungibile», HUD, marcatori |

Il modulo generico non conosce Babylon, MuJoCo né il palleggio: si può usare per qualsiasi corpo
(un altro atleta, un avversario, un arbitro) con un proprio adattatore.

## 2. Convenzioni

- Coordinate del solver: piano **XY**, verticale **Z**, unità SI.
- **Yaw** [rad] attorno a +Z, da +X verso +Y. A yaw 0 il corpo guarda verso +X e la sua sinistra è +Y.
  Lo yaw è continuo (non riportato in (−π, π]): il giunto `root_yaw` è illimitato.
- **Direzione di traslazione**: angolo continuo [rad] in un riferimento esplicito.
  - `world`: assi del mondo.
  - `local`: assi del corpo (0 = avanti, π/2 = sinistra, π = indietro, −π/2 = destra). La direzione
    segue lo yaw del corpo istante per istante.
- **Traslazione e orientamento sono separati**: l'intenzione chiede una velocità di traslazione e,
  a parte, una politica d'orientamento (`Heading`). Avanti, indietro e passi laterali non obbligano
  a voltarsi. Le rotazioni seguono sempre il percorso angolare breve.

## 3. API del modulo generico (`src/locomotion/planarMotion.ts`)

### 3.1 Contratti

```ts
type BodyId = string & { readonly __brand: 'BodyId' };   // bodyId('atleta')
interface PlanarPose  { x: number; y: number; yaw: number }   // m, m, rad
interface PlanarTwist { vx: number; vy: number; wz: number }  // m/s, m/s, rad/s (mondo)
interface PlanarAccel { ax: number; ay: number; alpha: number } // m/s², m/s², rad/s²
interface MotionLimits {
  maxSpeed: number;            // m/s
  maxAcceleration: number;     // m/s², quando la velocità cresce o cambia direzione
  maxDeceleration: number;     // m/s², quando la velocità diminuisce (frenata)
  maxYawRate: number;          // rad/s
  maxYawAcceleration: number;  // rad/s²
}
type Heading =
  | { mode: 'hold' }                          // mantieni lo yaw (frena la rotazione)
  | { mode: 'yaw'; yaw: number }              // yaw assoluto nel mondo, percorso breve
  | { mode: 'travel' }                        // guarda nella direzione di marcia
  | { mode: 'point'; point: PlanarVector }    // guarda verso un punto
  | { mode: 'rate'; rate: number };           // ruota a velocità costante
type MotionIntent =
  | { kind: 'stop'; heading?: Heading }
  | { kind: 'move'; direction: number; frame: 'local' | 'world'; speed: number; heading?: Heading }
  | { kind: 'goTo'; target: PlanarVector; arriveRadius?: number; heading?: Heading };
interface MotionPolicy { limits: MotionLimits; translate: boolean; rotate: boolean }
```

### 3.2 Uso

```ts
import { BodyMotionSystem, bodyId, applyPolicy } from './locomotion/planarMotion';

const bodies = new BodyMotionSystem();                       // nessun singleton
const atleta = bodies.add(bodyId('atleta'), { x: 0, y: 0, yaw: 0 }, { positionLeash: 0.25 });

// a ogni tick fisso (una sola volta: chiamate ripetute con lo stesso tick restituiscono il risultato già calcolato)
const out = atleta.update(tick, posaMisurata, applyPolicy(intent, politica), politica.limits, dt);
// out.pose / out.twist / out.accel: riferimento da far inseguire agli attuatori
```

- `update` integra il riferimento a passo fisso: velocità desiderata (limitata a `maxSpeed`),
  variazione di velocità limitata da `maxAcceleration` o `maxDeceleration`, poi posizione
  (integrazione semi-implicita). Arresti e cambi di direzione sono quindi continui in velocità.
- `goTo` chiede la velocità `min(maxSpeed, √(2·maxDeceleration·(d − r)))` verso il punto: rallenta
  avvicinandosi e si ferma senza sorpasso (verificato nei test).
- Orientamento: velocità angolare desiderata `sign(e)·min(maxYawRate, √(2·maxYawAcceleration·|e|), |e|/dt)`
  con `e = wrap(yaw* − yaw)`, poi variazione limitata da `maxYawAcceleration`.
- **Pausa**: se `update` non viene chiamato lo stato non cambia. **Reset**: `reset(pose)` riporta il
  corpo fermo nella posa data.
- **Posa misurata e contenimento**: il riferimento è indipendente dalla misura, salvo quando se ne
  allontana oltre `positionLeash` (m) o `yawLeash` (rad), ad esempio se il corpo reale è bloccato:
  allora viene riavvicinato e `out.leashed` lo segnala.
- **Ingressi non validi** (NaN, infiniti): nessuna propagazione. Il corpo resta fermo nella posa
  corrente.
- Funzioni di supporto: `wrapAngle`, `worldToLocal`, `localToWorld`, `bodyPointToWorld`,
  `minTravelTime(distanza, limiti)` (tempo minimo da fermo a fermo, profilo trapezoidale).

### 3.3 Politica dalla postura

La politica attiva dipende dallo stato della simulazione (`postureFor` in `simulation.ts`):

| Fase delle braccia/mani | Postura | `translate` / `rotate` | Limiti predefiniti (v, a, dec, ω, α) |
| --- | --- | --- | --- |
| `lowering`, `rest`, `recover` | `run` | sì / sì | 2,5 m/s · 4 · 5 m/s² · 2,5 rad/s · 10 rad/s² |
| `raising`, `anticipate` | `receive` | sì / sì | 1,11 m/s (4 km/h) · 3 · 5 m/s² · 1,5 rad/s · 8 rad/s² |
| `contact`, `push`, `release` | `hold` | no / no | arresto con decelerazione ≤ 6 m/s² |

In modalità manuale valgono gli stessi permessi (`translate`/`rotate`), con i limiti
`locomotion.manual` (2 m/s · 3 · 4 m/s² · 2 rad/s · 8 rad/s²). Nessun offset solo grafico: il moto è
quello del corpo nel solver.

## 4. Adattatore MuJoCo (`src/locomotion/mujocoRoot.ts`)

Il bacino ha ora quattro gradi di libertà rispetto al mondo, tutti attuati (stabilizzazione
assistita dichiarata in `athlete.xml`):

| Giunto | Tipo | Intervallo | Attuatore PD | Forza massima |
| --- | --- | --- | --- | --- |
| `root_x`, `root_y` | slide | ±5,5 m | kp 30 000 N/m, kv 3 000 N·s/m | ±2 500 N |
| `root_z` | slide | −0,25…0,10 m | kp 30 000, kv 1 500 (invariato) | ±4 000 N |
| `root_yaw` | hinge | illimitato | kp 3 000 N·m/rad, kv 200 N·m·s/rad | ±600 N·m |

Beccheggio e rollio del bacino restano vincolati. `MujocoPlanarRoot`:

- `measuredPose()`: posizione del bacino (`qpos` di `root_x/y` più l'offset del corpo) e yaw
  continuo (`qpos` di `root_yaw`);
- `measuredTwist()`: velocità del root dal solver;
- `commands(out)`: `ctrl = q* + (kv/kp)·q̇* + (M_ii/kp)·q̈*`, dove `M_ii` è il termine diagonale
  della matrice d'inerzia del solver (CSR `M`): ≈ 75,4 kg per le traslazioni, 0,9–4 kg·m² per lo
  yaw a seconda della postura delle braccia.

Il moto è dinamico: MuJoCo integra forze, contatti dei piedi e limiti degli attuatori. L'atleta non
viene mai riposizionato direttamente (nessun teletrasporto). Nelle prove il bacino ha seguito il
riferimento entro 1,4 cm in automatico (60 s) e 1,7 cm in manuale a 1 m/s.

**Passo coerente con il moto** (versione KDP-65, *superata* da §0: ora gli appoggi sono ancorati nel
mondo e il passo non è più la corsa sul posto) (`gaitAt(t, cfg, motion)`). In appoggio il piede deve restare fermo
nel mondo: nel riferimento del bacino arretra quindi alla velocità del corpo, da `+v·tS/2` a
`−v·tS/2`, e ruota in senso opposto allo yaw tramite la rotazione d'anca. In oscillazione torna
avanti per l'appoggio successivo. La gamba è risolta con un'IK 3D (flessione, abduzione, ginocchio,
con la rotazione d'anca data), verificata con la cinematica diretta. Escursioni limitate:
±0,30 m avanti/indietro, ±0,07 m di lato (i piedi non si incrociano), rotazione d'anca ±0,5 rad.
Misurato in appoggio: velocità mediana del piede 0,06 m/s in automatico (60 s) e 0,20 m/s correndo
a 1,5 m/s in manuale. Senza riposizionamento il piede striscerebbe alla velocità del corpo.

## 5. Punto ideale di ricezione e inseguimento

- **Offset ideale nel riferimento del corpo** (`Simulation.idealOffset`): verticale della testa in
  posa eretta, rispetto al bacino, più `contactForward` (0,03 m) in avanti. Risulta (0,03; 0) m.
- **Nel mondo** (`JuggleController.axis`): `bodyPointToWorld(posaMisurata, idealOffset)`, ricalcolato
  a ogni tick. Da qui derivano asse di palleggio, bersagli dei palmi e guide della scena. I palmi si
  dispongono lungo l'asse laterale del corpo `(−sin yaw, cos yaw)`, e gli assi «mano verticale verso
  la linea mediana» dell'IK analitica e di quella generica ruotano con lo yaw. Non resta alcuna
  assunzione su posizione o yaw iniziali. La postura relativa delle mani (davanti e sopra la
  fronte) è invariata: all'impatto i palmi sono 0,22–0,26 m davanti e 0,22–0,30 m sopra la visiera.
- **Previsione** (`planIntercept`): radice futura discendente `t*` della quota di ricezione
  (2,08 m), punto `p + v_xy·t*`, bersaglio del bacino = punto meno l'offset ideale ruotato con lo yaw
  del riferimento. Intenzione `goTo` con orientamento mantenuto.
  - `tracking`: raggiungibile in tempo (`minTravelTime ≤ t*`);
  - `unreachable`: non raggiungibile; l'atleta insegue comunque al meglio, senza prese a distanza
    (la presa si attiva solo su contatto reale rilevato dal solver);
  - `noPrediction`: nessuna radice valida o dati non finiti; l'atleta si ferma.
- L'inseguimento è attivo solo con il pallone libero (`free`) e senza contatto; in presa vale la
  politica `hold`.
- **Feedforward orizzontale dei palmi**: le mani seguono la verticale del pallone anche in velocità
  (prima solo in posizione), così all'impatto non c'è velocità relativa orizzontale. In presa il
  riferimento orizzontale parte dalla velocità dei palmi prima dell'urto e converge su quella del
  rilancio con costante 30 ms.

## 6. Deriva orizzontale del rilancio

- `palleggio.params.drift`: componenti x/y gaussiane indipendenti con σ = 0,12 m/s, modulo troncato a
  0,30 m/s, seme 20261216. Generatore separato da quello delle quote target: entrambi vengono
  re-inizializzati al reset.
- Campionata **una volta per rilancio** al primo contatto (`makePlan`) e sommata alla velocità
  orizzontale del riferimento in presa: `v_xr = (punto ideale − x0)/t_volo + deriva`. L'assistenza
  orizzontale già dichiarata (≤ 40 N, solo con presa attiva in `contact`/`push`) insegue questo
  riferimento: non annulla più la deriva. In volo nessuna forza.
- Registrata per ciclo: deriva estratta (`drift`), velocità orizzontale misurata al rilascio
  (`releaseVelocityXY`) e perturbazione effettiva (`effectiveDrift` = rilascio − ricentraggio). Nei
  60 s: estratta 0,04–0,27 m/s, effettiva 0,04–0,25 m/s, scarto massimo 0,034 m/s.
- La variabilità verticale (quota target gaussiana) è invariata.

## 7. Ciclo di vita del pallone

```
juggle
├─ free ∥ (ball, arms)  ──(pallone sotto la quota minima senza mani)──▶ recovery.dropping
│                       ──(contatto pallone-pavimento)─────────────────▶ recovery.grounded
├─ handling             ──(contatto oltre il timeout: rilancio fallito)─▶ recovery.dropping
│                       ──(contatto pallone-pavimento)─────────────────▶ recovery.grounded
└─ recovery
   ├─ dropping  ──(contatto pallone-pavimento)──▶ grounded   (nessun timeout)
   ├─ grounded  ──(attesa groundDwell = 0,3 s)──▶ respawn
   └─ respawn   ──BALL_RESPAWNED──▶ free.ball.falling + free.arms.rest
```

- **Perdita** (`onBallLost`): presa disattivata, forza esterna nulla, piano di presa, timer e
  sincronizzazione abbandonati; il ciclo in volo viene chiuso come `lost`. Motivo registrato:
  `missed`, `floor` o `contactTimeout`. Il timeout del contatto non ferma più la simulazione: un
  rilancio fallito è una palla persa (la presa si rilascia e il pallone cade). Restano arresti
  espliciti solo il target irraggiungibile (configurazione, `halted`) e l'instabilità numerica
  (`error`).
- **Palla destinata a essere persa**: se il piano d'inseguimento è `unreachable` quando l'impatto
  si avvicina, le braccia non risalgono in ricezione (guard `catchSoon` con `obs.catchUnreachable`,
  calcolato dal piano del tick precedente): restano in `rest` con la sola oscillazione della corsa
  e l'atleta continua a correre con la politica `run`. Si valuta solo la risalita: una volta in
  `raising`/`anticipate` le braccia non vengono riabbassate, perché vicino all'impatto la stima del
  tempo di percorrenza da fermi è prudente. Nel percorso predefinito (60 s) il piano non risulta mai
  `unreachable`; nello scenario forzato le braccia restano a riposo in tutte le perdite.
- **Caduta fisica**: solo gravità e contatti (con corpo e pavimento). Nessuna presa né forza:
  verificato a ogni tick (`lostBallForceViolations = 0`). Dalla perdita il pallone è **libero**
  (`PhysicsEngine.setBallLoose`): in tutti i suoi contatti usa i parametri della classe
  `pallone_rimbalzo` del modello (vedi «Pallone da pallavolo libero» sotto); il contatto col
  pavimento è sempre elastico (coppia esplicita `g_pallone`–`pavimento`), così anche il primo
  rimbalzo lo è. Nella fase `recover` le braccia vanno a
  riposo con profilo continuo: se erano alzate (perdita in `anticipate`/presa) passano prima dalla
  ritrazione sotto la quota di presa come dopo un rilascio; se erano già basse (`rest`/`lowering`,
  come con il pallone irraggiungibile) proseguono dalla posa corrente senza ritrazione, quindi non
  risalgono verso il pallone che cade (palmi ≤ 0,86 m contro ~1,65 m della versione precedente).
- **La palla persa resta nel mondo** (`retireBall`): al confine di respawn il suo stato fisico
  completo (posizione, orientamento, velocità lineare e angolare) passa a un corpo del **deposito
  dei palloni a terra** (`pallone_a_terra_1…8` in `athlete.xml`: stessi massa, raggio, inerzia e
  parametri di contatto). Da lì continua il suo moto: rimbalza, prende effetto, rotola e rallenta
  fino a fermarsi, urta il corpo dell'atleta o gli altri palloni a terra. Il passaggio è senza salti
  (stato copiato bit per bit, verificato nei test). Unica forza esterna: la resistenza dell'aria
  (`applyGroundBallDrag`, F = −½·ρ·Cd·A·|v|·v, ρ = 1,2 kg/m³, Cd = 0,47, `ball.airDensity` /
  `ball.dragCoefficient`). I corpi inattivi del deposito sono parcheggiati fermi a 50 m di quota
  con gravità compensata e non sono disegnati; con il deposito pieno (8 palloni) la nona palla persa
  ricicla il pallone a terra più vecchio. Il reset esplicito riparcheggia tutto il deposito.
- **Nuova palla** (`respawnBall`): il corpo `pallone`, ormai libero dalla palla persa, diventa la
  nuova palla con i parametri di contatto del palleggio (`setBallLoose(false)`); `retireBall` e
  `respawnBall` sono le uniche scritture dirette dello stato del solver fuori dal reset, documentate
  in `PhysicsEngine`. Il pallone viene posto fermo sopra il punto ideale corrente, a quota
  `catchHeight + g·t²/2` con `t = respawnFallTime = 0,85 s`, cioè 5,62 m: le braccia hanno il
  tempo di salire in ricezione con il margine configurato. La generazione cresce (`ballGeneration`)
  e c'è sempre un solo pallone attivo (in gioco); le palle perse sono corpi passivi. Lo stato `respawn` è atomico: la macchina vi entra e il
  simulatore pone la nuova palla nello stesso tick (`BALL_RESPAWNED`).
- **Cosa non viene azzerato**: atleta (posa e moto), tempo globale, telemetria, cicli e registro
  delle transizioni, generatori di target e deriva. Pausa e reset esplicito restano deterministici:
  la history profonda conserva la fase del recupero e il reset riporta generazione 1 e conteggi a 0.
- **Eventi** (`telemetry.ballEvents`, export JSON): `{tick, time, generation, event: 'lost' |
  'grounded' | 'retired' | 'respawned', reason?, position}`; in `retired` `reason` è il corpo del
  deposito che continua la palla persa.

### Pallone da pallavolo libero (classe `pallone_rimbalzo`)

| Grandezza | Valore | Origine |
| --- | --- | --- |
| Massa, raggio | 0,27 kg, 0,105 m (guscio sottile) | regolamento FIVB: 260–280 g, circonferenza 65–67 cm |
| Contatto | `solref = -150000 -80` (rigidezza e smorzamento diretti), `solimp = 0,95 0,99 0,001` | tarato con prove di caduta nel solver |
| Coefficiente di restituzione sul pavimento | 0,75–0,77 a 2–4,4 m/s (prova di caduta); 0,71–0,77 al primo rimbalzo delle palle perse (5,7–8,2 m/s) | valore tipico di un pallone da pallavolo su parquet: 0,7–0,8 |
| Durata del contatto | 7–9 ms | pochi millisecondi, come un pallone gonfiato |
| Attrito | radente 0,6; torsionale 0,005 m; rotolamento 0,002 m (`condim 6`) | pallone su parquet; il rotolamento è un valore efficace (~2 % del raggio) |
| Aria | resistenza quadratica, Cd 0,47 | solo palloni a terra (il palleggio resta balistico come da specifica) |


## 8. Interfaccia (italiano)

- Pannello **Locomozione**: modalità *Automatica: insegue il pallone* (predefinita) o *Manuale*.
  In manuale: direzione di traslazione 0–359° (continua), riferimento *Locale (corpo)* / *Mondo*,
  velocità 0–2 m/s, orientamento *Mantieni* / *Verso la direzione di marcia* / *Yaw fisso nel
  mondo* (−180…180°), pulsante *Ferma*. In manuale l'atleta non insegue il pallone: se si allontana,
  la palla cade e ne compare una nuova.
- Pulsante **Forza palla irraggiungibile**: il prossimo rilancio riceve una deriva di 2 m/s verso
  l'origine del mondo (o verso +X vicino all'origine), così la palla resta sul pavimento visibile.
- **La camera segue l'atleta** (attivabile): trasla il punto osservato, senza cambiare angoli e
  distanza.
- HUD **Locomozione e pallone**: modalità, posizione del bacino, yaw, velocità, politica di moto,
  esito dell'inseguimento, punto previsto di ricezione, pallone attivo (generazione e stato), palle
  perse / nuove palle, deriva dell'ultimo rilancio.
- Scena: l'asse tratteggiato e gli anelli seguono il punto ideale. Anello a terra = punto previsto
  di ricezione, croce = bersaglio del bacino (verde raggiungibile, arancio no), freccia =
  orientamento del corpo. Anche la macchina a stati mostra la regione `recovery`.

## 9. Verifica (riassunto, seme target 20261214, seme deriva 20261216)

| Prova | Esito |
| --- | --- |
| Unità del modulo generico (`tests/planarMotion.test.ts`, 16 test) | avanti, indietro, laterali, diagonali, 37° e 253°; locale/mondo con yaw 1,1 rad; accelerazione, frenata, inversione continue; `goTo` senza sorpasso; rotazione breve tra 3,0 e −3,0 rad; `travel`, `point`, `rate`; due istanze indipendenti; un'integrazione per tick; pausa e reset deterministici; NaN e corpo bloccato |
| Intercettazione, deriva, IK della gamba (`tests/intercept.test.ts`) | radice discendente; bersaglio ruotato con lo yaw; `unreachable` e `noPrediction` senza NaN; deriva riproducibile e troncata; FK della gamba = bersaglio; piede in appoggio che arretra a −1,2 m/s |
| Solver reale (`tests/locomotion.test.ts`) | rotazione fisica a 0,8 rad (testa compresa), traslazione locale > 0,8 m nella direzione giusta con errore < 5 cm, entrambi i piedi a terra; punto ideale = posa ⊕ offset; 20 s di palleggio con deriva > 0,1 m/s, ricezione < 0,1 m dal punto ideale, presa solo dopo contatto, balistica entro 1e-6, nessuna assistenza in volo |
| Recupero (`tests/recovery.test.ts`) | due perdite forzate consecutive: braccia sempre `lowering → rest → recover` (mai alzate in ricezione) e palmi sotto 1,0 m per tutta la fase `recover`, caduta fino a z < r + 2 cm, nuova palla sopra il punto ideale (z > 5 m), ripresa con rilancio riuscito; la palla persa resta nel deposito e continua a rimbalzare (≥ 1 nuovo contatto col pavimento e risalita oltre 0,3 m mentre la nuova palla viene ripresa), reset che svuota il deposito; nessuna presa o forza a palla persa, tempo continuo, atleta non riportato all'origine; pausa in caduta, a terra e subito dopo la comparsa con traiettoria identica a quella senza pause |
| Solver reale, pallone libero (`tests/solver.test.ts`) | caduta da 2,5 m: una sola coppia pallone-pavimento, restituzione 0,70–0,80 e contatto 5–12 ms nei primi 3 rimbalzi; passaggio al deposito con stato identico, moto libero con ≥ 2 rimbalzi, parcheggiati fermi, riciclo del più vecchio con il deposito pieno, reset; parametri di contatto elastici a palla persa e del palleggio alla nuova palla |
| Validazione 60 s (`npm run validate` → `results.json`) | 34 rilanci, 0 palle perse; ricezione 6–16 mm dal punto ideale; percorso del bacino 10,6 m, 0,06–0,45 m per volo; inseguimento del riferimento ≤ 1,4 cm; tutti i criteri superati (dettagli in VALIDATION) |
| Locomozione e recupero (`npm run validate` → `locomotion.json`) | direzioni a regime entro 0,8° (yaw 0,6 rad); rotazione 0,60 → −2,60 rad lungo il percorso breve (+3,08 rad), errore finale 0,001 rad; palleggio automatico con yaw 2,0 e −2,8 rad: 23 rilanci ciascuno, 0 perdite, ricezione ≤ 16 mm; 4 rilanci irraggiungibili in 60 s → braccia mai alzate, palmi sempre bassi anche alla perdita, 4 cadute (0,19–0,41 s), 4 nuove palle dopo 0,3 s, primo contatto 0,86 s dopo la comparsa, stato sempre `running`; le 4 palle perse restano nel mondo: restituzione al primo rimbalzo 0,71–0,77, 11–12 rimbalzi, apice dopo il primo rimbalzo 0,86–1,77 m, a fine prova a 10–37 m dal punto di perdita (deriva forzata ~3,4 m/s, nessuna parete) |
| Smoke in Chromium (`npm run smoke`) | modalità manuale dai controlli: direzione 37° nel mondo misurata a 37,3°, yaw 90,0°; scenario «palla irraggiungibile» dal pulsante: persa → nuova palla → ripresa; la palla persa resta visibile nella scena e contata nel pannello («Palloni persi in campo»); screenshot `screenshot-manuale.png`, `screenshot-recupero.png`, `screenshot-palloni-a-terra.png` (palla persa a metà rimbalzo mentre scende la nuova) |

## 10. Limiti biomeccanici e di modello (dichiarati)

(I punti sul passo — corsa saltellata sul posto, piedi limitati a ±7 cm, frequenza fissa — sono
superati da §0; restano validi quelli sul root assistito, sull'inseguimento e sul pallone.)

- La traslazione e la rotazione del bacino sono prodotte da **attuatori assistiti sul root**, non
  dalle reazioni del suolo: il corpo non si regge né si spinge da solo, e la locomozione non è
  equilibrio libero. Il passo riposiziona i piedi in modo coerente (contatti reali, poco
  strisciamento), ma le forze di propulsione non passano dai piedi.
- Accelerazioni e velocità (fino a 2,5 m/s, 4–5 m/s²) sono limiti cinematici scelti, non capacità
  misurate. Il passo resta la corsa saltellata sul posto a 2,7 passi/s, con i piedi spostati: non è
  un'andatura di corsa vera (lunghezza e frequenza del passo non dipendono dalla velocità). Lo
  spostamento laterale dei piedi è limitato a ±7 cm: a velocità laterali elevate i piedi strisciano.
- Rotazioni del corpo oltre ±0,5 rad per appoggio superano l'escursione della rotazione d'anca:
  il piede ruota sul suolo per attrito.
- Inseguimento e deriva sono artifici di controllo dichiarati: il riferimento orizzontale in presa
  viene inseguito dall'assistenza (≤ 40 N, solo con presa attiva), come prima del task.
- Il modello MuJoCo è statico: le palle perse non sono corpi creati al volo ma un deposito di 8 corpi
  predefiniti. Al confine di respawn lo stato della palla persa passa a un corpo del deposito e il
  corpo `pallone` diventa la nuova palla: sono scritture dirette dello stato, ammesse solo dopo che
  la palla precedente ha toccato il pavimento ed è rimasta a terra per `groundDwell` (0,3 s). Oltre
  8 palle perse si ricicla la più vecchia. Le statistiche del modello (`<statistic>`) sono fissate a
  quelle del solo atleta con il pallone, così la scala delle tolleranze del solver non cambia; i 48
  gradi di libertà in più del deposito introducono comunque differenze di arrotondamento (~1e-12 m
  dopo 6 s) che il palleggio, caotico, amplifica in 60 s: i numeri della validazione differiscono
  di poco dalla versione precedente, con gli stessi esiti.
- Pallone libero: nessuna parete né rete, quindi le palle perse con molta velocità orizzontale
  rotolano lontano (fino a ~37 m nello scenario forzato; il pavimento disegnato è di 80 m). Effetto
  Magnus e deformazione del pallone non sono modellati; la restituzione non dipende dalla pressione
  di gonfiaggio. Non esiste un respawn per solo tempo: una palla persa che non raggiunge il pavimento
  (es. ferma sul corpo) resta in `dropping` finché la fisica non la porta a terra, senza
  teletrasporti né forze aggiuntive.
- Il finecorsa dell'adduzione di spalla è ora rigido come quello dei polsi (`solreflimit 0,004 s`).
  Nelle frenate più asimmetriche, che la deriva rende più frequenti, il vincolo di presa stringe i
  palmi verso l'interno: con il valore predefinito (0,02 s) la spalla compenetrava il finecorsa fino
  a ~0,09 rad, ora al massimo 0,018 rad. Il controllo `jointLimits < 0,05 rad` è invariato. Nella
  validazione di 60 s la presa resta sotto il limite di forza (picco 398 N contro 400 N); nella
  versione precedente lo aveva superato una volta (411 N), con rilascio anticipato e rilancio
  comunque riuscito.
