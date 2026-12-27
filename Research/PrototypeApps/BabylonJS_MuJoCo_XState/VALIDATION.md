# Validazione — esiti effettivi

## Corsa dal video di riferimento (KDP-75, revisione del 20 dicembre 2026)

Gamba libera, busto, testa e braccia della corsa rifatti sul video di corsa lenta tecnica fornito
dall'utente ([`LOCOMOZIONE.md`](LOCOMOZIONE.md) §0.4.1). Prove visive: `validation/filmstrip-corsa.png`
(dopo) e `validation/filmstrip-corsa-prima.png` (prima), 12 fotogrammi laterali a 33 ms (`npm run filmstrip`).

| Comando | Esito |
| --- | --- |
| `npm run typecheck` | ok |
| `npm test` | 195/195 (18 file; nuovo `tests/runSwing.test.ts`: forma del ciclo, continuità a stacco e atterraggio, margine dal suolo, miscela con la camminata, braccia) |
| `npm run validate` | 4/4 (60 s con tutti i criteri, locomozione/recupero, squadra, passo nel solver) |
| `npm run build` | ok |
| `npm run smoke` / `smoke:gait` / `smoke:team` | ok / 7/7 / 20/20, nessun errore di console o pagina |

Corsa nel solver (scenario corsa orientata + frenata): volo 16,3 % (prima 12,8 %), scorrimento per
appoggio medio 18,8 mm e massimo 58,1 mm (prima 12,5 / 32,8; tolleranza 60 mm, non modificata),
penetrazione massima 7,5 mm (prima 10,6). Corsa a regime (2 m/s, misura di sviluppo): scorrimento massimo
per appoggio ~29 mm. Andature a piedi invariate.

## Postura reattiva, camminata a 360° e corsa orientata (KDP-75, 20 dicembre 2026)

Stesso ambiente e stessi semi delle sezioni successive (`dt = 0,001 s`). Descrizione, definizione
dello slittamento, tabella completa delle misure nel solver e tolleranze: [`LOCOMOZIONE.md`](LOCOMOZIONE.md)
§0 (in particolare §0.7 e i limiti residui in §0.8). Prove grezze: `validation/gait.json`,
`validation/results.json`, `validation/smoke-gait.json` e gli screenshot dei nuovi stati.

| Comando | Esito |
| --- | --- |
| `npm run typecheck` | ok |
| `npm test` | **189/189 test superati** (17 file; nuovi `locomotionState` — stato locomotorio deterministico — e `gaitSolver` — passo misurato nel solver) |
| `npm run validate` | **4/4 superati**: 60 s (30 criteri, tutti ✅), locomozione/recupero, squadra, passo nel solver (`gait.json`) |
| `npm run build` | ok; bundle JS 1,74 MB (459 kB gzip) |
| `npm run smoke` | **ok**, 24 controlli booleani tutti veri, 0 errori in console e di pagina |
| `npm run smoke:gait` | **ok**, 7/7: attesa reattiva, camminata laterale a 4 km/h con yaw invariato, ri-orientamento, corsa con volo, frenata e ritorno in attesa (HUD e screenshot) |
| `npm run smoke:team` | **ok**, 20/20 |

**Criteri della validazione lunga cambiati e perché.** La corsa sul posto non esiste più: i criteri
`joggingFlightPhase` (volo > 15 %), `joggingAlternation` e `joggingNoDoubleSupport` presupponevano la
corsa saltellata e sono sostituiti da `gaitNoRunningFlight` (volo < 2 % del tempo d'andatura, misurato
sui contatti del solver), `gaitAlternation` (≥ 1,5 cambi d'appoggio singolo al secondo d'andatura),
`gaitDoubleSupport` (doppio appoggio > 5 %) e `gaitNoRunStates` (nessuno stato di corsa o frenata nel
palleggio). Gli stati foglia attesi sono quelli della nuova statechart (`walking.*`, `jumping.*`).
Misurato: volo 1,0 %, appoggio singolo 79,9 %, doppio 19,1 %, 37 cambi d'appoggio; 34 rilanci, 0
palle perse, ricezione 11–21 mm dal punto ideale, inseguimento del riferimento ≤ 1,8 cm.

**Difetto trovato dalla validazione e corretto.** Con gli appoggi d'attesa a ±12 cm la prima esecuzione
dava volo 2,2 % (> 2 %): alla ripresa dopo il salto (appoggi riancorati, fase ferma) uno stacco
anticipato del piede fuori portata e lo stacco a fine appoggio dell'altro cadevano nello stesso tick,
con entrambi i piedi in oscillazione per 0,1–0,15 s (diagnosi per stato: 272 dei 353 tick di volo con
appoggio pianificato nullo in `walking`). Ora a piedi un piede si stacca solo se l'altro è a terra; test
di regressione in `tests/locomotionState.test.ts` (fallisce senza la correzione). Il criterio non è
stato allentato.

**Slittamento in appoggio (solver).** Attesa: scorrimento ≤ 4,5 mm per appoggio, spostamento netto
nullo; camminata a 4 km/h avanti/laterale/diagonale/indietro con yaw 0,6 rad: 1,5–2,6 cm medi, ≤ 4,8 cm
per appoggio; rotazione 1,5 rad/s: 1,7 / 2,8 cm; corsa orientata e frenata: 1,3 / 3,3 cm; penetrazione
≤ 10,6 mm (corsa), ≤ 7,1 mm a piedi; valori finiti, salto dei target articolari < 0,35 rad per tick.

**Ambiente dello smoke.** Chromium 160 headless (SwiftShader) con librerie di sistema e font estratti
localmente (`LD_LIBRARY_PATH`, `FONTCONFIG_FILE`) perché il contenitore non li fornisce; senza font la
pagina del prototipo fa chiudere il renderer.

## La palla persa resta nel mondo e rimbalza (KDP-65, 18 dicembre 2026)

Stesso ambiente e stessi semi della sezione successiva. Una palla persa che cade a terra non viene
più riciclata: rimbalza e continua il suo moto con le caratteristiche di un pallone da pallavolo,
mentre una nuova palla compare come prima. Descrizione: [`LOCOMOZIONE.md`](LOCOMOZIONE.md) §7
(«La palla persa resta nel mondo», «Pallone da pallavolo libero») e §10 (limiti).

| Comando | Esito |
| --- | --- |
| `npm run typecheck` | ok |
| `npm test` | **106/106 test superati** (nuovi in `solver`: rimbalzo, deposito, parametri del pallone libero; esteso `recovery`) |
| `npm run validate` | **2/2 superati**: 60 s (27 criteri, tutti ✅) e locomozione/recupero con le misure dei palloni a terra |
| `npm run build` | ok; bundle JS 1,68 MB (438 kB gzip) |
| `npm run smoke` | **ok**, 22 controlli (nuovo `lostBallStaysInWorld`), 0 errori in console e di pagina |

**Pallone libero.** Prova di caduta nel solver: coefficiente di restituzione sul pavimento 0,75–0,77
a 2–4,4 m/s, contatto 7–8 ms. Nella validazione di 60 s con 4 palle rese irraggiungibili, le 4 palle
perse hanno al primo rimbalzo una restituzione di 0,71–0,77 (impatto a 5,7–8,2 m/s) e poi 11–12
rimbalzi. L'apice dopo il primo rimbalzo è tra 0,86 e 1,77 m sopra il pavimento. A fine prova sono
a 10–37 m dal punto di perdita, ferme o in rotolamento lento: la deriva forzata dà ~3,4 m/s
orizzontali e non ci sono pareti. Sono ancora tutte nel mondo (`groundBalls = 4`). Nessuna presa né
forza sulla palla persa prima del passaggio al deposito (`lostBallForceViolations = 0`); generazioni
2–5 tutte rilanciate; caduta fino al pavimento 0,19–0,41 s, nuova palla dopo 0,300 s, primo
contatto 0,857–0,859 s dopo la comparsa.

**Palleggio predefinito.** Il modello con la palla in gioco è fisicamente invariato. Le statistiche
del modello sono fissate a quelle di prima, altrimenti i palloni del deposito avrebbero dimezzato
`meaninertia` e cambiato la scala delle tolleranze del solver. I 48 gradi di libertà in più cambiano
solo l'arrotondamento (~1e-12 m dopo 6 s), ma il palleggio è caotico e in 60 s la traiettoria
differisce di poco. Numeri aggiornati della validazione lunga, con gli stessi esiti:

| Criterio | Soglia | Misurato (prima) | Esito |
| --- | --- | --- | --- |
| Rilanci consecutivi | ≥ 10 | **34** (34), stato finale `running` | ✅ |
| Apice vs target del ciclo | ±0,25 m | −0,143 … +0,155 m (−0,155 … +0,148) | ✅ |
| Ricezione vicino al punto ideale | ≤ 0,10 m | 6 … 16 mm (7 … 17) | ✅ |
| Il corpo si sposta davvero | > 0,2 m per volo e > 2 m in totale | 0,06–0,45 m per volo, percorso 10,6 m (uguale) | ✅ |
| Il corpo insegue il riferimento | < 5 cm, < 0,05 rad | 1,4 cm, 0,011 rad (1,1 cm, 0,012) | ✅ |
| Nessuna palla persa con la configurazione predefinita | 0 | 0 | ✅ |
| Contatto | ≤ 120 ms / ≤ 200 ms | 72 … 85 ms (71 … 87) | ✅ |
| Forze o vincoli sul pallone fuori da contatto/spinta | 0 | 0 tick su 57 228 di volo | ✅ |
| Balisticità del volo | a = g | errore max 1,3·10⁻¹⁴ m/s² | ✅ |
| Limiti articolari | < 0,05 rad | 0,018 rad (`spalla_abd_sx`; 0,014); 2 256 tick al finecorsa (2 619) | ✅ |
| Corsa: volo / doppio appoggio / alternanza | > 15 % / < 2 % / ≥ 120 | 28,6 % / 0 % / 162 | ✅ |
| Postura all'impatto, sguardo, contatti tra segmenti | invariati | palmi 0,23–0,26 m davanti e 0,22–0,30 m sopra la fronte; schiena 10,6–11,2°; sguardo 2,1–4,8°; compenetrazione 13,7 mm | ✅ |

Picco di forza delle mani 211–398 N: nessun rilascio per limite di forza (prima 1, a 411 N).
Moto manuale, rotazione e palleggio con yaw ≠ 0: stessi esiti (direzioni entro 0,8°, rotazione con
errore finale 0,001 rad, 23 rilanci e 0 perdite per yaw 2,0 e −2,8 rad, ricezione ≤ 16 mm).

**Smoke.** Dopo «Forza palla irraggiungibile» la palla persa resta visibile nella scena (mesh
`g_pallone_a_terra_1` attiva) e il pannello mostra «Palloni persi in campo: 1».
`screenshot-palloni-a-terra.png` è scattato in pausa 0,4 s dopo la comparsa della nuova palla: la
palla persa è a metà rimbalzo, con il centro a 1,8 m di quota, mentre la nuova scende sull'atleta.

## Locomozione parametrica e recupero del pallone (KDP-65, 16 dicembre 2026)

Ambiente: Linux 6.12 (Debian 13), AMD EPYC 9354P, Node.js 24.24.0. Seme dei target 20261214, seme
della deriva 20261216, `dt = 0,001 s`. Prove grezze: `validation/results.json` (60 s),
`validation/locomotion.json` (moto manuale, palleggio con yaw ≠ 0, recupero), `validation/smoke.json`
e gli screenshot `screenshot-manuale.png` e `screenshot-recupero.png`. Descrizione di API, parametri e
limiti: [`LOCOMOZIONE.md`](LOCOMOZIONE.md). Le sezioni successive di questo file descrivono la
versione precedente (bacino con il solo `root_z`): restano valide per ciò che non è cambiato, i numeri
aggiornati sono questi.

| Comando | Esito |
| --- | --- |
| `npm run typecheck` | ok |
| `npm test` | **102/102 test superati** (12 file; nuovi: `planarMotion`, `intercept`, `locomotion`, `recovery`; aggiornati `machine` e `solver`) |
| `npm run validate` | **2/2 superati**: 60 s (27 criteri, tutti ✅) e locomozione/recupero |
| `npm run build` | ok; bundle JS 1,67 MB (436 kB gzip) |
| `npm run smoke` | **ok** (exit 0), 0 errori in console e di pagina; Chromium 160 headless, SwiftShader |

### Validazione lunga (5 s di riscaldamento + 60 s misurati)

| Criterio | Soglia | Misurato | Esito |
| --- | --- | --- | --- |
| Rilanci consecutivi | ≥ 10 | **34**, stato finale `running` | ✅ |
| Apice vs target del ciclo | ±0,25 m | −0,155 … +0,148 m | ✅ |
| Ricezione vicino al punto ideale (nuovo, sostituisce «errore orizzontale dall'asse fisso ≤ 0,20 m») | ≤ 0,10 m | 7 … 17 mm | ✅ |
| Deriva orizzontale reale (nuovo) | max > 0,1 m/s | estratta 0,04–0,27 m/s | ✅ |
| Deriva realizzata in presa (nuovo) | scarto ≤ 0,05 m/s | effettiva 0,04–0,25 m/s, scarto max 0,034 m/s | ✅ |
| Il corpo si sposta davvero (nuovo) | > 0,2 m per volo e > 2 m in totale | 0,06–0,45 m per volo, percorso 10,6 m | ✅ |
| Il corpo insegue il riferimento (nuovo) | < 5 cm, < 0,05 rad | 1,1 cm, 0,012 rad | ✅ |
| Nessuna palla persa con la configurazione predefinita (nuovo) | 0 | 0 (inseguimento: 56 969 tick `tracking`, 0 `unreachable`) | ✅ |
| Contatto | ≤ 120 ms / ≤ 200 ms | 71 … 87 ms | ✅ |
| Forze o vincoli sul pallone fuori da contatto/spinta (anche a palla persa) | 0 | 0 tick su 57 240 di volo | ✅ |
| Balisticità del volo | a = g | errore max 1,3·10⁻¹⁴ m/s² | ✅ |
| Limiti articolari | < 0,05 rad | 0,014 rad (`spalla_abd_sx`); 2 619 tick con un giunto al finecorsa | ✅ |
| Corsa: volo / doppio appoggio / alternanza | > 15 % / < 2 % / ≥ 120 | 28,4 % / 0 % / 162 | ✅ |
| Target, braccia a riposo e pronte con margine, postura all'impatto, sguardo, contatti tra segmenti, stati visitati | invariati | tutti superati: margine 0,256–0,259 s; palmi 0,22–0,26 m davanti e 0,22–0,30 m sopra la fronte; schiena 10,6–11,1°; sguardo 2,4–5,1°; compenetrazione tra segmenti 14 mm | ✅ |

Altre misure: picco di forza delle mani 211–411 N, con **1 rilascio anticipato per limite di forza**
(400 N) su 34 cicli: il rilancio è comunque riuscito. Velocità del piede in appoggio: mediana
0,06 m/s, p95 0,50 m/s. Tick: p50 0,175 ms, p95 0,269 ms.

**Criteri cambiati e perché.** (1) L'errore orizzontale dall'asse fisso non ha più senso: la deriva
sposta volutamente il pallone e l'asse segue il corpo. Lo sostituisce la distanza tra pallone e punto
ideale al contatto, con soglia più stretta (0,10 m invece di 0,20 m). (2) «Nessuna caduta» resta
come `noBallLossDefault` (0 palle perse con la configurazione predefinita): la perdita non ferma più
la simulazione, ma nel percorso predefinito non deve accadere. (3) Il controllo dei limiti articolari
esclude `root_yaw`, che per progetto è illimitato. Nessuna soglia su contatti, stabilità o forze è
stata allentata.

**Finecorsa di spalla.** Con la deriva le frenate asimmetriche sono più frequenti; il vincolo di
presa stringe i palmi verso l'interno e porta la spalla al finecorsa di adduzione. Con
`solreflimit` predefinito (0,02 s) la compenetrazione del finecorsa arrivava a 0,067–0,095 rad
secondo il seme (versione precedente: 0,013–0,024 rad). Due correzioni del controllore riducono la
causa: feedforward della velocità orizzontale dei palmi, e riferimento orizzontale in presa che
parte dalla velocità dei palmi prima dell'urto. La compenetrazione residua dipendeva dalla
cedevolezza del finecorsa, che ora è rigido come quello dei polsi (0,004 s): 0,014–0,018 rad su 5
semi.

### Locomozione e recupero (`validation/locomotion.json`)

- **Direzioni manuali** (yaw 0,6 rad, 1 m/s, riferimento locale): direzione dello spostamento a
  regime entro 0,8° per 0°, 45°, 90°, 135°, 180°, −135°, −90°, −37° e 253°. Errore medio della
  direzione istantanea della velocità del bacino 0,3–5,1°, oscillazione dovuta al passo. Yaw invariato
  durante le traslazioni (|Δyaw| ≤ 0,012 rad). Inseguimento del riferimento ≤ 1,7 cm.
- **Rotazione**: da 0,60 a −2,60 rad lungo il percorso breve (+3,08 rad, attraverso ±π), errore
  finale 0,001 rad, velocità angolare misurata massima 2,23 rad/s (limite del riferimento 2 rad/s;
  l'eccesso è l'errore d'inseguimento dell'attuatore).
- **Palleggio automatico con yaw ≠ 0** (40 s ciascuno, dopo una rotazione): yaw 2,0 rad → 23 rilanci,
  0 perdite, ricezione 7–12 mm; yaw −2,8 rad → 23 rilanci, 0 perdite, ricezione 5–17 mm.
- **Recupero**: 60 s con 4 rilanci resi irraggiungibili (deriva 2 m/s) → 4 perdite (`missed`),
  braccia mai alzate in ricezione durante il volo perso (restano in `rest`, oscillazione della
  corsa) né alla perdita (`recover` da braccia basse: palmi ≤ 0,86 m, senza la ritrazione alla quota
  di presa che prima li portava a ~1,65 m verso il pallone), caduta fino al pavimento in
  0,183–0,422 s (più lunga quando il pallone urta fisicamente una mano o una coscia lungo i fianchi;
  z a terra 0,088–0,095 m), nuova palla dopo 0,300 s a
  5,624 m sopra il punto ideale, primo contatto reale 0,857–0,859 s dopo la comparsa, generazioni
  2–5 tutte rilanciate con successo, stato sempre `running`, nessuna presa o forza a palla persa,
  tempo globale continuo. Massima distanza del corpo dall'origine 3,20 m.

### Smoke test (Chromium, SwiftShader, 1–2 fps)

Tutti i controlli precedenti superati, più: l'atleta si sposta in automatico (spostamento massimo
per volo 0,41 m, ricezione ≤ 10 mm); il pulsante «Forza palla irraggiungibile» produce perdita →
caduta → nuova palla → ripresa (HUD «n. 1 · Persa · in caduta», poi «n. 2 · in gioco», «1 / 1»);
i controlli manuali (direzione 37° nel mondo, 1 m/s, yaw fisso 90°) danno direzione misurata 37,3°,
yaw 90,0° e HUD «90°»; il ritorno in automatico funziona. Lo smoke ha richiesto le librerie di
sistema di Chromium e i font estratti senza root in una cartella temporanea (`LD_LIBRARY_PATH`,
`FONTCONFIG_FILE`), come nella versione precedente.

---

# Validazione della versione precedente (14 dicembre 2026)

Data: 14 dicembre 2026. Ambiente: Linux 6.12 (Debian 13), AMD EPYC 9354P, Node.js 24.24.0,
npm 11.19.1. Prove grezze in [`validation/`](validation/): `results.json` (60 s simulati, ogni
ciclo, tempi per stato), `smoke.json` (browser), screenshot.

Versione verificata: **seconda versione del prototipo, con Babylon.js al posto di Three.js** e
texture procedurali per atleta, pallone e parquet (richiesta del 14 dicembre 2026). Modello,
solver, controllore, cinematica inversa, macchina XState e telemetria sono gli stessi file della
versione [`ThreeJS_MuJoCo_XState`](../ThreeJS_MuJoCo_XState/) al commit `7477289`.

**Equivalenza della fisica**: `validation/results.json` di questa versione coincide con quello
della versione Three.js in ogni campo (cicli, apici, contatti, forze, stati, IK, contatti tra
segmenti), a parte i tempi di esecuzione del tick (p50 0,176 ms in entrambe; p95 0,273 ms contro
0,289 ms). Confronto eseguito con `diff` sui due JSON, esclusi data e tempi.

## Comandi eseguiti (installazione pulita)

Da `Research/PrototypeApps/BabylonJS_MuJoCo_XState`, dopo `rm -rf node_modules dist`:

| Comando | Esito |
| --- | --- |
| `npm ci` | ok, 0 vulnerabilità segnalate |
| `npm run typecheck` | ok (nessun errore `vue-tsc`) |
| `npm test` | **67/67 test superati** (7 file; 6 nuovi sulle texture) |
| `npm run validate` | **superato** (1/1), tutti i 22 criteri sotto |
| `npm run build` | ok; `dist/assets/mujoco-*.wasm` con SHA-256 identico al pacchetto; bundle JS 1,64 MB (425 kB gzip), quasi tutto Babylon.js |
| `npm run smoke` | **ok** (exit 0), nessun errore in console |

Test con il **solver reale** (`tests/solver.test.ts`, MuJoCo WASM caricato in Node): modello
(masse, dimensioni, `dt`, testa a 1,80 m, inerzie, limiti, smorzamento, attuatori finiti,
identificatori per nome), volo balistico analitico, rilevazione NaN/Inf, palleggio di 20 s con
≥ 10 rilanci nei limiti e senza assistenza in volo, target diversi per ciclo entro ±1 m, braccia
a riposo in ogni volo e pronte con margine ≥ 0,25 s, tutti gli stati di corsa, braccia e pallone
attraversati nel registro delle transizioni, limiti articolari, pausa/ripresa, reset ripetuto
deterministico (stato identico bit a bit dopo 3 reset, target compresi), anomalie leggibili
senza reset occulto (pallone mancato, target irraggiungibile, timeout di contatto),
divergenza → `error`.

Cinematica inversa generica (`tests/bodyIK.test.ts`, 15 test, solver reale):
- coppie di segmenti sorvegliate uguali ai filtri di collisione del modello (pallone escluso,
  tronco↔cosce escluse);
- palmo su un bersaglio raggiungibile con errore < 2 mm, riferimenti entro i limiti e stato del
  solver **non modificato** (confronto bit a bit di `qpos`);
- anello chiuso: con i soli comandi agli attuatori (feedforward di gravità) il palmo fisico
  arriva entro 2 cm dal bersaglio in 1,2 s;
- bersaglio fuori portata → non realizzabile, motivi dichiarati, nessun valore non finito;
- palmo verso l'interno della coscia → si ferma alla distanza minima (motivo `contatto`); due palmi
  chiesti nello stesso punto → nessuna compenetrazione nella soluzione;
- velocità: J·q̇* riproduce la velocità richiesta (differenze finite);
- sola accelerazione: riferimento integrato una volta per tick (½·a·t² dopo 100 tick, anche con un
  ricalcolo nello stesso tick);
- sguardo: allineamento di un asse entro 0,05 rad e feedforward di velocità angolare
  ω = t × ṫ / |t|²;
- giunto al limite fermato e dichiarato (`limiteArticolare`);
- carichi esterni: la variazione del feedforward è esattamente −Jᵀ·f;
- braccia come volontà sui palmi: pose realizzabili, ramo con i gomiti aperti, distanza minima
  rispettata;
- simulazione completa: lo stato dello sguardo passa da «non richiesto» a «realizzabile» o «al
  limite», compenetrazione tra segmenti < 3 cm.

Texture (`tests/textures.test.ts`, 6 test, con le primitive reali di Babylon e il `geom_quat`
reale di MuJoCo):
- la mappa UV ricavata dai vertici di capsula e sfera Babylon ricostruisce la longitudine di ogni
  vertice (cos Δ > 0,999) e una posizione lungo l'asse con correlazione > 0,95 rispetto a z;
  la capsula ha `v` fuori da [0, 1], che la vista normalizza;
- frame del geom → frame del corpo: tronco ruotato di 180° attorno a x (longitudine specchiata,
  `s = 0` al bacino), braccia e gambe con `s = 0` al giunto;
- maglia del colore dell'uomo e numero bianco tutto contornato di nero, davanti e dietro, diverso per
  ogni uomo; manica vicino alla spalla, pelle verso il gomito;
- pallone: esattamente **18 pannelli** di pelle separati da cuciture (componenti connesse su una
  griglia 512 × 256 della sfera), cuciture più scure del centro del pannello.

Unità:
- cinematica: IK/FK (anche con gomiti aperti, polso a mano verticale e riferimento del tronco
  inclinato), apertura dei gomiti ridotta solo quanto basta a restare nei limiti della spalla;
- target gaussiano su 20 000 campioni: entro ±1 m, media ≈ 0, deviazione standard 0,315–0,335,
  ≈ 68 % entro ±σ; sequenza riproducibile dopo reset;
- tempo balistico all'impatto; fasi del passo (appoggio, volo, falcata); corsa saltellata;
  `vRilascio` (8,404 m/s da 1,80 m); ring buffer; accumulatore a passo fisso;
- macchina XState:
  - corsa: appoggio sx con ammortizzazione → spinta, volo, appoggio dx, volo;
  - palleggio in salto (KDP-72): raising → load → anticipate → contact → push → release → land →
    raising → lowering → rest → raising; ripetizione ravvicinata a mani alte (land → raising → load,
    land → load); sul posto (variante) raising → anticipate dopo raiseDuration;
  - salto nel solver (`tests/jump.test.ts`): profilo continuo, contatti reali in volo con piedi
    staccati e bacino elevato, tronco quasi verticale, nessun teletrasporto né presa fuori fase,
    varianti (volo più lungo, sul posto), reset a metà volo, squadra (salta solo il ricevitore),
    palla irraggiungibile recuperata;
  - estensione delle braccia (KDP-73, `tests/jump.test.ts`): gomito flesso in preparazione e
    frenata, esteso nella spinta e nell'accompagnamento sopra la testa (confronti relativi per
    ciclo), nessun nuovo contatto mani-pallone dopo il rilascio (singolo, squadra, palla persa),
    varianti `followReach` e senza `follow` consumate;
  - pallone: in mano → salita → discesa; volo breve in cui la risalita interrompe la discesa;
  - pallone destinato a essere irraggiungibile: le braccia restano in `rest` (niente risalita) finché
    il piano non torna raggiungibile;
  - un contatto ha la precedenza sulle transizioni delle braccia nello stesso tick;
  - la history profonda conserva entrambe le sottomacchine in pausa;
  - timeout in tick, anomalie, errore fatale di caricamento, START ripetuti, albero degli stati.

## Validazione lunga: 5 s di riscaldamento + 60 s misurati (`npm run validate`)

Solver `@mujoco/mujoco` 4.1.0 single-thread, `dt = 0,001 s`, target nominale 5,40 m (testa
1,80 m), target estratto per ogni rilancio con σ = 1/3 m troncata a ±1 m (seme 20261214).
Stato finale: `running`, nessuna anomalia, 65,000 s simulati.

| Criterio | Soglia | Misurato | Esito |
| --- | --- | --- | --- |
| Rilanci consecutivi nei 60 s | ≥ 10 | **34** (nessuna interruzione) | ✅ |
| Apice vs target **del proprio ciclo** | ±0,25 m | −0,135 … +0,186 m (media +0,014 m); apici 4,55 … 6,19 m | ✅ |
| Errore orizzontale in volo (dall'asse di palleggio) | ≤ 0,20 m | 0,008 … 0,015 m (max per ciclo) | ✅ |
| Durata contatto (obiettivo) | ≤ 120 ms | 72 … 88 ms | ✅ |
| Durata contatto (massimo) | ≤ 200 ms | 88 ms | ✅ |
| NaN / Inf | nessuno | 0 | ✅ |
| Cadute del pallone / anomalie | nessuna | 0 | ✅ |
| Forze o vincoli sul pallone in volo | 0 | 0 tick su 57 221 tick di volo | ✅ |
| Balisticità del volo | a = g | errore max 6,6·10⁻¹⁵ m/s² | ✅ |
| Limiti articolari (dopo riscaldamento) | < 0,05 rad | 0,024 rad (`spalla_abd_sx`, limite soft) | ✅ |
| Corsa: fase di volo (0 piedi al suolo) | > 15 % dei tick | **28,8 %** | ✅ |
| Corsa: doppio appoggio | < 2 % dei tick | **0 %** (appoggio singolo 71,2 %) | ✅ |
| Corsa: alternanza dei piedi | ≥ 120 cambi in 60 s | **162** (= 2,7 passi/s) | ✅ |
| Target entro ±1 m dal nominale | tutti | 4,473 … 6,002 m | ✅ |
| Target variabili | escursione > 0,5 m | 1,53 m; deviazione campionaria 0,40 m su 34 cicli | ✅ |
| Braccia a riposo in ogni volo | `rest` raggiunto, palmi < 1,0 m | 34/34 cicli; palmi a 0,757 … 0,759 m | ✅ |
| Braccia pronte prima dell'impatto | ≥ 0,25 s | 0,256 … 0,259 s | ✅ |
| Schiena inclinata all'indietro all'impatto | > 5° | 10,6 … 11,1° | ✅ |
| Mani davanti e sopra la fronte all'impatto | > 0,05 m avanti, > 0,10 m sopra | 0,22 … 0,24 m avanti, 0,22 … 0,30 m sopra | ✅ |
| Sguardo verso il pallone all'impatto | < 15° | 2,2 … 6,6° (prima 0,0 … 3,0°, vedi sotto) | ✅ |
| Tutti gli stati foglia di corsa e pallone visitati | 15/15 | 15/15 | ✅ |
| **Compenetrazione tra segmenti del corpo** (contatti del solver) | < 3 cm | **13 mm**, solo mano↔mano in presa (3 223 tick con contatto) | ✅ |

Le righe «Corsa» sono misurate dai contatti piede↔suolo riportati dal solver a ogni tick.
Sguardo = asse +X del corpo `testa` (verso la visiera); fronte = centro della visiera; misure al
primo tick di ogni contatto.

Altre misure (per ciclo): velocità di rilascio 6,95 … 8,96 m/s a 2,04 … 2,10 m (adattata al
target del ciclo); picco di forza mani→pallone 211 … 371 N, media 300 N (limite di presa 400 N,
mai raggiunto; prima 210 … 341 N); impulso dell'assistenza orizzontale 0,11 … 0,23 N·s; durata
della presa = durata del contatto. Corsa: escursione verticale del bacino 7,6 cm, sollevamento dei
piedi 0,29 m. Gomiti durante il contatto ≈ 0,46 m nella versione precedente; non rimisurati qui.

**Effetto delle collisioni tra segmenti.** Senza collisioni, la stessa simulazione mostrava
compenetrazioni misurate con `mj_geomDistance` su 30 s:
- mani nelle cosce fino a 10,3 cm, nella posa zero del modello all'avvio;
- mani sovrapposte fino a 8,9 cm in presa: con un pallone che ricade da 6 m il vincolo
  palmo-pallone-palmo stringe i palmi finché si incrociano sotto il pallone;
- avambracci nel bacino fino a 3,6 cm.

Ora il solver le impedisce. La compenetrazione residua è la cedevolezza dei contatti morbidi
(13 mm mano↔mano sotto carico, con il contatto mano↔mano irrigidito); tronco↔cosce è esclusa per
costruzione. L'apice è un po' più disperso (prima −0,12 … +0,12 m) e il picco di forza un po' più
alto, perché le mani non possono più stringersi l'una dentro l'altra.

**Sguardo con l'IK generica.** In ricezione il collo segue la volontà «guarda il pallone»; per
l'87 % dei tick in cui è richiesta (39 914 su 43 264) il pallone è troppo alto e il collo resta
al limite di estensione, dichiarato nell'HUD. All'impatto la soluzione IK è esatta (errore 0°).
Lo scarto misurato di 2–7° è il ritardo fisico del collo, 0,06–0,10 rad, perché nell'ultimo istante
deve flettersi a ≈ 7 rad/s con un attuatore da 80 N·m. Con l'estensione fissa precedente lo
scarto era 0–3°, ma lo sguardo non seguiva il pallone.

Tempo trascorso negli stati in 65 s (`metrics.stateMachine.secondsInState`):
- corsa: appoggio sx 10,6 s di ammortizzazione + 10,6 s di spinta, volo dopo il sx 11,4 s;
  appoggio dx 10,6 + 10,5 s, volo dopo il dx 11,3 s;
- braccia: discesa 17,1 s, riposo 18,1 s, risalita 17,1 s, pronte 9,6 s;
- mani: contatto 1,7 s, spinta 1,3 s, rilascio 0,04 s;
- pallone: salita 30,9 s, discesa 31,1 s.

**Tutti i cicli sono assistiti** (`assisted = true`): la presa temporanea e l'assistenza
orizzontale descritte nel README sono parte integrante del rilancio. Il risultato non dimostra
un palleggio a solo contatto.

### Prestazioni della fisica

Durata di un tick completo (osservazione + XState + controllore con IK dello sguardo +
`mj_step` + controlli + telemetria e registro degli stati), Node 24, 65 000 tick: **p50 0,176 ms,
p95 0,289 ms** (≈ 18 % di un core a 1×; prima p50 0,082 ms). L'aumento viene dalla soluzione IK
dello sguardo a ogni tick in ricezione e dalle collisioni tra segmenti. Con le braccia sull'IK
generica (modalità sperimentale) il tick sale a ≈ 1,1 ms. Nel browser l'HUD mostra valori più alti: la risoluzione di `performance.now()`
nel browser (pagina non cross-origin-isolated) è grossolana, il valore va letto come limite
superiore.

### Scelta del passo

Nella versione precedente lo stesso scenario a `dt = 0,002 s` si fermava dopo 20,3 s (12 rilanci)
con `contactTimeout`; a 0,001 s completa 65 s. Resta quindi **0,001 s**, invariato anche a velocità
0,25× (verificato nei test dell'accumulatore). Il confronto a 0,002 s non è stato ripetuto in
questa versione.

### Messa a punto (cosa non funzionava e perché)

- Con la schiena inclinata l'IK in assi mondo incrociava le mani (le spalle ruotano con il
  tronco): i bersagli sono ora espressi nel riferimento del tronco misurato.
- Con le braccia in avanti l'apertura piena dei gomiti (0,40 rad) chiedeva rotazioni dell'omero
  oltre il fine corsa e la presa collassava: l'apertura è ridotta solo quanto serve.
- Alla quota di presa precedente (2,10 m) le spalle, più basse e arretrate, non avevano corsa
  per la spinta: quota di presa 2,08 m, inclinazione 0,18 rad, asse a +0,03 m.
- La spinta orizzontale del vincolo di presa (qualche newton) spostava la ricaduta di 10–18 cm:
  compensata nell'assistenza orizzontale (sempre ≤ 40 N, solo in presa).
- I picchi d'urto superavano il limite di presa (fino a 480 N, con 13–16 rilasci forzati per
  65 s): discesa delle mani sincronizzata con l'impatto, piano di frenata che parte dalla
  velocità delle mani e presa più cedevole (`solref` 0,02 s). Ora 0 rilasci forzati su 4 semi
  diversi in 65 s (verifica esplorativa, non inclusa in `results.json`).
- **Perdita di memoria WASM** (preesistente): `instabilityWarnings()` non eliminava i wrapper creati
  da `data.warning.get(i)`. L'heap cresceva di continuo: crescite misurate ai tick 14 229, 36 416
  e 63 040, che staccano le viste tipizzate già lette (`jnt_range` diventava vuoto e un test dava
  NaN). Ora i wrapper vengono eliminati: 0 crescite in 400 000 chiamate. Test e validazione
  copiano comunque le costanti del modello invece di tenerne le viste.
- **Braccia sull'IK generica** (`ik.armSolver = 'generic'`, sperimentale, non di default): i palmi
  seguono il riferimento entro pochi millimetri, ma il pallone resta indietro in spinta. Al primo
  rilancio raggiunge al massimo 7,34 m/s contro i 7,85 m/s richiesti, la presa supera il limite di
  forza e il pallone viene mancato. Varianti provate senza successo:
  - posa del polso risolta insieme alla spalla oppure rispetto al braccio misurato;
  - feedforward nullo, di gravità o di dinamica completa;
  - compensazione della reazione del pallone.

  Il controllore di contatto è tarato sulla dinamica dell'IK analitica (polso calcolato dalla
  posa misurata del braccio) e andrebbe rimesso a punto.

## Smoke test nel browser reale (`npm run smoke`)

| Voce | Valore |
| --- | --- |
| Browser | Chromium 160.0.8195.19 (headless shell, Playwright 1.66.0) |
| User agent | `Mozilla/5.0 (X11; Linux x86_64) … HeadlessChrome/160.0.8195.19` |
| Modalità GPU | **software**: ANGLE Vulkan su SwiftShader (nessuna GPU fisica nel contenitore) |
| WASM inizializzato e modello caricato | sì (HUD «Pronto») |
| Scena visibile | sì (canvas visibile, screenshot) |
| Errori console / errori pagina | 0 / 0 |
| Tastiera | primo Tab su «Avvia» (dopo aver tolto il `tabindex=1` che Babylon dà al canvas), contorno di focus visibile, Invio avvia |
| Cicli di frame attivi dopo avvio / dopo 3 reset+avvio | 1 / 1 |
| Pannello macchina a stati | foglie attive di corsa, pallone e braccia evidenziate; 8 transizioni elencate |
| Pausa all'impatto | l'HUD conserva le fasi («Contatto (frenata)», «Appoggio destro · ammortizzazione») |
| Sguardo IK nell'HUD all'impatto | «realizzabile» |
| Pausa: tempo simulato fermo per 0,7 s | sì; ripresa fa avanzare il tempo |
| Reset: torna a «Pronto», tempo 0 | sì |
| Frame rate osservato | **1–2 fps** (SwiftShader, 1400×900; misurati in tre esecuzioni) |

Screenshot:
- [`validation/screenshot-texture-atleta.png`](validation/screenshot-texture-atleta.png),
  [`validation/screenshot-texture-schiena.png`](validation/screenshot-texture-schiena.png):
  primi piani dell'atleta davanti e dietro (maglia e numero dell'uomo, pelle, capelli, occhiali,
  pantaloncini, polsini);
- [`validation/screenshot-texture-pallone.png`](validation/screenshot-texture-pallone.png):
  primo piano del pallone (pannelli di pelle, cuciture, marchio);
- [`validation/screenshot-apice.png`](validation/screenshot-apice.png): pausa a 5,20 m in
  salita verso il target del ciclo (5,55 m), braccia a riposo lungo i fianchi;
- [`validation/screenshot-contatto.png`](validation/screenshot-contatto.png): vista laterale
  ravvicinata durante il contatto, con schiena inclinata, sguardo IK rivolto al pallone e mani
  davanti e sopra la fronte;
- [`validation/screenshot-scheletro.png`](validation/screenshot-scheletro.png): scheletro e
  giunti durante la risalita delle braccia in ricezione, con il pallone in discesa;
- [`validation/screenshot-pronto.png`](validation/screenshot-pronto.png): stato «Pronto».

### Scostamenti dichiarati

- **Frame rate**: con il rendering software dell'ambiente di prova il frame rate è 1–2 fps
  (versione Three.js nello stesso ambiente: 2–5 fps; texture, normal map e ombre PCF pesano sul
  rasterizzatore software),
  lontano dall'obiettivo di 60 fps. Quando un frame supera 0,1 s, l'accumulatore scarta il tempo
  in eccesso (per progetto, niente recuperi illimitati): la simulazione procede più lenta del
  tempo reale ma con `dt` invariato, e nello smoke test si completano pochi rilanci (2 alla lettura,
  dopo ≈ 5 s di esecuzione misurata). La fisica con l'IK dello sguardo richiede ≈ 18 % di un core
  a 1×; le prestazioni su GPU reale **non sono state misurate** in questa sessione.
- **Browser**: verificato solo Chromium. Firefox, Safari ed Edge **non testati**.
- **Ambiente di prova**: il contenitore non aveva le librerie di sistema di Chromium né font;
  sono state estratte nella cartella di lavoro temporanea senza root (`apt-get` con stato locale,
  `apt-get download` + `dpkg-deb -x`, `LD_LIBRARY_PATH`, `FONTCONFIG_FILE`); il browser di
  Playwright in `PLAYWRIGHT_BROWSERS_PATH`. Su una macchina desktop normale non serve.
- **dt**: 0,001 s invece del valore iniziale proposto (0,002 s), con misura sopra.
- **Sguardo all'impatto**: 2,2–6,6° invece di 0–3°, per il ritardo fisico del collo (vedi sopra).
- **Gomiti**: con la schiena inclinata l'apertura dei gomiti in presa scende da ≈ 0,55 m a
  ≈ 0,46 m (sempre più larga delle spalle, 0,38 m) per restare nei limiti di rotazione della spalla.
