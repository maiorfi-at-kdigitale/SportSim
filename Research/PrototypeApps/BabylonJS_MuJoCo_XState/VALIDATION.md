# Validazione — esiti effettivi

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
- numero di maglia davanti al petto e sulla schiena, manica blu vicino alla spalla, pelle verso il
  gomito;
- pallone: esattamente **18 pannelli** di pelle separati da cuciture (componenti connesse su una
  griglia 512 × 256 della sfera), cuciture incassate di oltre 1 mm rispetto al centro del pannello.

Unità:
- cinematica: IK/FK (anche con gomiti aperti, polso a mano verticale e riferimento del tronco
  inclinato), apertura dei gomiti ridotta solo quanto basta a restare nei limiti della spalla;
- target gaussiano su 20 000 campioni: entro ±1 m, media ≈ 0, deviazione standard 0,315–0,335,
  ≈ 68 % entro ±σ; sequenza riproducibile dopo reset;
- tempo balistico all'impatto; fasi del passo (appoggio, volo, falcata); corsa saltellata;
  `vRilascio` (8,404 m/s da 1,80 m); ring buffer; accumulatore a passo fisso;
- macchina XState:
  - corsa: appoggio sx con ammortizzazione → spinta, volo, appoggio dx, volo;
  - palleggio: raising → anticipate → contact → push → release → lowering → rest → raising;
  - pallone: in mano → salita → discesa; volo breve in cui la risalita interrompe la discesa;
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
  primi piani dell'atleta davanti e dietro (divisa con numero 7, pelle, capelli, occhiali,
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
