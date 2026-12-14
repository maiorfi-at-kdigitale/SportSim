# Validazione — esiti effettivi

Data: 14 dicembre 2026. Ambiente: Linux 6.12 (Debian 13), AMD EPYC 9354P, Node.js 24.24.0,
npm 11.19.1. Prove grezze in [`validation/`](validation/): `results.json` (60 s simulati, ogni
ciclo, tempi per stato), `smoke.json` (browser), screenshot.

Versione verificata: braccia a riposo durante il volo e risalita anticipata, schiena inclinata
con contatto davanti alla fronte, target gaussiano per rilancio, sottomacchine XState di corsa e
gestione del pallone (richiesta del 14 dicembre 2026).

## Comandi eseguiti (installazione pulita)

Da `Research/PrototypeApps/ThreeJS_MuJoCo_XState`, dopo `rm -rf node_modules dist`:

| Comando | Esito |
| --- | --- |
| `npm ci` | ok, 0 vulnerabilità segnalate |
| `npm run typecheck` | ok (nessun errore `vue-tsc`) |
| `npm test` | **46/46 test superati** (5 file) |
| `npm run validate` | **superato** (1/1), tutti i 21 criteri sotto |
| `npm run build` | ok; `dist/assets/mujoco-*.wasm` con SHA-256 identico al pacchetto |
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
| Apice vs target **del proprio ciclo** | ±0,25 m | −0,120 … +0,124 m (media +0,009 m); apici 4,47 … 6,00 m | ✅ |
| Errore orizzontale in volo (dall'asse di palleggio) | ≤ 0,20 m | 0,005 … 0,017 m (max per ciclo) | ✅ |
| Durata contatto (obiettivo) | ≤ 120 ms | 74 … 84 ms | ✅ |
| Durata contatto (massimo) | ≤ 200 ms | 84 ms | ✅ |
| NaN / Inf | nessuno | 0 | ✅ |
| Cadute del pallone / anomalie | nessuna | 0 | ✅ |
| Forze o vincoli sul pallone in volo | 0 | 0 tick su 57 239 tick di volo | ✅ |
| Balisticità del volo | a = g | errore max 9,9·10⁻¹⁵ m/s² | ✅ |
| Limiti articolari (dopo riscaldamento) | < 0,05 rad | 0,029 rad (`polso_dev_sx`, limite soft) | ✅ |
| Corsa: fase di volo (0 piedi al suolo) | > 15 % dei tick | **28,9 %** | ✅ |
| Corsa: doppio appoggio | < 2 % dei tick | **0 %** (appoggio singolo 71,1 %) | ✅ |
| Corsa: alternanza dei piedi | ≥ 120 cambi in 60 s | **162** (= 2,7 passi/s) | ✅ |
| Target entro ±1 m dal nominale | tutti | 4,473 … 6,002 m | ✅ |
| Target variabili | escursione > 0,5 m | 1,53 m; deviazione campionaria 0,40 m su 34 cicli | ✅ |
| Braccia a riposo in ogni volo | `rest` raggiunto, palmi < 1,0 m | 34/34 cicli; palmi a 0,757 … 0,759 m | ✅ |
| Braccia pronte prima dell'impatto | ≥ 0,25 s | 0,256 … 0,259 s | ✅ |
| Schiena inclinata all'indietro all'impatto | > 5° | 10,5 … 11,0° | ✅ |
| Mani davanti e sopra la fronte all'impatto | > 0,05 m avanti, > 0,10 m sopra | 0,24 … 0,26 m avanti, 0,23 … 0,31 m sopra | ✅ |
| Sguardo verso il pallone all'impatto | < 15° | 0,0 … 3,0° | ✅ |
| Tutti gli stati foglia di corsa e pallone visitati | 15/15 | 15/15 | ✅ |

Le righe «Corsa» sono misurate dai contatti piede↔suolo riportati dal solver a ogni tick.
Sguardo = asse +X del corpo `testa` (verso la visiera); fronte = centro della visiera; misure al
primo tick di ogni contatto.

Altre misure (per ciclo): velocità di rilascio 6,84 … 8,75 m/s a 2,05 … 2,11 m (adattata al
target del ciclo); picco di forza mani→pallone 210 … 341 N, media 270 N (limite di presa 400 N,
mai raggiunto); impulso dell'assistenza orizzontale 0,11 … 0,24 N·s; durata della presa =
durata del contatto. Corsa: escursione verticale del bacino 7,6 cm, sollevamento dei piedi
0,29 m. Gomiti durante il contatto a ≈ 0,46 m (mediana; 0,43–0,51 m).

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

Durata di un tick completo (osservazione + XState + controllore + `mj_step` + controlli +
telemetria e registro degli stati), Node 24, 65 000 tick: **p50 0,082 ms, p95 0,141 ms**
(≈ 0,1 s di CPU per secondo simulato, cioè ≈ 10 % di un core a 1×; prima della modifica
p50 0,063 ms). Nel browser l'HUD mostra valori più alti: la risoluzione di `performance.now()`
nel browser (pagina non cross-origin-isolated) è grossolana, il valore va letto come limite
superiore.

### Scelta del passo

Con la configurazione attuale lo stesso scenario a `dt = 0,002 s` si ferma dopo 20,3 s
(12 rilanci) con `contactTimeout`; a 0,001 s completa 65 s. Resta quindi **0,001 s**, invariato
anche a velocità 0,25× (verificato nei test dell'accumulatore).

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

## Smoke test nel browser reale (`npm run smoke`)

| Voce | Valore |
| --- | --- |
| Browser | Chromium 160.0.8195.19 (headless shell, Playwright 1.66.0) |
| User agent | `Mozilla/5.0 (X11; Linux x86_64) … HeadlessChrome/160.0.8195.19` |
| Modalità GPU | **software**: ANGLE Vulkan su SwiftShader (nessuna GPU fisica nel contenitore) |
| WASM inizializzato e modello caricato | sì (HUD «Pronto») |
| Scena visibile | sì (canvas visibile, screenshot) |
| Errori console / errori pagina | 0 / 0 |
| Tastiera | primo Tab su «Avvia», contorno di focus visibile, Invio avvia |
| Cicli di frame attivi dopo avvio / dopo 3 reset+avvio | 1 / 1 |
| Pannello macchina a stati | foglie attive di corsa, pallone e braccia evidenziate; 8 transizioni elencate |
| Pausa all'impatto | l'HUD conserva le fasi («Spinta», «Appoggio destro · ammortizzazione») |
| Pausa: tempo simulato fermo per 0,7 s | sì; ripresa fa avanzare il tempo |
| Reset: torna a «Pronto», tempo 0 | sì |
| Frame rate osservato | **2–3 fps** (SwiftShader, 1400×900) |

Screenshot:
- [`validation/screenshot-apice.png`](validation/screenshot-apice.png): pausa a 5,14 m in
  salita verso il target del ciclo (5,55 m), braccia a riposo lungo i fianchi;
- [`validation/screenshot-contatto.png`](validation/screenshot-contatto.png): vista laterale
  ravvicinata durante la spinta, con schiena inclinata, viso rivolto alle mani e mani davanti e
  sopra la fronte;
- [`validation/screenshot-scheletro.png`](validation/screenshot-scheletro.png): scheletro e
  giunti durante la risalita delle braccia in ricezione, con il pallone in discesa e l'impatto
  previsto entro 0,42 s;
- [`validation/screenshot-pronto.png`](validation/screenshot-pronto.png): stato «Pronto».

### Scostamenti dichiarati

- **Frame rate**: con il rendering software dell'ambiente di prova il frame rate è 2–7 fps,
  lontano dall'obiettivo di 60 fps. Quando un frame supera 0,1 s, l'accumulatore scarta il tempo
  in eccesso (per progetto, niente recuperi illimitati): la simulazione procede più lenta del
  tempo reale ma con `dt` invariato, e nello smoke test si completano pochi rilanci (2 alla lettura,
  dopo ≈ 5 s di esecuzione misurata). La fisica da sola richiede ≈ 10 % di un core a 1×; le prestazioni su GPU reale **non
  sono state misurate** in questa sessione.
- **Browser**: verificato solo Chromium. Firefox, Safari ed Edge **non testati**.
- **Ambiente di prova**: il contenitore non aveva le librerie di sistema di Chromium né font;
  sono state estratte in `/tmp` senza root (`apt-get download` + `dpkg -x`, `LD_LIBRARY_PATH`,
  `FONTCONFIG_FILE`). Su una macchina desktop normale non serve.
- **dt**: 0,001 s invece del valore iniziale proposto (0,002 s), con misura sopra.
- **Gomiti**: con la schiena inclinata l'apertura dei gomiti in presa scende da ≈ 0,55 m a
  ≈ 0,46 m (sempre più larga delle spalle, 0,38 m) per restare nei limiti di rotazione della spalla.
