# Validazione — esiti effettivi

Data: 13 dicembre 2026. Ambiente: Linux 6.12 (Debian 13), AMD EPYC 9354P, Node.js 24.24.0,
npm 11.19.1. Prove grezze in [`validation/`](validation/): `results.json` (60 s simulati, ogni
ciclo), `smoke.json` (browser), screenshot.

## Comandi eseguiti (installazione pulita)

Da `Research/PrototypeApps/ThreeJS_MuJoCo_XState`, dopo `rm -rf node_modules dist`:

| Comando | Esito |
| --- | --- |
| `npm ci` | ok, 0 vulnerabilità segnalate |
| `npm run typecheck` | ok (nessun errore `vue-tsc`) |
| `npm test` | **35/35 test superati** (4 file) |
| `npm run validate` | **superato** (1/1), tutti i criteri sotto |
| `npm run build` | ok; `dist/assets/mujoco-*.wasm` con SHA-256 identico al pacchetto |
| `npm run smoke` | **ok** (exit 0), nessun errore in console |

Test con il **solver reale** (`tests/solver.test.ts`, MuJoCo WASM caricato in Node): modello
(masse, dimensioni, `dt`, testa a 1,80 m, inerzie, limiti, smorzamento, attuatori finiti,
identificatori per nome), volo balistico analitico, rilevazione NaN/Inf, palleggio di 20 s con
≥ 10 rilanci nei limiti e senza assistenza in volo, limiti articolari, pausa/ripresa, reset
ripetuto deterministico (stato identico bit a bit dopo 3 reset), anomalie leggibili senza reset
occulto (pallone mancato, target irraggiungibile, timeout di contatto), divergenza → `error`.
Unità: IK/FK (anche con gomiti aperti/swivel e polso a mano verticale), corsa saltellata (sequenza appoggio sx → volo → appoggio dx → volo, nessuna gamba al suolo in volo), `vRilascio` (8,404 m/s da 1,80 m), ring buffer, accumulatore a
passo fisso (dt invariato a 0,25×, limite sottopassi, scarto del recupero), macchina XState
(regioni concorrenti, ciclo completo delle sei fasi, history in pausa, timeout in tick,
anomalie, errore fatale di caricamento, START ripetuti).

## Validazione lunga: 5 s di riscaldamento + 60 s misurati (`npm run validate`)

Solver `@mujoco/mujoco` 4.1.0 single-thread, `dt = 0,001 s`, target 5,40 m (testa 1,80 m).
Stato finale: `running`, nessuna anomalia, 65,000 s simulati.

| Criterio | Soglia | Misurato | Esito |
| --- | --- | --- | --- |
| Rilanci consecutivi nei 60 s | ≥ 10 | **34** (nessuna interruzione) | ✅ |
| Apice vs target | ±0,25 m | −0,113 … +0,139 m (media −0,007 m); apici 5,287 … 5,539 m | ✅ |
| Errore orizzontale in volo | ≤ 0,20 m | 0,018 … 0,066 m (max per ciclo) | ✅ |
| Durata contatto (obiettivo) | ≤ 120 ms | 63 … 68 ms | ✅ |
| Durata contatto (massimo) | ≤ 200 ms | 68 ms | ✅ |
| NaN / Inf | nessuno | 0 | ✅ |
| Cadute del pallone / anomalie | nessuna | 0 | ✅ |
| Forze o vincoli sul pallone in volo | 0 | 0 tick su 28 685 tick di volo | ✅ |
| Balisticità del volo | a = g | errore max 1,3·10⁻¹⁴ m/s² | ✅ |
| Limiti articolari (dopo riscaldamento) | < 0,05 rad | 0 rad | ✅ |
| Corsa: fase di volo (0 piedi al suolo) | > 15 % dei tick | **27,8 %** | ✅ |
| Corsa: doppio appoggio | < 2 % dei tick | **0 %** (appoggio singolo 72,2 %) | ✅ |
| Corsa: alternanza dei piedi | ≥ 120 cambi in 60 s | **162** (= 2,7 passi/s) | ✅ |

Le tre righe «Corsa» sono misurate dai contatti piede↔suolo riportati dal solver a ogni tick.

Altre misure (per ciclo): velocità di rilascio 8,01 … 8,29 m/s a 2,02 … 2,07 m; picco di forza
mani→pallone 169 … 377 N, mediana ≈ 205 N (limite di presa 400 N, mai raggiunto; due cicli su 34
oltre 300 N, quando l'atterraggio di un piede coincide con la frenata del pallone); impulso
dell'assistenza orizzontale 0,03 … 0,12 N·s; durata della presa = durata del contatto
(63–68 ms). Corsa: escursione verticale del bacino 7,4 cm, sollevamento dei piedi 0,29 m.
Gomiti aperti: distanza tra i gomiti durante il contatto ≈ 0,55 m (mediana; 0,38 m con la
versione precedente, pari alla larghezza delle spalle). Durante il
riscaldamento (primo impatto dal lancio iniziale a 3 m) i polsi superano il limite di 0,015 rad
per pochi ms (vincolo di limite soft di MuJoCo); il test a 20 s accetta < 0,05 rad.

**Tutti i cicli sono assistiti** (`assisted = true`): la presa temporanea e l'assistenza
orizzontale descritte nel README sono parte integrante del rilancio. Il risultato non dimostra
un palleggio a solo contatto.

### Prestazioni della fisica

Durata di un tick completo (osservazione + XState + controllore + `mj_step` + controlli +
telemetria), Node 24, 65 000 tick: **p50 0,063 ms, p95 0,104 ms** (≈ 70 ms di CPU per secondo
simulato, cioè ≈ 7 % di un core a 1×). Nel browser l'HUD mostra p50/p95 ≈ 0,2–1,1 ms: la
risoluzione di `performance.now()` nel browser (pagina non cross-origin-isolated) è grossolana,
il valore va letto come limite superiore.

### Scelta del passo

La specifica proponeva `dt = 0,002 s` da confermare. Con la configurazione finale lo stesso
scenario a 0,002 s si ferma dopo 0,65 s con `contactTimeout` (presa rigida e polsi con
armatura ridotta non sono stabili a quel passo); a 0,001 s completa 65 s e 37 rilanci.
Adottato quindi **0,001 s**, invariato anche a velocità 0,25× (verificato nei test
dell'accumulatore).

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
| Pausa: tempo simulato fermo per 0,7 s | sì; ripresa fa avanzare il tempo |
| Reset: torna a «Pronto», tempo 0 | sì |
| Frame rate osservato | **2–7 fps** (SwiftShader, 1400×900) |

Screenshot: [`validation/screenshot-apice.png`](validation/screenshot-apice.png) (pausa a
5,14 m in salita verso l'apice, corpo intero e anelli target visibili),
[`validation/screenshot-scheletro.png`](validation/screenshot-scheletro.png) (vista scheletro e
giunti, HUD con apice 5,44 m, +0,04 m, contatto 68 ms),
[`validation/screenshot-pronto.png`](validation/screenshot-pronto.png).

### Scostamenti dichiarati

- **Frame rate**: con il rendering software dell'ambiente di prova il frame rate è 2–7 fps,
  lontano dall'obiettivo di 60 fps. Quando un frame supera 0,1 s, l'accumulatore scarta il tempo
  in eccesso (per progetto, niente recuperi illimitati): la simulazione procede più lenta del
  tempo reale ma con `dt` invariato, e nello smoke test si completano meno rilanci (1 in ≈ 10 s
  reali). La fisica da sola richiede ≈ 7 % di un core a 1×; le prestazioni su GPU reale **non
  sono state misurate** in questa sessione.
- **Browser**: verificato solo Chromium. Firefox, Safari ed Edge **non testati**.
- **Ambiente di prova**: il contenitore non aveva le librerie di sistema di Chromium né font;
  sono state estratte in `/tmp` senza root (`apt-get download` + `dpkg -x`, `LD_LIBRARY_PATH`,
  `FONTCONFIG_FILE`). Su una macchina desktop normale non serve.
- **dt**: 0,001 s invece del valore iniziale proposto (0,002 s), con misura sopra.
