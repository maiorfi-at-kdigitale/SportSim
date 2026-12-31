# Partita: campo, rete elastica e gioco di squadra (KDP-80 / KDP-81)

La modalità **Partita** è quella iniziale; «Allenamento» (cerchio di passaggi, da 1 a 6 uomini) resta
selezionabile dal pannello o con `?modo=allenamento`.

## Misure (FIVB, Regole ufficiali 2025-2028, regole 1 e 2)

Campo 18 × 9 m con linea centrale e linee d'attacco a 3 m, righe di 5 cm. Rete 9,5 × 1 m a maglie di
10 cm con nastro superiore, bande laterali, antenne di 1,8 m (80 cm sopra la rete) a strisce
bianche e rosse di 10 cm sulle linee laterali. Altezza predefinita 240 cm (richiesta del progetto; le
altezze regolamentari sono 243 cm maschile e 224 cm femminile). Riferimento grafico:
<https://www.laretesrl.it/reti-sportive/pallavolo/>.

## Impostazioni

| Voce | Valori | Effetto |
| --- | --- | --- |
| Uomini squadra A / B | 1–6 (predefinito 3) | prepara una nuova partita |
| Altezza della rete | 100–350 cm (240) | immediato |
| Tensione della maglia | 100–1000 N/m (400) | immediato; più bassa = rete più cedevole |

## Regole

* Al massimo 3 tocchi per possesso; mai due consecutivi dello stesso uomo (altrimenti punto
  all'avversario). Con un solo uomo il primo tocco va subito di là.
* Punto quando la palla tocca terra (dentro: punto all'altra metà campo; fuori: contro chi l'ha
  toccata per ultimo), tocca un'antenna, passa fuori dalle antenne o sotto la rete.
* A ogni nuovo lancio i giocatori tornano ai posti. Con almeno 3 uomini il primo è l'alzatore (a 1 m
  dalla rete, spalle alla rete); gli altri coprono in modo uniforme la seconda linea (3–9 m dalla rete).
* Toccare la rete con testa, busto, braccia o mani è fallo (punto all'avversario).

## Fondamentali: gli stessi dell'allenamento

La partita usa il ciclo di simulazione dell'allenamento (`Simulation.tick`): stesse statechart, stessi
anticipi sull'impatto, stessa presa del palleggio, stesso piano del bagher, stessa legge d'impatto della
schiacciata e stessa difesa assistita. Cambiano solo regole, rete, bersagli e decisioni. I modelli delle
mani sono quelli del commit `1b88f23` (nessuna superficie del palmo).

Questo sostituisce la richiesta precedente di colpi senza assistenza: come in allenamento, il palleggio
usa la presa, la schiacciata assegna l'uscita al contatto della mano e la sua difesa è assistita.

La schiacciata (in entrambe le modalità) trasferisce al pallone anche la velocità orizzontale del corpo.

## Alzata e rincorsa

* L'alzata è una campana con apice gaussiano (media 3,5 m, fra 3,35 e 3,75) la cui verticale cade entro
  i 3 m dalla rete nel campo di chi schiaccia, davanti allo schiacciatore di una distanza gaussiana
  (media 1,5 m, fra 0 e 3) presa rispetto a dove si trova quando l'alzata viene decisa. La mira si ferma a
  2,6 m dalla rete e la spinta orizzontale a 3,8 m/s (oltre, la presa del palleggio perde il pallone).
* L'impatto è a circa 3,1 m: il salto è quello dell'allenamento (il contatto a 3,5 m chiesto in
  precedenza coinciderebbe con l'apice medio dell'alzata).
* Un'alzata così dura circa 0,8 s, meno dell'anticipo dello stacco (1,07 s). La rincorsa parte quindi
  sull'alzata prevista, mentre il passaggio è ancora in volo, con gli anticipi dell'allenamento.
* Staccato il salto, lo schiacciatore adatta il punto d'impatto al pallone reale.
* In volo il corpo si ferma prima della rete.
* Se nessuno può arrivare ad attaccare, l'alzatore manda il pallone di là.

## Come decide un giocatore (`src/sim/volley/`)

| Livello | File | Contenuto |
| --- | --- | --- |
| Percezione | `perception.ts` | compagni e avversari (posizione, velocità, in volo), pallone (apice, quota, caduta), rete (passa, tocca e rimbalza, passa sotto, fuori dalle antenne), possesso e tocchi |
| Decisioni | `tactics.ts` | fase di squadra (ricezione, alzata, attacco, difesa, copertura) e scelte: chi riceve, chi alza, chi attacca, dove alzare, dove difendere e coprire |
| Azioni | `matchSimulation.ts` | ogni uomo ha un'azione (`receive`, `set`, `attack`, `freeBall`, `defend`, `cover`, `base`) eseguita con i fondamentali |

Un pallone avversario che cadrebbe oltre le linee si lascia cadere. Durante la rincorsa i difensori non
conoscono il bersaglio: leggono dove scende l'alzata e come è girato il busto.

Corsa per difendere, coprire e inseguire: 5,5 m/s e 11 m/s². La rincorsa della schiacciata resta a
2,5 m/s come in allenamento.

## Misure sulle partite simulate

16 partite 3 contro 3 da 40 s (98 scambi, 257 tocchi). Valori: 5°, 50° e 95° percentile al rilascio
dell'alzata.

| Grandezza | 5° | mediana | 95° |
| --- | --- | --- | --- |
| Apice dell'alzata [m] | 3,33 | 3,50 | 3,70 |
| Distanza dell'apice dalla rete [m] | 1,58 | 2,61 | 2,82 |
| Apice davanti allo schiacciatore, al rilascio [m] | 0,63 | 1,65 | 2,24 |
| Quota d'impatto della schiacciata [m] | 3,05 | 3,16 | 3,21 |

* 77 alzate, 47 schiacciate: 35 a punto diretto, 11 toccate dalla difesa (10 col corpo, 1 in bagher).
* 21 attacchi mancati (la mano non arriva sul pallone) e nessun fallo di rete.
* Calcolo in Node a 3+3: 0,7 ms per 1 ms simulato.

## Limiti

* Il muro non è ancora un fondamentale.
* Il root dei giocatori resta assistito (salto fino a circa 1,4 m), come in allenamento.
* **Rete.** Griglia di 96 × 11 nodi che si spostano solo perpendicolarmente alla rete, uniti dalla
  tensione dei fili; cavi superiore e inferiore 4 volte più tesi. Contatto morbido con il pallone,
  con smorzamento. Pali e tiranti sono solo disegnati.
* Circa un attacco su tre va a vuoto: l'alzata dura poco e lo stacco precede il tocco dell'alzatore.
* La difesa della schiacciata di rado tiene il pallone giocabile.
* La previsione del rimbalzo in rete è approssimata (25% della velocità orizzontale).

## Verifiche

`tests/volley.test.ts` (percezione e decisioni), `tests/court.test.ts`, `tests/net.test.ts`,
`tests/match.test.ts` (solver reale: 1-1, 2-2, 3-3, 1-4, 6-6, anticipi e alzate) e
`npm run smoke:match` (Chromium, `validation/smoke-match.json` e screenshot).

Codice: `src/sim/matchSimulation.ts`, `src/sim/volley/`, `src/sim/court.ts`, `src/sim/net.ts`,
`src/view/courtView.ts`, `src/ui/MatchPanel.vue`.

**Smoke generale (`npm run smoke`).** Il controllo `jumpArmsExtendedAfterPushShot` (modalità a un
uomo) può fallire secondo il salto che lo smoke cattura: la flessione del gomito in preparazione varia
fra 1,22 e 1,36 rad e la soglia richiede circa 1,30.
