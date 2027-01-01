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
schiacciata e stessa difesa assistita. Cambiano solo regole, rete, bersagli, decisioni e la velocità al distacco dell'alzata. I modelli delle
mani sono quelli del commit `1b88f23` (nessuna superficie del palmo).

Questo sostituisce la richiesta precedente di colpi senza assistenza: come in allenamento, il palleggio
usa la presa, la schiacciata assegna l'uscita al contatto della mano e la sua difesa è assistita.

La schiacciata (in entrambe le modalità) trasferisce al pallone anche la velocità orizzontale del corpo.

## Chiamata, alzata e rincorsa

Alla ricezione alzatore e schiacciatore designato si «dicono» l'alzata, estratta a caso e mostrata nel
pannello (`Velocità schiacciata`, `Posizione schiacciata`).

| Parametro | Valori | Effetto |
| --- | --- | --- |
| Velocità | 1–10 | apice dell'alzata da 6 m (1) a 0,25 m sopra la quota d'impatto (10, primo tempo) |
| Posizione | da −5 a 5 | verticale dell'apice, 0,8 m per passo; −5 estremità sinistra guardando la rete |
| Fila | `R` (75%) o `P` (25%) | apice a 1,7 m dalla rete, oppure a 3,4 m (pipe, stacco dietro i 3 m) |

* **Limite fisico.** Dopo l'apice il pallone prosegue di lato. Se scenderebbe oltre le antenne, l'apice
  si avvicina al centro e il colpo avviene all'estremità (4,2 m). Con alzate alte le posizioni da ±3 a
  ±5 finiscono quindi colpite nello stesso punto.
* Lo schiacciatore designato va verso l'inizio della rincorsa già mentre il compagno riceve, con la
  corsa di partita. La rincorsa ha poi gli anticipi dell'allenamento sull'impatto: la sua partenza segue
  la durata dell'alzata.
* Le mani dell'alzatore spingono in verticale; al distacco il pallone riceve la velocità che porta
  l'apice sulla posizione voluta (la presa da sola non reggeva le alzate alte e laterali).
* Nelle alzate veloci l'impatto si mira fino a 12 cm più in basso.
* Staccato il salto, lo schiacciatore adatta il punto d'impatto al pallone reale. In volo il corpo si
  ferma prima della rete.
* Durante l'attacco i compagni dello schiacciatore restano dove sono (la copertura arriverà col muro).
* Se nessuno può arrivare ad attaccare, l'alzatore manda il pallone di là.

Questo sostituisce le richieste precedenti sull'apice medio a 3,5 m e sulla distanza gaussiana
dell'apice davanti allo schiacciatore.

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

24 partite 3 contro 3 da 40 s, 106 alzate, 85 schiacciate colpite (80%). Valori mediani; i tempi sono
rispetto al tocco dell'alzatore (negativi: prima).

| Velocità | Alzate | Colpite | Apice [m] | Partenza rincorsa [s] | Inizio piegata [s] | Impatto [s] |
| --- | --- | --- | --- | --- | --- | --- |
| 1–3 | 38 | 29 | 5,71 | +0,35 | +0,61 | 1,68 |
| 4–7 | 47 | 39 | 4,52 | −0,10 | +0,30 | 1,38 |
| 8–10 | 21 | 17 | 3,59 | −0,11 | −0,10 | 0,98 |

Le alzate veloci sono meno delle altre perché più spesso nessuno fa in tempo: il pallone va di là.

## Limiti

* Il muro non è ancora un fondamentale.
* Il root dei giocatori resta assistito (salto fino a circa 1,4 m), come in allenamento.
* **Rete.** Griglia di 96 × 11 nodi che si spostano solo perpendicolarmente alla rete, uniti dalla
  tensione dei fili; cavi superiore e inferiore 4 volte più tesi. Contatto morbido con il pallone,
  con smorzamento. Pali e tiranti sono solo disegnati.
* Circa un attacco su cinque va a vuoto.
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
