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
* Ricezione in bagher, in palleggio se la palla scende quasi in verticale; alzata alta con apice mirato
  gaussiano fra 5 e 6 m (media 5,5); schiacciata con impatto attorno a 3,5 m.
* Attacca il compagno più vicino al punto di alzata; se l'alzata reale è fuori dalla sua portata
  subentra un altro, altrimenti il pallone si gioca in bagher o palleggio.

## Fisica dei colpi

Il codice imprime una velocità al pallone soltanto al lancio di sistema (e per sbloccare un pallone
fermo in alto). Ogni altra uscita è prodotta dal solver MuJoCo dall'urto con il corpo: avambracci uniti
(bagher), superfici dei palmi (`g_palmo_*`, palleggio e schiacciata) o qualunque altro segmento. Massa,
inerzia di braccia e polsi e cedimento delle articolazioni entrano nella risposta. Nessuna presa e
nessuna forza di assistenza sul pallone.

Il coordinatore decide solo come muovere il corpo: dall'uscita voluta ricava normale e velocità del
palmo (`solvePalmImpact`), e la cinematica inversa (`src/controller/palmStrike.ts`) porta braccia e
polsi su quella traiettoria, correggendo l'orientamento misurato. Il risultato può differire dal voluto.

I tocchi sono contati dai contatti reali. Doppio tocco dello stesso uomo e quarto tocco danno il punto
all'altra squadra. Un urto col busto o le gambe è un tocco a tutti gli effetti.

## Precisione della schiacciata

* Il braccio è inseguito in anello chiuso sugli angoli misurati (ritardo compensato e 20 ms di
  anteprima), con correzione più pronta dell'orientamento del palmo.
* Busto (fino a 0,4 rad) e corpo si dispongono secondo la spinta richiesta, così il palmo arriva
  centrato sul pallone; la velocità chiesta al palmo è il 120% di quella calcolata.
* L'attaccante sceglie solo tiri che sa eseguire: caduta oltre 3,5 m dalla rete, a 1,5 m dalle linee
  laterali, entro 0,65 rad dalla fronte, con 30 cm di franco sul nastro.

## Difesa della schiacciata

Durante la rincorsa i difensori non conoscono il bersaglio scelto: usano il punto in cui scende
l'alzata e la rotazione del busto dello schiacciatore (`readAttack`, coefficienti ricavati dalle
schiacciate simulate), si dispongono affiancati a profondità diverse e uniscono le mani. L'alzatore
resta a rete. Partito il colpo, chi va sul pallone si allunga alla velocità di corsa anche a braccia
unite.

## Misure sulle partite simulate

32 partite 3 contro 3 da 40 s (537 colpi, 201 scambi):

* 55 schiacciate: 23 punti, 9 toccate dalla difesa (6 col corpo, 3 in bagher), 21 errori, 2 senza
  esito a fine partita;
* errore di velocità d'uscita della schiacciata (vettore): mediana 3,6 m/s (prima 7,0 su 46
  schiacciate, con 15 punti e 1 difesa).

## Limiti

* Il muro non è ancora un fondamentale.
* La schiacciata resta il colpo meno preciso: circa due su cinque finiscono in errore.
* La difesa tocca il pallone più spesso, ma di rado lo tiene giocabile.
* Molti scambi finiscono per errore d'esecuzione (palla fuori o fuori dalle antenne).
* Il root dei giocatori resta assistito (salto fino a circa 1,4 m), come in allenamento.
* La superficie del palmo è un piatto di 15 × 19 cm senza attrito: il pallone non prende effetto.
* **Rete.** Griglia di 96 × 11 nodi che si spostano solo perpendicolarmente alla rete, uniti dalla
  tensione dei fili; cavi superiore e inferiore 4 volte più tesi. Contatto morbido con il pallone,
  con smorzamento. Pali e tiranti sono solo disegnati.
* Corsa in partita: 5,5 m/s, accelerazione 11 m/s² (allenamento 2,5 m/s).
* Prestazioni in Node (un tick = 1 ms simulato): 0,32 ms con 1+1, 0,73 ms con 3+3, 1,35 ms con 6+6:
  a 6 contro 6 la simulazione va più lenta del tempo reale.

## Verifiche

`tests/court.test.ts`, `tests/net.test.ts`, `tests/match.test.ts` (solver reale: 1-1, 2-2, 3-3, 1-4,
6-6) e `npm run smoke:match` (Chromium, `validation/smoke-match.json` e screenshot).

Codice: `src/controller/palmStrike.ts`, `src/sim/court.ts`, `src/sim/net.ts`, `src/sim/matchSimulation.ts`, `src/view/courtView.ts`,
`src/ui/MatchPanel.vue`.

**Smoke generale (`npm run smoke`).** Il controllo `jumpArmsExtendedAfterPushShot` (modalità a un
uomo) può fallire secondo il salto che lo smoke cattura: la flessione del gomito in preparazione varia
fra 1,22 e 1,36 rad e la soglia richiede circa 1,30. La fisica dell'allenamento è identica, bit per
bit, a quella precedente la partita.
