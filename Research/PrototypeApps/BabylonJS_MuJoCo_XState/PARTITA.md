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

* Al massimo 3 tocchi per possesso; mai due consecutivi dello stesso uomo. Con un solo uomo il primo
  tocco va subito di là.
* Punto quando la palla tocca terra (dentro: punto all'altra metà campo; fuori: contro chi l'ha
  toccata per ultimo), tocca un'antenna, passa fuori dalle antenne o sotto la rete.
* A ogni nuovo lancio i due schieramenti si rifanno su un cerchio centrato al centro del campo, di
  raggio estratto fra 5 e 6 m. Con almeno 3 uomini il primo è l'alzatore: a 1 m dalla rete, spalle
  alla rete.
* Ricezione in bagher, in palleggio se la palla scende quasi in verticale; alzata in palleggio (in
  salto o a terra secondo l'altezza, in bagher se la palla è bassa) con apice gaussiano fra 3 e 4 m
  (media 3,5) sopra un punto del rettangolo rete × profondità gaussiana 0–4 m (media 2) × linee
  laterali; schiacciata con bersaglio lontano dai difensori.

## Modello e limiti

* **Colpi assistiti.** La traiettoria d'uscita è calcolata (balistica, con errore casuale) e assegnata
  solo se l'uomo è arrivato sul pallone: entro 0,65 m (palleggio), 0,8 m (bagher), 0,9 m
  (schiacciata, solo in volo) o 1,3 m (difesa di una schiacciata, allungo). La forma esatta di mani e
  braccia non decide la direzione, e in partita il pallone non urta i corpi (niente muro né tocchi
  involontari).
* **Alzata.** Il punto estratto è allontanato dalla rete, se serve, perché il pallone non la superi
  prima del colpo; con un apice basso il contatto della schiacciata avviene poco sotto l'apice.
* **Rete.** Griglia di 96 × 11 nodi che si spostano solo perpendicolarmente alla rete, uniti dalla
  tensione dei fili; cavi superiore e inferiore 4 volte più tesi. Contatto morbido con il pallone,
  con smorzamento. Pali e tiranti sono solo disegnati.
* La corsa in partita è più veloce (3,6 m/s) che in allenamento (2,5 m/s).
* Molte schiacciate fanno punto: il bersaglio è scelto fra il terzo di punti più difficili.
* Prestazioni in Node (un tick = 1 ms simulato): circa 0,4 ms con 1+1 uomini, 0,9 ms con 3+3. Con
  più uomini, o su macchine lente, la simulazione può rallentare rispetto al tempo reale.

## Verifiche

`tests/court.test.ts`, `tests/net.test.ts`, `tests/match.test.ts` (solver reale: 1-1, 2-2, 3-3, 1-4,
6-6) e `npm run smoke:match` (Chromium, `validation/smoke-match.json` e screenshot).

Codice: `src/sim/court.ts`, `src/sim/net.ts`, `src/sim/matchSimulation.ts`, `src/view/courtView.ts`,
`src/ui/MatchPanel.vue`.

**Smoke generale (`npm run smoke`).** Il controllo `jumpArmsExtendedAfterPushShot` (modalità a un
uomo) può fallire secondo il salto che lo smoke cattura: la flessione del gomito in preparazione varia
fra 1,22 e 1,36 rad e la soglia richiede circa 1,30. La fisica dell'allenamento è identica, bit per
bit, a quella precedente la partita.
