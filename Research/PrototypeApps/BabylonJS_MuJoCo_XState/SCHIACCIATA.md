# Fondamentale schiacciata (KDP-78, gesto rivisto in KDP-79)

Terzo storyboard dello stesso contratto del palleggio e del bagher (`src/fundamentals/contract.ts`): dati in
`src/fundamentals/spike.ts`, geometria, impatto ed estrazioni in `src/controller/spike.ts`, coordinamento in
`src/sim/simulation.ts`.

## Video di riferimento

| Video | Contenuto | Cosa se ne è preso |
| --- | --- | --- |
| `15N1JG8vEbDNR-ylDtAuQJQ8GAm7I-6Wu` (17 s, 30 fps) | rallentatore laterale di un attacco completo | sequenza delle pose: braccia indietro, avanti-alto insieme, braccio libero teso, gomito alto, talloni raccolti, frustata, braccio libero all'addome, chiusura a busto piegato |
| `1cMMmi0_Q6FnEhb0cocSTXK2M3-y4YcoF` (12 s, 60 fps) | stessa fase vista da dietro | gomito del braccio che colpisce in fuori all'altezza della spalla, braccio libero che punta la palla |
| `17-Bmxs2TGCtlxtPKoS4n1YLw7RqNmvQS` (87 s) | allenamento di squadra | rincorsa di più passi e salto in avanti |

Angoli, tempi e quote sono calibrazione dell'avatar (1,80 m), non misure. La scansione dei passi della rincorsa non è
riprodotta: la corsa usa l'andatura esistente, seguita dalla piantata dei piedi davanti al bacino.

## Storyboard

Braccia, tronco e gambe seguono una traiettoria continua riferita all'istante d'impatto (`spikeFrame`), per nove
pose chiave; le fasi della statechart ne sono le tappe.

| Fase | Pose | Corpo |
| --- | --- | --- |
| `approach` | pronto, braccia indietro | rincorsa verso il punto di stacco |
| `takeoff` | braccia indietro → in basso → avanti-alto | piantata, piegata, spinta |
| `cock` | arco | braccio libero teso in avanti-alto, gomito alto e arretrato, mano dietro la testa, talloni raccolti |
| `swing` | frustata, contatto | il gomito avanza e il braccio si distende; il braccio libero scende all'addome |
| `hit` | contatto reale mano–pallone | impatto |
| `finish` | accompagnamento, chiusura | braccio verso il fianco opposto, busto piegato, gambe avanti, atterraggio |

**Parabola del salto.** La rincorsa arriva allo stacco in velocità: in volo il bacino avanza a circa 1,3 m/s
(≈ 1,2 m in tutto), col contatto poco prima dell'apice. Elevazione ≈ 1,10 m (30% in meno di prima). Se la palla è
sulla verticale (entro 0,45 m e ≤ 1,2 m/s) non c'è rincorsa né avanzamento: braccia e testa sono identiche.

**Destrorsi e mancini.** La mano è estratta alla creazione dell'uomo (destrorso nel 75% dei casi) e resta finché
l'uomo è in squadra; il gesto del mancino è lo specchio esatto. La UI la mostra nel selettore, nella tabella della
squadra e nel pannello dell'uomo selezionato. Nell'app il seme è casuale a ogni caricamento, nei test è fisso.

## Alzata e scelta del colpo

- L'alzata è decisa **al colpo precedente** (palleggio o bagher): apice 8,6 m, palla a circa 1 m davanti al punto
  di stacco di chi schiaccerà. Nel 15% dei casi è di chi alza, sulla propria verticale.
- L'impatto nominale è a ~3,15 m (con il salto ridotto del 30% i 3,50–3,80 m non sono più raggiungibili); un
  contatto sotto 2,75 m non conta come colpo.
- Con due uomini l'alzata è più corta: il cerchio non lascia tutta la rincorsa.
- Se la palla non lascia il tempo di rincorsa e salto, la ricezione torna ordinaria.
- **Bersaglio**: un uomo entro ±60° dallo sguardo. **Angolo orizzontale**: verso il bersaglio più gaussiana
  σ = 15°, entro ±45° (un bersaglio oltre 45° riceve quindi un tiro limitato a 45°). **Angolo verticale**:
  quello che porta la palla al bersaglio, più gaussiana σ = 10°, fra 0° e −60°. **Velocità**: lineare da
  30 km/h (0°) a 130 km/h (−60°), più gaussiana σ = 10 km/h. Gaussiane troncate a 3σ.
- **Quote**: su 10 colpi eseguiti circa 2 schiacciate, 3 bagher e 5 palleggi. Le probabilità di alzata e di
  bagher sono corrette con lo scarto dalla quota (`setUpProbability`, `balancedBagherProbability`).

## Impatto (assistenza dichiarata)

La mano del modello è una sfera e le braccia sono motori PD: con il solo contatto non si ottengono 130 km/h
con direzione controllata. Perciò:

- il contatto deve essere **reale** (rilevato dal solver); se la mano non tocca, il colpo è mancato;
- al contatto la velocità d'uscita è **assegnata** dalla legge d'impatto: direzione del piano del braccio,
  deviata dal decentramento misurato fra mano e palla (1,2 rad/m), angolo verticale e velocità estratti;
- la **difesa** della schiacciata usa la stessa assistenza: al contatto reale col piano degli avambracci la
  palla è smorzata e rialzata sopra il difensore.

**Velocità del braccio.** Le velocità angolari all'impatto sono calcolate perché la mano arrivi a circa
pallone/1,35 (urto parzialmente elastico con la massa di mano e avambraccio), fra 5 e 21 m/s: nelle prove la mano
va a 6–19 m/s e il rapporto pallone/mano è circa 1,4 (0,9–2,1). La velocità d'uscita resta assegnata dalla legge,
non calcolata dall'urto.

Altre assistenze: `root_z` esteso a −0,60…1,70 m; il volo orizzontale è un riferimento cinematico inseguito dagli
attuatori del bacino, non l'effetto della spinta dei piedi; nella piantata i piedi possono strisciare. Il modello
non ha la rotazione del busto. La rotazione della spalla è stata portata a ±1,8 rad.

## Verifiche

- `npx vitest run tests/spike.test.ts`: distribuzioni, bersaglio, cinematica della mano, e nel solver 300 s con
  4 uomini e 150 s da soli (quote di impatto, contatto, velocità d'uscita, varianti, quote 2/3/5, violazioni).
- `npm run build && npm run filmstrip:spike`: gesto di lato e da dietro, destro e mancino, e selettore nel browser →
  `validation/filmstrip-spike.*`.

## Limiti

- Niente rete, muro, effetto del pallone né variante «no-look».
- Il collo ha un solo asse: lo sguardo segue la palla in altezza, lo scarto laterale residuo (fino a ~30°) è
  lasciato agli occhi, che il modello non ha.
- Da soli nessuno può ricevere: ogni schiacciata finisce con una palla nuova.
- Molte schiacciate non sono difese, e in automatico si perdono anche più palle «normali» che con il solo
  palleggio o il solo bagher (attacchi mancati, ricezioni dopo un attacco annullato o una difesa): in prove di
  200 s, dal 3% al 14% dei colpi secondo il numero di uomini.
- La rincorsa è lunga 1–2 m: per prenderne di più si arretra camminando, se c'è tempo.
