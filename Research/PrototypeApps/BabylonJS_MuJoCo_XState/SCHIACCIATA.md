# Fondamentale schiacciata (KDP-78, gesto e difesa rivisti in KDP-79)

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
| `approach` | pronto, braccia tese indietro | rincorsa verso il punto di stacco |
| `takeoff` | braccia tese: dietro il bacino → in basso → sopra la testa | ultimo passo col piede opposto al braccio che colpisce, piegata, spinta |
| `cock` | arco | braccio libero teso in avanti-alto; braccio che colpisce piegato con gomito alto e mano dietro la testa, accanto all'orecchio; talloni raccolti |
| `swing` | frustata, contatto | il braccio si distende sopra l'orecchio, sul piano in cui partirà il pallone; il braccio libero scende all'addome |
| `hit` | contatto reale mano–pallone | impatto |
| `finish` | accompagnamento, chiusura | braccio verso il fianco opposto; braccio libero che torna disteso lungo il corpo, un po' aperto, per l'equilibrio; busto piegato, gambe poco avanti e quasi distese, atterraggio |

**Braccio e testa in volo.** Finito lo slancio, il braccio che colpisce si piega dietro la testa (0,11 s dopo lo
stacco) e vi resta fino alla frustata: è la sua «rincorsa». La mano non scende più sotto la testa fino al contatto. La
testa è tenuta inclinata all'indietro (circa 50° al colpo) invece di scattare in avanti seguendo il pallone.

**Stacco.** Le due braccia, tese, ruotano insieme da dietro il bacino (−63°) a sopra la testa: sono nel punto più basso
quando le gambe sono più piegate e si arrestano in alto allo stacco. Il piede di stacco (sinistro per i destrorsi,
destro per i mancini) si solleva e si posa più avanti: l'ultimo passo è necessario perché l'attrito tiene i piedi
dove li ha lasciati la corsa. In volo le gambe passano da raccolte dietro a poco avanti, quasi distese, mentre il busto si
chiude.

**Parabola del salto.** La rincorsa arriva allo stacco in velocità: in volo il bacino avanza a circa 1,3 m/s
(≈ 1,2 m in tutto), col contatto all'apice della parabola. Elevazione ≈ 1,10 m. Se la palla è sulla verticale (entro
0,45 m e ≤ 1,2 m/s) non c'è rincorsa né avanzamento: braccia e testa sono identiche.

**Destrorsi e mancini.** La mano è estratta alla creazione dell'uomo (destrorso nel 75% dei casi) e resta finché
l'uomo è in squadra; il gesto del mancino è lo specchio esatto. La UI la mostra nel selettore, nella tabella della
squadra e nel pannello dell'uomo selezionato. Nell'app il seme è casuale a ogni caricamento, nei test è fisso.

## Variabilità fra un'esecuzione e l'altra

Coordinare tempo, rincorsa, traiettoria della palla e mira non riesce mai due volte uguale. A ogni alzata si estrae
una **variante** della definizione (`varySpike`), usata da alzata, rincorsa, punto di contatto e gesto: il corpo si
posiziona in base alla variante, quindi la mano arriva comunque sulla palla. Ogni grandezza è gaussiana attorno al
riferimento, troncata a 2σ (`SPIKE_SPREAD`).

| Cosa cambia | σ |
| --- | --- |
| Angoli di spalle, gomiti e polsi in ogni posa | 0,06–0,12 rad |
| Gli stessi nel braccio che colpisce, in frustata e impatto | 30% dei valori sopra |
| Busto (avanti-indietro e di lato) e collo | 0,06 rad |
| Anche, ginocchia e abduzione, gamba per gamba; appoggi alla ricaduta | 0,06–0,16 rad |
| Salto: tempo di volo, piegata (profondità e durata) | 0,022 s, 10%, 0,025 s |
| Rincorsa: direzione, lunghezza, avanzamento in volo | 11°, 15%, 15% |
| Orientamento del corpo al colpo | 4° |
| Passo di stacco, ritmo del colpo e istanti delle pose | 7 cm, 8%, 15 ms |
| Errore di mira della mano sulla palla | 2 cm |

Le estrazioni usano un generatore separato (seme fisso nei test), così alzata e scelta del colpo restano come prima.
La variante sulla verticale non ha rincorsa, quindi non ne varia la direzione. Il contatto è di norma fra 2,9 e 3,2 m
(medio 3,1), di rado fino a 2,8 m quando la mano prende la palla dall'alto, e cade entro 2 cm dall'apice del salto. Con una variabilità più ampia sulla frustata la mano arrivava
in ritardo di circa 70 ms e mancava la palla: per questo lì è ridotta. `finishDuration` è passata a 0,7 s per
riassorbire gli appoggi dopo l'atterraggio.

## Alzata e scelta del colpo

- L'alzata è decisa **al colpo precedente** (palleggio o bagher): apice 8,6 m, palla a circa 1 m davanti al punto
  di stacco di chi schiaccerà. Nel 15% dei casi è di chi alza, sulla propria verticale.
- L'impatto di riferimento è a ~3,15 m (con il salto ridotto del 30% i 3,50–3,80 m non sono più raggiungibili); un
  contatto sotto 2,75 m non conta come colpo.
- Con due uomini l'alzata è più corta: il cerchio non lascia tutta la rincorsa.
- Se la palla non lascia il tempo di rincorsa e salto, la ricezione torna ordinaria.
- **Angolo orizzontale**: gaussiana rispetto allo sguardo, media 0°, σ = 30°, troncata a 3σ (±90°). **Angolo
  verticale**: quello che porta la palla a dove aspetta il ricevitore più vicino a quella direzione, più gaussiana
  σ = 10°, fra 0° e −60°. **Velocità**: da 30 km/h (0°) a 130 km/h (−60°) per il braccio, aumentata del 15% dalla
  chiusura del busto (34,5–149,5 km/h), più gaussiana σ = 10 km/h.
- **Quote**: su 10 colpi eseguiti circa 2 schiacciate, 3 bagher e 5 palleggi. Le probabilità di alzata e di
  bagher sono corrette con lo scarto dalla quota (`setUpProbability`, `balancedBagherProbability`).

## Difesa: i due di fronte

- All'alzata i due compagni più vicini allo sguardo dello schiacciatore (entro ±60° dal suo posto) si avvicinano
  al punto d'impatto, ai due lati. Con due uomini ce n'è uno solo, da soli nessuno.
- Deciso il colpo, riceve chi dei due ha meno strada: si mette sulla traiettoria con la geometria reale del suo
  piano; l'altro copre a 45°. Su un colpo lungo arretra, al più 2 m fuori dal cerchio.
- Si cammina; si corre solo se camminando non si arriva in tempo e la corsa, rotazioni comprese, è più rapida.
  Chi difende si gira con la prontezza della corsa.
- La difesa riuscita va a un compagno che non ha difeso; poi i due tornano al posto (camminando o correndo secondo
  distanza e tempo). Il pallone nuovo, dopo una palla persa, va a chi è già al proprio posto.
- In prove di 60 s con sole schiacciate (2, 3, 4 e 6 uomini): 25 difese su 37 (68%), contro 4 su 50 con gli stessi
  colpi e i difensori fermi. La versione precedente, con colpi mirati al ricevitore, ne difendeva 36 su 44.

## Impatto (assistenza dichiarata)

La mano del modello è una sfera e le braccia sono motori PD: con il solo contatto non si ottengono 130 km/h
con direzione controllata. Perciò:

- il contatto deve essere **reale** (rilevato dal solver); se la mano non tocca, il colpo è mancato;
- al contatto la velocità d'uscita è **assegnata** dalla legge d'impatto: direzione del piano del braccio,
  deviata dal decentramento misurato fra mano e palla (1,2 rad/m), angolo verticale e velocità estratti;
- la **difesa** della schiacciata usa la stessa assistenza: al contatto reale col piano degli avambracci la
  palla è smorzata e rialzata;
- dopo il colpo il pallone ignora per 60 ms i contatti con gli atleti **tranne i piani del bagher** (prima erano
  esclusi anche questi e le schiacciate più ripide li attraversavano).

**Velocità del braccio.** Le velocità angolari all'impatto sono calcolate perché la mano arrivi a circa
pallone/1,35 (urto parzialmente elastico con la massa di mano e avambraccio), fra 5 e 24 m/s: nelle prove la mano
arriva a circa 23 m/s e il rapporto pallone/mano è circa 1,4 (0,9–2,1). La velocità d'uscita resta assegnata dalla legge,
non calcolata dall'urto.

Altre assistenze: `root_z` esteso a −0,60…1,70 m; il volo orizzontale è un riferimento cinematico inseguito dagli
attuatori del bacino, non l'effetto della spinta dei piedi; nella piantata i piedi possono strisciare. Il modello
non ha la rotazione del busto. La rotazione della spalla è a ±1,8 rad, la flessione
indietro a −1,2 rad, la flessione lombare a −0,45…0,70 rad.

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
- Circa una schiacciata su tre non è difesa, e in automatico si perde anche qualche palla «normale» in più che con
  il solo palleggio o il solo bagher (attacchi mancati, ricezioni dopo un attacco annullato o una difesa).
- La rincorsa è lunga 1–2 m: per prenderne di più si arretra camminando, se c'è tempo.
