# Fondamentale schiacciata (KDP-78)

Terzo storyboard dello stesso contratto del palleggio e del bagher (`src/fundamentals/contract.ts`): dati in
`src/fundamentals/spike.ts`, geometria, impatto ed estrazioni in `src/controller/spike.ts`, coordinamento in
`src/sim/simulation.ts`.

## Video di riferimento

| Video | Contenuto | Cosa se ne è preso |
| --- | --- | --- |
| `1AQtSPI4mWQM39UKHnddtwir5mmidjL9m` (20 s, 30 fps) | rallentatore di due schiacciate in allenamento, vista da dietro | braccio libero puntato alla palla, gomito alto dietro la testa, colpo a braccio disteso sopra e davanti, chiusura verso il fianco opposto |
| `1Np5J_mPOps3yiwfPiTcUeNWhROgdzPRi` (50 s, 30 fps) | tutorial sulla rincorsa (4 passi) | braccia indietro fino al picco durante l'ultimo passo lungo, poi in basso e in alto allo stacco, busto che si raddrizza |

Entrambi i link erano accessibili. Angoli, tempi e quote sono calibrazione dell'avatar (1,80 m), non misure.
La scansione dei 4 passi (lunghezze e ritmo) non è riprodotta: la rincorsa usa l'andatura di corsa esistente.

## Storyboard

| Fase | Parte quando | Corpo |
| --- | --- | --- |
| `approach` | palla alzata e impatto entro 2 s | corsa verso il punto di stacco, braccia indietro |
| `takeoff` | impatto entro 1,25 s | piegata, spinta, braccia da dietro in alto |
| `cock` | apice vicino | braccio sinistro alla palla, gomito destro alto dietro la testa, tronco inarcato |
| `swing` | entro la durata del colpo (0,14–0,22 s) | braccio destro accelera fino al contatto; più potente il tiro, più veloce il braccio |
| `hit` | contatto reale mano–pallone nel solver | impatto |
| `finish` | pallone separato (o colpo a vuoto) | braccio verso il fianco opposto, atterraggio |

Senza rincorsa (palla entro 0,45 m dal corpo e velocità orizzontale ≤ 1,2 m/s) le fasi e le pose di braccia e
testa sono le stesse: cambia solo il tratto percorso.

## Alzata e scelta del colpo

- L'alzata è decisa **al colpo precedente** (palleggio o bagher): apice 8,6 m, palla a circa 1 m davanti al punto
  di stacco di chi schiaccerà. Nel 15% dei casi è di chi alza, sulla propria verticale.
- L'impatto nominale è a ~3,6 m; un contatto sotto 3 m non conta come colpo.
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

La mano arriva a 6–9 m/s: la velocità della palla non è la conseguenza dinamica della velocità del braccio.

Altre assistenze: `root_z` esteso a −0,60…1,70 m (elevazione ~1,55 m, non realistica per un atleta di 1,80 m,
necessaria per impattare a 3,5 m); in volo il corpo non trasla né ruota.

## Verifiche

- `npx vitest run tests/spike.test.ts`: distribuzioni, bersaglio, cinematica della mano, e nel solver 300 s con
  4 uomini e 150 s da soli (quote di impatto, contatto, velocità d'uscita, varianti, quote 2/3/5, violazioni).
- `npm run build && npm run filmstrip:spike`: gesto e selettore nel browser → `validation/filmstrip-spike.*`.

## Limiti

- Niente rete, muro, effetto del pallone né variante «no-look».
- Il collo ha un solo asse: lo sguardo segue la palla in altezza, lo scarto laterale residuo (fino a ~30°) è
  lasciato agli occhi, che il modello non ha.
- Da soli nessuno può ricevere: ogni schiacciata finisce con una palla nuova.
- Molte schiacciate non sono difese, e in automatico si perdono anche più palle «normali» che con il solo
  palleggio o il solo bagher (attacchi mancati, ricezioni dopo un attacco annullato o una difesa): in prove di
  200 s, dal 3% al 14% dei colpi secondo il numero di uomini.
- Da soli la rincorsa parte da un punto fisso vicino al centro; per arretrare o spostarsi di lato si cammina.
