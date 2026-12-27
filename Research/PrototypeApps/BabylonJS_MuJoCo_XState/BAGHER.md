# Fondamentale bagher e scelta del gesto (KDP-76 / KDP-77)

Il ricevitore gioca ogni palla in **palleggio** oppure in **bagher**. Il bagher è un secondo storyboard dello
stesso contratto del palleggio (`src/fundamentals/contract.ts`): dati in `src/fundamentals/bagher.ts`,
geometria e fisica del piano in `src/controller/platform.ts`, scelta in `src/sim/technique.ts`.

## Storyboard

| Fase | Parte quando | Corpo | Video (KDP-76) |
| --- | --- | --- | --- |
| `platform` | impatto previsto entro 0,95 s e punto raggiungibile camminando | mani giunte, braccia tese in avanti, busto inclinato; si cammina ancora | 32,0–32,2 s |
| `crouch` | entro 0,60 s | piedi larghi e sfalsati, piegata | 32,2–32,6 s |
| `strike` | entro 0,18 s | estensione di gambe e spalle, gomiti fermi | 32,64–32,80 s |
| `impact` | contatto reale piano–pallone nel solver | nessuna presa, nessuna forza esterna (≈ 6 ms) | 32,80 s |
| `follow` | pallone separato | braccia che si fermano circa all'orizzontale, 0,30 s, poi `lowering` | 32,80–33,1 s |

Il video è a 25 fps: le finestre hanno risoluzione 0,04 s. Angoli, quote, velocità e restituzione sono
calibrazione dell'avatar, non misure biomeccaniche. Le varianti si creano con `deriveBagher`; le transizioni
fisiche (impatto, separazione) non sono modificabili. Confronto visivo: `validation/filmstrip-bagher.png`.

## Il piano governa l'uscita

Il pallone non è mai comandato. Il piano è senza attrito, quindi l'urto cambia la velocità solo lungo la sua
normale `n`: `v' = v − (1 + e)·(v·n − u)·n`. Da velocità in arrivo e uscita voluta si ricavano `n` (direzione
di `v' − v`) e la velocità `u` del piano (`solveRebound`).

- **Avambracci e spalle** (`platformArms`): gli assi dei due avambracci giacciono nel piano con la faccia lungo
  `n`; le spalle si inclinano con il busto e il gomito assorbe la distanza residua. Soluzione in forma chiusa.
- **Posizione** (`contactGeometry`): la palla si colpisce circa 0,6 m davanti al bacino e a 1,2–1,4 m di quota; è questo il
  punto che l'inseguimento porta sotto il pallone.
- **Colpo** (`strikePose`): `u` è divisa fra estensione delle gambe e rotazione delle braccia attorno alle spalle.
- **Testa**: lo sguardo segue il pallone, ma vicino all'impatto si ferma circa all'orizzonte
  (`posture.maxHeadDrop`, con raccordo graduale `headDropBlend`), come nel video. Prima inseguiva la palla fin
  sugli avambracci: la testa si chinava fino a 39°, ora resta entro circa 11°. Il limite vale solo per il bagher.
- **Bersaglio**: in squadra il destinatario è estratto alla scelta del bagher, perché il piano va orientato prima
  dell'impatto. Da soli la palla torna sulla verticale del punto d'impatto, con un richiamo verso il centro.

Modifiche al modello (`athlete.xml`): faccia piatta `g_piano_*` 1,5 cm sopra ogni avambraccio, attiva solo in
`crouch`, `strike` e `impact` e solo contro il pallone; giunto `spalla_add_*` (adduzione orizzontale, tenuto a 0
fuori dal bagher); `polso_dev_*` esteso a 1,05 rad per giungere le mani.

## Scelta del fondamentale

Una decisione per volo, appena la palla è libera e il ricevitore è noto. Il numero casuale viene da un
generatore dedicato (`config.technique.seed`), ripristinato al reset. Se il ricevitore cambia prima di prepararsi,
la traiettoria è rivalutata per il nuovo uomo con lo **stesso** numero.

| Ricezione | Criterio | Probabilità del bagher |
| --- | --- | --- |
| alta e centrata | nessuno dei casi seguenti, spostamento ≤ 0,6 m | 0,20 |
| alta decentrata | spostamento > 0,6 m | 0,50 |
| bassa | apice < quota di palleggio + 0,8 m | 0,90 |
| radente | discesa < 40° sull'orizzontale | 0,90 |
| veloce | > 10,5 m/s al contatto | 0,90 |
| irraggiungibile in palleggio | tempo o quota insufficienti | 1 |
| irraggiungibile in bagher | tempo, rotazione o campo insufficienti | 0 |

Il selettore «Fondamentale di ricezione» offre automatico, solo palleggio e solo bagher. «Solo bagher» usa il
palleggio se il bagher non è eseguibile (per esempio sulla prima palla); «solo palleggio» non usa mai il bagher.
Ogni scelta è nella telemetria (`ballEvents`, evento `technique`) e ogni ciclo riporta il gesto usato.

## Verifiche

- `npm test`: `tests/bagher.test.ts` e la parte bagher di `tests/machine.test.ts`. I test precedenti fissano «solo palleggio».
- `npm run validate`: 120 s per caso, 1 e 4 uomini → `validation/bagher.json`.
- `npm run filmstrip:bagher`: gesto e selettore nel browser → `validation/filmstrip-bagher.*`.

## Limiti

- Il piano è una superficie equivalente: attrito, effetto del pallone e deformazione dei tessuti non sono modellati.
- L'errore di quota del rilancio è di alcuni decimetri: dipende dalla velocità reale delle braccia all'impatto.
- Il bacino resta assistito; tuffi, bagher laterale fuori dal corpo e bagher rovesciato non sono previsti.
