# Prototipo: corsa sul posto e palleggio verticale

Specifica di consegna per Frontend Dev, 13 dicembre 2026. Origine: [KDP-62](/KDP/issues/KDP-62), prima soluzione della sezione 8 di `Research/stack-javascript-simulazione-sportiva.md`.

## Risultato richiesto

Applicazione browser locale, semplice e avviabile, con Three.js, MuJoCo WASM reale e XState. Un uomo articolato corre sul posto e rilancia ripetutamente un pallone da pallavolo sulla verticale della testa. Tutti i sorgenti, modelli, lockfile, istruzioni e risultati di verifica risiedono in `Research/PrototypeApps/ThreeJS_MuJoCo_XState` (nome corretto dall’utente il 13 dicembre 2026: ThreeJS). Frontend Dev implementa e pubblica su `main`; Software Architect verifica la consegna.

## Dimensioni e significato dell'altezza

Unità SI. Parametri dimostrativi, non calibrazione anatomica: altezza nominale H=1,80 m, massa corporea circa 75 kg; pallone di diametro 0,21 m e massa 0,27 kg. Il centro del pallone raggiunge quota target `zTestaRiferimento + 2*H`, circa 5,40 m dal suolo. La testa di riferimento è la sommità in posa eretta; il target resta fisso durante il sobbalzo della corsa. Mostrare sullo schermo target, quota reale e riferimento testa. Non interpretare il target come 2H dal suolo.

Usare MuJoCo Z-up e documentare la conversione al renderer (oppure configurare anche Three.js Z-up). Il pallone deve percorrere il volo sotto gravità g=9,81 m/s². Per il controllore: `vRilascio = sqrt(2*g*(zTarget-zRilascio))`; dalla quota 1,80 m servono circa 8,40 m/s. Questa è una previsione balistica, non un'imposizione della posizione a ogni frame.

## Corpo e dinamica

- Modello MJCF versionato, proporzioni riconoscibilmente umane: bacino, tronco, collo/testa, due braccia con avambracci e mani, due gambe con piedi. Masse positive, inerzie valide, giunti con limiti, damping e attuatori finiti. Spalle e anche con più assi; gomiti e ginocchia prevalentemente a cerniera; caviglie e polsi espliciti. Elencare DOF e intervalli realmente implementati.
- Geometrie primitive originali sono sufficienti: capsule/segmenti con giunti visibili, testa e mani distinguibili. Non occorre una mesh fotorealistica. Vista scheletro/giunti attivabile.
- Corsa coordinata: gambe alternate, flessione delle ginocchia, sollevamento piedi e oscillazione verticale limitata, mantenendo l'uomo sul posto. Braccia disponibili per il palleggio. Target periodici possono guidare attuatori, ma il renderer legge le pose dal solver.
- Per rendere fattibile il primo prototipo è ammessa stabilizzazione del bacino o root vincolata, dichiarata nella UI e nel README. Non chiamarla equilibrio libero o locomozione biomeccanicamente validata. Attuatori articolari sono sufficienti; non presentare motori come muscoli fisiologici.
- Il pallone è un corpo dinamico MuJoCo. Niente curva sinusoidale della palla, parenting permanente alle mani o sostituzione del solver con formule JavaScript.
- Preferire contatto reale mani/palla e attuazione delle braccia. È ammessa un'assistenza esplicita e limitata alla fase di contatto per stabilizzare il rilancio, applicata come forza/impulso fisico e registrata, senza doppio conteggio del contatto. Non correggere posizione o velocità durante il volo. Se viene adottata una presa temporanea, documentare vincolo, limite di forza, condizione di rilascio e durata.
- Cercare un contatto breve: obiettivo progettuale <=120 ms per ciclo, non affermazione di ottimo matematico. Rilasciare appena raggiunta la velocità necessaria; timeout massimo 200 ms, poi segnalare mancato rilancio. Misurare il tempo dai contatti/vincoli effettivi, non soltanto dal nome dello stato.
- Nessun reset occulto. Palla mancata, contatto con suolo, target irraggiungibile o divergenza producono uno stato leggibile e reset esplicito.

## Moduli e contratti

TypeScript con Vite; Vue opzionale per HUD, nessun backend necessario. Dipendenze a versione fissata e lockfile; verificare binding e WASM della stessa release prima di sviluppare il controllore. Preferire build single-thread per il prototipo locale. MuJoCo deve essere caricato e invocato, non solo incluso nel package.json.

1. `model`: MJCF e configurazione tipizzata (dimensioni, masse, limiti, frequenza passo, target).
2. `physics`: init/dispose WASM, caricamento modello, contatti, attuazione, passo fisso e snapshot. Inizio proposto dt=0,002 s, da confermare con stabilità e costo misurati; accumulator e limite di recupero temporale. Pausa su tab nascosta, niente recuperi illimitati.
3. `controller`: target di corsa e braccia, intercettazione e rilancio, limiti di forza; nessuna scrittura diretta nelle mesh.
4. `machine`: XState per loading/ready/running/paused/error e ciclo anticipate/contact/push/release/flight/recover. Corsa e palleggio concorrenti; eventi e timeout derivano da tick simulati. Start, pause e reset non creano loop duplicati.
5. `view`: Three.js, camera orbitabile, luci, pavimento, riferimenti verticali e visualizzazione dei corpi dal solver.
6. `telemetry`: ring buffer limitato con tick, tempo, quota/velocità palla, distanza orizzontale dalla testa, contatti, durata presa, apici, stato e assistenze. Export JSON per verifiche.

Contratti minimi: `SimulationConfig`, `ActuationCommand {tick,jointTargets}`, `ContactSample {tick,bodyA,bodyB}`, `SimulationSnapshot {tick,time,bodyPoses,ballPosition,ballVelocity}`, `CycleMetrics {apex,contactDuration,horizontalError,assisted}`. Identificatori dei corpi risolti dal modello; non assumere indici non verificati. Rendering non autorevole. Eliminare risorse GPU/WASM al dispose.

## Interfaccia e robustezza

Italiano predefinito. Scena intera leggibile con l'apice incluso, controlli Avvia/Pausa/Reset, velocità 0,25x/1x (senza cambiare dt), scheletro on/off, HUD con stato, quota target/reale, apice ultimo ciclo, contatto in ms, assistenza e modalità di stabilizzazione. Etichette accessibili, focus tastiera, contrasto leggibile e layout adattabile. Caricamento WASM ed errori visibili; errore WebGL gestito.

Nessun segreto, servizio remoto, upload di MJCF arbitrari o CDN runtime necessario. Asset locali e dimensioni finite. Rilevare NaN/Inf e arrestare la simulazione con diagnostica. Buffer e sottopassi limitati. Annotare licenze e checksum WASM distribuito nel report; non committare node_modules, dist o credenziali.

## Criteri di accettazione e verifica

- Installazione pulita, typecheck, test pertinenti e build production riusciti con comandi riproducibili nel README.
- Smoke test in browser reale: WASM inizializzato, modello caricato, scena visibile, nessun errore console; screenshot con corpo e apice, browser/versione e modalità GPU riportati.
- Eseguire almeno 60 s di tempo simulato dopo warm-up. Registrare almeno 10 rilanci consecutivi, apice entro ±0,25 m dal target, errore orizzontale <=0,20 m nella fase di volo, durata contatto obiettivo <=120 ms e sempre <=200 ms, assenza di NaN e cadute del pallone. Se una soglia non passa, correggere o dichiarare esattamente lo scostamento; non dichiarare completamento pieno con soli test unitari.
- Verificare passo fisso, pausa/ripresa, reset ripetuto, transizioni XState, ballisticità del volo, limiti articolari e che la palla non riceva forze di assistenza in volo. Un test deve usare il solver reale.
- Registrare durata tick p50/p95 e frame rate osservato con ambiente; 60 fps è un obiettivo, non una garanzia cross-device. Verificare almeno browser Chromium; dichiarare gli altri non testati.
- README con avvio, architettura, parametri, convenzioni, assistenze, limiti scientifici, versioni/licenze; `VALIDATION.md` con esiti effettivi e prove. Includere la presente `SPEC.md` nel commit finale.
- Prima del push, integrare il `main` remoto senza sovrascrivere lavoro altrui, verificare diff e test. Commit con trailer `Co-Authored-By: Paperclip <noreply@paperclip.ing>`. Push non forzato a `main`, autorizzato dall'utente; verificare SHA remoto e riportare commit/link. Se la protezione del branch lo impedisce, documentare il blocco senza aggirarla.

## Riferimenti verificati

- Analisi interna: `Research/stack-javascript-simulazione-sportiva.md`, sezioni 7–10.
- [MuJoCo WASM ufficiale](https://github.com/google-deepmind/mujoco/blob/main/wasm/README.md): binding JS/WASM; verificare API della release selezionata.
- [Three.js](https://threejs.org/docs/): renderer e geometrie.
- [XState v5](https://stately.ai/docs/xstate/v5): statechart e attori.

La consegna è una dimostrazione meccanica controllata, non un modello clinico né una simulazione di muscoli calibrati.
