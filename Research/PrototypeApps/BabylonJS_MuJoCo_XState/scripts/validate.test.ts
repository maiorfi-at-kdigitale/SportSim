// Validazione lunga con il solver MuJoCo WASM reale: 5 s di riscaldamento + 60 s misurati.
// Uso: npm run validate  -> scrive validation/results.json
import { mkdirSync, writeFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import os from 'node:os';
import { expect, test } from 'vitest';
import { loadSolver, MODEL_XML, PALLEGGIO_ONLY } from '../tests/helpers';
import { isSelfContact, Simulation, STABILIZATION_MODE } from '../src/sim/simulation';
import { isFreePhase } from '../src/machine/simMachine';
import { percentiles } from '../src/telemetry/telemetry';

const WARMUP = 5;
const MEASURED = 60;

test('validazione 60 s simulati dopo riscaldamento', async () => {
  const mj = await loadSolver();
  const sim = new Simulation(mj, MODEL_XML, PALLEGGIO_ONLY);
  const e = sim.engine;
  const m = e.model;
  const dt = sim.config.dt;
  const range = Float64Array.from(m.jnt_range as Float64Array);
  const qadr = Int32Array.from(m.jnt_qposadr as Int32Array);
  const jtype = Int32Array.from(m.jnt_type as Int32Array);
  const jlimited = Uint8Array.from(m.jnt_limited as Uint8Array);
  // Tick con almeno un giunto oltre il proprio finecorsa (contatto col finecorsa, vincolo morbido).
  let limitContactTicks = 0;
  const g = (m.opt.gravity as Float64Array)[2];

  let worstLimit = { value: 0, joint: '' };
  let flightExternalTicks = 0;
  let flightTicks = 0;
  let maxBallisticAccErr = 0;
  let nonFinite = 0;
  const tickMs: number[] = [];
  const pelvis = e.bodyId('bacino');
  const feet = [e.bodyId('piede_sx'), e.bodyId('piede_dx')];
  const gait = { pelvisMin: Infinity, pelvisMax: -Infinity, footMin: [Infinity, Infinity], footMax: [-Infinity, -Infinity] };
  // Appoggi misurati dai contatti piede-suolo del solver: volo (0 piedi), singolo (1), doppio (2).
  const support = { flight: 0, single: 0, double: 0, switches: 0, last: '' as string };
  /** Tick per stadio del salto e tick con entrambi i piedi staccati (contatti del solver). */
  const jumpTicks: Record<string, number> = {};
  const jumpFeetOff: Record<string, number> = {};
  /** Ingressi in `contact` nei palleggi in salto (in volo / totali) e a piedi a terra. */
  const jumpContacts = { airborne: 0, total: 0, grounded: 0, groundedAirborne: 0 };
  let prevPhaseForJump: string | null = null;
  // Postura all'impatto: sguardo (asse +X della testa) verso il pallone, mani davanti alla fronte.
  const head = e.bodyId('testa');
  const torso = e.bodyId('tronco');
  const palms = [e.siteId('palmo_sx'), e.siteId('palmo_dx')];
  const impact: { gazeToBallDeg: number; palmsAheadOfForeheadM: number; palmsAboveForeheadM: number; torsoBackLeanDeg: number }[] = [];
  let prevPhase: string | null = null;
  // Contatti tra segmenti del corpo (collisioni attive nel modello): conteggio e compenetrazione massima.
  const selfContact = { ticks: 0, worstPenetrationM: 0, pairs: {} as Record<string, number> };
  // Volontà di sguardo dell'IK generica all'impatto e nel complesso.
  const gaze = { requestedTicks: 0, limitTicks: 0 };
  // Locomozione: inseguimento del riferimento, percorso, velocità, esiti dell'inseguimento, piedi in appoggio.
  const loco = {
    maxTrackingErrorM: 0,
    maxYawTrackingErrorRad: 0,
    pathLengthM: 0,
    maxSpeed: 0,
    min: { x: Infinity, y: Infinity },
    max: { x: -Infinity, y: -Infinity },
    yawMin: Infinity,
    yawMax: -Infinity,
    interceptTicks: { tracking: 0, unreachable: 0, noPrediction: 0 } as Record<string, number>,
    stanceFootSpeeds: [] as number[],
  };
  let lastPose: { x: number; y: number } | null = null;
  const prevFoot: Record<string, { x: number; y: number } | null> = {};
  sim.start();
  const total = Math.round((WARMUP + MEASURED) / dt);
  const warmTicks = Math.round(WARMUP / dt);
  let stoppedAt: number | null = null;
  for (let i = 0; i < total; i++) {
    const t0 = performance.now();
    const ok = sim.tick();
    tickMs.push(performance.now() - t0);
    if (!ok) {
      stoppedAt = e.time;
      break;
    }
    {
      const ph = sim.players[0].phase;
      if (ph === 'contact' && prevPhaseForJump !== 'contact') {
        const c = sim.players[0].controller;
        if (c.gesture.phases.load.body.legs === 'absorb') {
          jumpContacts.grounded++;
          if (c.airborne) jumpContacts.groundedAirborne++;
        } else {
          jumpContacts.total++;
          if (c.airborne) jumpContacts.airborne++;
        }
      }
      prevPhaseForJump = ph;
    }
    if (i < warmTicks) continue;
    const pz = e.bodyPosition(pelvis).z;
    gait.pelvisMin = Math.min(gait.pelvisMin, pz);
    gait.pelvisMax = Math.max(gait.pelvisMax, pz);
    feet.forEach((f, k) => {
      const z = e.bodyPosition(f).z;
      gait.footMin[k] = Math.min(gait.footMin[k], z);
      gait.footMax[k] = Math.max(gait.footMax[k], z);
    });
    const onFloor = (['piede_sx', 'piede_dx'] as const).filter((f) =>
      sim.lastContacts.some((c) => (c.bodyA === f && c.bodyB === 'world') || (c.bodyB === f && c.bodyA === 'world')),
    );
    // Andatura (attesa reattiva/camminata): solo i tick in cui le gambe sono dell'andatura (il salto a piedi
    // pari, KDP-72, è contato a parte: appoggio bipodale voluto nel caricamento e nell'ammortizzazione).
    const jumpStage = sim.players[0].controller.legsInTransition ? 'transition' : sim.players[0].controller.jumpStage;
    if (jumpStage !== null) {
      jumpTicks[jumpStage] = (jumpTicks[jumpStage] ?? 0) + 1;
      if (onFloor.length === 0) jumpFeetOff[jumpStage] = (jumpFeetOff[jumpStage] ?? 0) + 1;
    } else if (onFloor.length === 0) support.flight++;
    else if (onFloor.length === 1) {
      support.single++;
      if (support.last && support.last !== onFloor[0]) support.switches++;
      support.last = onFloor[0];
    } else support.double++;
    const q = e.qpos();
    let atLimit = false;
    for (let j = 0; j < m.njnt; j++) {
      if (jtype[j] === 0 || !jlimited[j]) continue; // pallone libero e yaw del bacino (illimitato)
      const v = Math.max(range[j * 2] - q[qadr[j]], q[qadr[j]] - range[j * 2 + 1]);
      if (v > 0) atLimit = true;
      if (v > worstLimit.value) worstLimit = { value: v, joint: mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT.value, j) };
    }
    if (atLimit) limitContactTicks++;
    const pose = sim.root.measuredPose();
    const ref = sim.motion.output!;
    loco.maxTrackingErrorM = Math.max(loco.maxTrackingErrorM, Math.hypot(ref.pose.x - pose.x, ref.pose.y - pose.y));
    loco.maxYawTrackingErrorRad = Math.max(loco.maxYawTrackingErrorRad, Math.abs(ref.pose.yaw - pose.yaw));
    if (lastPose) loco.pathLengthM += Math.hypot(pose.x - lastPose.x, pose.y - lastPose.y);
    lastPose = { x: pose.x, y: pose.y };
    loco.maxSpeed = Math.max(loco.maxSpeed, Math.hypot(ref.twist.vx, ref.twist.vy));
    loco.min = { x: Math.min(loco.min.x, pose.x), y: Math.min(loco.min.y, pose.y) };
    loco.max = { x: Math.max(loco.max.x, pose.x), y: Math.max(loco.max.y, pose.y) };
    loco.yawMin = Math.min(loco.yawMin, pose.yaw);
    loco.yawMax = Math.max(loco.yawMax, pose.yaw);
    const ic = sim.intercept?.status;
    if (ic) loco.interceptTicks[ic]++;
    for (const f of ['piede_sx', 'piede_dx'] as const) {
      const on = onFloor.includes(f);
      const fp = e.bodyPosition(e.bodyId(f));
      const prev = prevFoot[f];
      if (on && prev) loco.stanceFootSpeeds.push(Math.hypot(fp.x - prev.x, fp.y - prev.y) / dt);
      prevFoot[f] = on ? { x: fp.x, y: fp.y } : null;
    }
    const self = sim.lastContacts.filter(isSelfContact);
    if (self.length) selfContact.ticks++;
    for (const c of self) {
      const k = [c.bodyA, c.bodyB].sort().join('|');
      selfContact.pairs[k] = (selfContact.pairs[k] ?? 0) + 1;
      selfContact.worstPenetrationM = Math.max(selfContact.worstPenetrationM, -(c.distance ?? 0));
    }
    if (sim.controller.gazeFeasible !== null) {
      gaze.requestedTicks++;
      if (!sim.controller.gazeFeasible) gaze.limitTicks++;
    }
    const ph = sim.phase;
    if (ph === 'contact' && prevPhase !== 'contact') {
      const R = e.bodyRotation(head);
      const fwd = [R[0], R[3], R[6]];
      // Direzione «avanti» del corpo nel piano (yaw corrente): le misure di postura sono relative al corpo.
      const yaw = sim.root.measuredPose().yaw;
      const fx = Math.cos(yaw);
      const fy = Math.sin(yaw);
      const hc = e.bodyPosition(head);
      const b = e.ballPosition();
      // Centro della sfera della testa: 0,10 m lungo l'asse locale z.
      const c = [hc.x + R[2] * 0.1, hc.y + R[5] * 0.1, hc.z + R[8] * 0.1];
      const d = [b.x - c[0], b.y - c[1], b.z - c[2]];
      const n = Math.hypot(d[0], d[1], d[2]);
      // Fronte: centro della visiera `g_visiera` (0,095; 0; 0,11 nel riferimento della testa).
      const fh = {
        x: hc.x + R[0] * 0.095 + R[2] * 0.11,
        y: hc.y + R[3] * 0.095 + R[5] * 0.11,
        z: hc.z + R[6] * 0.095 + R[8] * 0.11,
      };
      const pm = palms.map((s) => e.sitePosition(s));
      const Rt = e.bodyRotation(torso);
      impact.push({
        gazeToBallDeg: (Math.acos((fwd[0] * d[0] + fwd[1] * d[1] + fwd[2] * d[2]) / n) * 180) / Math.PI,
        palmsAheadOfForeheadM: ((pm[0].x + pm[1].x) / 2 - fh.x) * fx + ((pm[0].y + pm[1].y) / 2 - fh.y) * fy,
        palmsAboveForeheadM: (pm[0].z + pm[1].z) / 2 - fh.z,
        // Positivo = tronco inclinato all'indietro (la sommità del tronco va verso il dietro del corpo).
        torsoBackLeanDeg: (Math.atan2(-(Rt[2] * fx + Rt[5] * fy), Rt[8]) * 180) / Math.PI,
      });
    }
    prevPhase = ph;
    if (isFreePhase(ph)) {
      flightTicks++;
      const f = e.ballExternalForce();
      if (f.x || f.y || f.z || e.gripActive) flightExternalTicks++;
      // Balisticità: accelerazione del pallone calcolata dal solver = gravità (lontano dalle mani).
      if (!sim.lastContacts.some((c) => c.bodyA === 'pallone' || c.bodyB === 'pallone') && e.handBallClearance() > 0.02) {
        const a = e.qacc();
        const o = e.ballDofAdr;
        maxBallisticAccErr = Math.max(maxBallisticAccErr, Math.abs(a[o]), Math.abs(a[o + 1]), Math.abs(a[o + 2] - g));
      }
    }
    if (e.findNonFinite()) nonFinite++;
  }

  const startTick = warmTicks;
  const all = sim.telemetry.cycles.toArray();
  const cycles = all.filter((c) => c.startTick >= startTick);
  const abs = (a: number[]) => a.map(Math.abs);
  const stat = (a: number[]) => ({ min: Math.min(...a), max: Math.max(...a), mean: a.reduce((s, x) => s + x, 0) / a.length });
  const apexErr = cycles.map((c) => c.apexError);
  const contact = cycles.map((c) => c.contactDuration);
  const horiz = cycles.map((c) => c.horizontalError);
  const tickP = percentiles(tickMs);
  const st = sim.status();
  const footP = percentiles(loco.stanceFootSpeeds);
  const pass = {
    atLeast10ConsecutiveThrows: cycles.length >= 10 && stoppedAt === null,
    apexWithin025: abs(apexErr).every((x) => x <= 0.25),
    // Prima: distanza dall'asse fisso in volo ≤ 0,20 m. Ora la deriva casuale sposta volutamente il
    // pallone e l'atleta lo insegue: si misura la precisione dell'inseguimento, cioè la distanza tra
    // pallone e punto ideale di ricezione (che segue il corpo) al contatto, con soglia più stretta.
    catchWithin010OfIdealPoint: horiz.every((x) => x <= 0.1),
    // Deriva orizzontale reale e realizzata in presa (velocità di rilascio misurata ≈ estratta).
    driftNonZero: Math.max(...cycles.map((c) => Math.hypot(c.drift.x, c.drift.y))) > 0.1,
    driftApplied: cycles.every((c) => Math.hypot(c.effectiveDrift.x - c.drift.x, c.effectiveDrift.y - c.drift.y) <= 0.05),
    // Il corpo si sposta davvero (traslazione fisica nel solver) e insegue il riferimento entro 5 cm.
    bodyMoves: Math.max(...cycles.map((c) => c.bodyTravel)) > 0.2 && loco.pathLengthM > 2,
    bodyTracksReference: loco.maxTrackingErrorM < 0.05 && loco.maxYawTrackingErrorRad < 0.05,
    noBallLossDefault: st.losses === 0 && cycles.every((c) => !c.lost),
    contactGoal120ms: contact.every((x) => x <= 0.12),
    contactMax200ms: contact.every((x) => x <= 0.2),
    noNaN: nonFinite === 0,
    noBallDrop: stoppedAt === null && sim.status().fault === null,
    noAssistInFlight:
      flightExternalTicks === 0 &&
      cycles.every((c) => c.flightAssistTicks === 0) &&
      sim.flightAssistViolations === 0 &&
      sim.lostBallForceViolations === 0,
    jointLimits: worstLimit.value < 0.05,
    ballistic: maxBallisticAccErr < 1e-6,
    // Andatura nel palleggio (KDP-75): niente corsa sul posto. Passi alternati con doppio appoggio, senza
    // fasi di volo da corsa (contatti del solver; il volo del salto è escluso), e nessuno stato di corsa.
    gaitNoRunningFlight: support.flight / (support.flight + support.single + support.double) < 0.02,
    // Almeno 1,5 cambi d'appoggio singolo per secondo d'andatura (il tempo in salto e nelle transizioni è escluso).
    gaitAlternation: support.switches >= (support.flight + support.single + support.double) * dt * 1.5,
    gaitDoubleSupport: support.double / (support.flight + support.single + support.double) > 0.05,
    gaitNoRunStates: [...sim.telemetry.stateTicks.keys()].every((k) => !/^running\.locomotion\.(running|braking)\./.test(k)),
    // Target gaussiano per rilancio: entro ±1 m (3σ) dal nominale e realmente variabile.
    targetsWithin1m: cycles.every((c) => Math.abs(c.target - sim.nominalTargetZ) <= sim.config.palleggio.params.target.maxDeviation),
    targetsVary: stat(cycles.map((c) => c.target)).max - stat(cycles.map((c) => c.target)).min > 0.5,
    // Braccia a riposo lungo i fianchi in ogni volo, pronte in ricezione con il margine configurato.
    // In ogni volo le braccia vanno a riposo lungo i fianchi oppure, se il volo non lo consente
    // (`restWindow`, ripetizione ravvicinata), restano alte sopra la fronte: mai a metà (KDP-72).
    armsRestOrHighEveryFlight: cycles.every((c) => (c.restReached ? c.minPalmZ < 1.0 : c.minPalmZ > 1.7)),
    armsReadyWithMargin: cycles.every((c) => c.readyLead >= sim.config.palleggio.params.timing.prepMargin),
    // Palleggio in salto (KDP-72): tronco prevalentemente verticale all'impatto (prima: schiena
    // inclinata > 5°), mani davanti e sopra la fronte, sguardo verso il pallone. Con il tronco
    // verticale il collo del modello è al limite di estensione (-0,90 rad): soglia dello sguardo 20°.
    trunkNearVerticalAtImpact: impact.every((x) => x.torsoBackLeanDeg >= 0 && x.torsoBackLeanDeg < 5),
    handsAboveAndAheadOfForehead: impact.every((x) => x.palmsAheadOfForeheadM > 0.05 && x.palmsAboveForeheadM > 0.1),
    gazeTowardsBall: impact.every((x) => x.gazeToBallDeg < 20),
    // Ogni contatto dei palleggi in salto avviene in volo, mai in quelli a piedi a terra; durante caricamento e ammortizzazione i piedi sono a terra.
    contactsInAir: jumpContacts.total >= 10 && jumpContacts.airborne === jumpContacts.total,
    groundedContactsOnFloor: jumpContacts.grounded >= 10 && jumpContacts.groundedAirborne === 0,
    feetDownInPushAndLanding:
      (jumpFeetOff.push ?? 0) / Math.max(1, jumpTicks.push ?? 0) < 0.05 && (jumpFeetOff.land ?? 0) / Math.max(1, jumpTicks.land ?? 0) < 0.1,
    // Collisioni tra segmenti attive nel solver: compenetrazione limitata alla cedevolezza dei contatti morbidi.
    noSelfPenetration: selfContact.worstPenetrationM < 0.03,
    // Tutti gli stati foglia di corsa e gestione del pallone visitati.
    allStatesVisited: [
      'running.locomotion.walking.leftStance',
      'running.locomotion.walking.rightStance',
      'running.locomotion.walking.doubleSupport',
      'running.locomotion.jumping.doubleSupport',
      'running.locomotion.jumping.flight',
      'running.juggle.free.ball.rising',
      'running.juggle.free.ball.falling',
      'running.juggle.free.arms.lowering',
      'running.juggle.free.arms.rest',
      'running.juggle.free.arms.raising',
      'running.juggle.free.arms.anticipate',
      'running.juggle.handling.contact',
      'running.juggle.handling.push',
      'running.juggle.handling.release',
    ].every((p) => (sim.telemetry.stateTicks.get(p) ?? 0) > 0),
  };
  const wasm = readFileSync(createRequire(import.meta.url).resolve('@mujoco/mujoco/mujoco.wasm'));
  const results = {
    generatedAt: new Date().toISOString(),
    environment: { node: process.version, platform: `${os.platform()} ${os.release()}`, cpu: os.cpus()[0]?.model, cores: os.cpus().length },
    solver: { package: '@mujoco/mujoco@4.1.0', build: 'single-thread', wasmSha256: createHash('sha256').update(wasm).digest('hex'), wasmBytes: wasm.length },
    config: {
      dt,
      warmupSeconds: WARMUP,
      measuredSeconds: MEASURED,
      nominalTargetZ: sim.nominalTargetZ,
      idealOffsetBodyFrame: sim.idealOffset,
      headReferenceZ: sim.headReferenceZ,
      stabilization: STABILIZATION_MODE,
      seeds: { target: sim.config.palleggio.params.target.seed, drift: sim.config.palleggio.params.drift.seed },
      drift: sim.config.palleggio.params.drift,
      locomotion: sim.config.locomotion,
    },
    outcome: { finalState: sim.state, fault: sim.status().fault, stoppedAt, simulatedTime: e.time },
    pass,
    metrics: {
      cyclesMeasured: cycles.length,
      apexError: stat(apexErr),
      apex: stat(cycles.map((c) => c.apex)),
      catchOffsetFromIdealPointM: stat(horiz),
      contactDurationS: stat(contact),
      gripDurationS: stat(cycles.map((c) => c.gripDuration)),
      releaseSpeed: stat(cycles.map((c) => c.releaseSpeed)),
      releaseHeight: stat(cycles.map((c) => c.releaseHeight)),
      peakHandForceN: stat(cycles.map((c) => c.peakHandForce)),
      horizontalAssistImpulseNs: stat(cycles.map((c) => c.assistImpulse)),
      gripForceLimitHits: sim.gripForceLimitHits,
      flightTicks,
      flightTicksWithExternalForceOrGrip: flightExternalTicks,
      maxBallisticAccelerationError: maxBallisticAccErr,
      worstJointLimitPenetrationRad: worstLimit,
      ticksWithJointAtLimit: limitContactTicks,
      locomotion: {
        maxTrackingErrorM: loco.maxTrackingErrorM,
        maxYawTrackingErrorRad: loco.maxYawTrackingErrorRad,
        pathLengthM: loco.pathLengthM,
        maxReferenceSpeedMs: loco.maxSpeed,
        workspace: { min: loco.min, max: loco.max },
        yawRangeRad: [loco.yawMin, loco.yawMax],
        interceptTicks: loco.interceptTicks,
        bodyTravelPerFlightM: stat(cycles.map((c) => c.bodyTravel)),
        stanceFootSpeedMs: { p50: footP.p50, p95: footP.p95, n: footP.n },
      },
      drift: {
        sampledMs: stat(cycles.map((c) => Math.hypot(c.drift.x, c.drift.y))),
        effectiveMs: stat(cycles.map((c) => Math.hypot(c.effectiveDrift.x, c.effectiveDrift.y))),
        maxSampledVsEffectiveErrorMs: Math.max(...cycles.map((c) => Math.hypot(c.effectiveDrift.x - c.drift.x, c.effectiveDrift.y - c.drift.y))),
      },
      ballLifecycle: { losses: st.losses, respawns: st.respawns, generation: st.ballGeneration, lossCounts: sim.lossCounts },
      gait: {
        pelvisVerticalRangeM: gait.pelvisMax - gait.pelvisMin,
        footLiftM: gait.footMax.map((x, k) => x - gait.footMin[k]),
        flightFraction: support.flight / (support.flight + support.single + support.double),
        singleSupportFraction: support.single / (support.flight + support.single + support.double),
        doubleSupportFraction: support.double / (support.flight + support.single + support.double),
        jumpTicksByStage: jumpTicks,
        jumpFeetOffByStage: jumpFeetOff,
        jumpContacts,
        supportSwitches: support.switches,
        cadenceStepsPerS: { ready: sim.config.locomotion.gait.ready.cadence, walkMax: sim.config.locomotion.gait.walk.maxCadence },
        locomotionStateTicks: Object.fromEntries([...sim.telemetry.stateTicks].filter(([k]) => k.startsWith('running.locomotion.'))),
      },
      targets: {
        nominal: sim.nominalTargetZ,
        sigma: sim.config.palleggio.params.target.sigma,
        maxDeviation: sim.config.palleggio.params.target.maxDeviation,
        seed: sim.config.palleggio.params.target.seed,
        sampled: stat(cycles.map((c) => c.target)),
        sampleStd: (() => {
          const d = cycles.map((c) => c.target - sim.nominalTargetZ);
          const mu = d.reduce((a, b) => a + b, 0) / d.length;
          return Math.sqrt(d.reduce((a, b) => a + (b - mu) ** 2, 0) / d.length);
        })(),
      },
      arms: {
        minPalmZDuringFlightM: stat(cycles.map((c) => c.minPalmZ)),
        readyLeadS: stat(cycles.map((c) => c.readyLead)),
        restReachedCycles: cycles.filter((c) => c.restReached).length,
      },
      impactPosture: {
        gazeToBallDeg: stat(impact.map((x) => x.gazeToBallDeg)),
        palmsAheadOfForeheadM: stat(impact.map((x) => x.palmsAheadOfForeheadM)),
        palmsAboveForeheadM: stat(impact.map((x) => x.palmsAboveForeheadM)),
        torsoBackLeanDeg: stat(impact.map((x) => x.torsoBackLeanDeg)),
      },
      selfContact: {
        ticksWithContact: selfContact.ticks,
        worstPenetrationM: selfContact.worstPenetrationM,
        pairs: selfContact.pairs,
      },
      ik: {
        armSolver: sim.config.ik.armSolver,
        gazeRequestedTicks: gaze.requestedTicks,
        gazeAtNeckLimitTicks: gaze.limitTicks,
        monitoredPairs: sim.ik.monitoredPairs.length,
      },
      stateMachine: {
        // Tempo trascorso in ogni foglia (intera esecuzione) e ingressi per regione.
        secondsInState: Object.fromEntries([...sim.telemetry.stateTicks].map(([k, v]) => [k, +(v * dt).toFixed(3)])),
        entries: Object.fromEntries(sim.telemetry.stateEntries),
        transitionsLogged: sim.telemetry.transitions.size,
      },
      tickDurationMs: tickP,
    },
    cycles,
  };
  mkdirSync(new URL('../validation/', import.meta.url), { recursive: true });
  writeFileSync(new URL('../validation/results.json', import.meta.url), JSON.stringify(results, null, 2));
  console.log(JSON.stringify({ outcome: results.outcome, pass, metrics: results.metrics }, null, 2));
  sim.dispose();
  expect(Object.values(pass).every(Boolean)).toBe(true);
});
