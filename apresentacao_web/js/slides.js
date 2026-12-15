import * as THREE from 'three';
import {
  PARAMS_REAIS,
  degToRad,
  forwardKinematics,
  inverseKinematics,
  mat3InverseSE2,
  mat3VecMul,
} from './kinematics.js';
import {
  addStudioLighting,
  createRGBTriad,
  createRoboticArm,
  createWorkspaceEnvironment,
} from './robot3d.js';

function stopEvt(el) {
  for (const evt of ['pointerdown', 'mousedown', 'touchstart', 'click', 'wheel', 'keydown']) {
    el.addEventListener(evt, (e) => e.stopPropagation());
  }
}

function formatMatrixHTML(M, title, accentClass = '') {
  const f = (v) => (Math.abs(v) < 0.00005 ? '0.000' : v.toFixed(3));
  return `
    <div class="matrix-card">
      <div class="matrix-card-title ${accentClass}">${title}</div>
      <div class="matrix-grid">
        <span class="rot-cell">${f(M[0][0])}</span>
        <span class="rot-cell">${f(M[0][1])}</span>
        <span class="trans-cell">${f(M[0][2])}</span>
        <span class="rot-cell">${f(M[1][0])}</span>
        <span class="rot-cell">${f(M[1][1])}</span>
        <span class="trans-cell">${f(M[1][2])}</span>
        <span class="hom-cell">0</span>
        <span class="hom-cell">0</span>
        <span class="hom-cell">1</span>
      </div>
    </div>
  `;
}

export function initAll3DSlides(sceneManager) {
  setupSlide1Hero(sceneManager);
  setupSlide2DoF(sceneManager);
  setupSlide3Frames(sceneManager);
  setupSlide5Rigidity(sceneManager);
  setupSlide6ForwardLab(sceneManager);
  setupSlide7NonCommutative(sceneManager);
  setupSlide8InverseKinematics(sceneManager);
  setupSlide9InverseMatrix(sceneManager);
}

/* ==========================================================================
   SLIDE 1: CAPA HERO (Animação suave contínua)
   ========================================================================== */
function setupSlide1Hero(sceneManager) {
  const slideEl = document.getElementById('slide-1');
  const stageEl = document.getElementById('stage-1');
  if (!slideEl || !stageEl) return;

  let arm;
  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [5.4, 3.6, 11.4],
    target: [2.4, 2.0, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: true, showBaseVector: true }));
      arm = createRoboticArm();
      arm.setTriadsVisible({ t1: true, t2: true, tE: true });
      scene.add(arm.root);

      return {
        onUpdate(_dt, t) {
          const t1 = 42 + 26 * Math.sin(t * 0.75);
          const t2 = 30 + 36 * Math.cos(t * 1.05);
          const t0 = 16 * Math.sin(t * 0.45);
          arm.setPose(t1, t2, t0);
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 2: CONTEXTO, DoF E CINEMÁTICA
   ========================================================================== */
function setupSlide2DoF(sceneManager) {
  const slideEl = document.getElementById('slide-2');
  const stageEl = document.getElementById('stage-2');
  const statusEl = document.getElementById('slide2-dof-status');
  if (!slideEl || !stageEl) return;

  let mode = 'all'; // 'base' | 'shoulder' | 'elbow' | 'all'
  let arm;

  const buttons = slideEl.querySelectorAll('[data-dof-mode]');
  buttons.forEach((btn) => {
    stopEvt(btn);
    btn.addEventListener('click', () => {
      mode = btn.dataset.dofMode;
      buttons.forEach((b) => b.classList.toggle('active', b === btn));
      const labels = {
        base: 'DoF 0: Giro da base em torno do eixo vertical Y (extensão 3D θ₀)',
        shoulder: 'DoF 1: Junta do ombro — rotação θ₁ em torno do eixo Z',
        elbow: 'DoF 2: Junta do cotovelo — rotação relativa θ₂ em torno do eixo Z',
        all: 'Manipulador articulado: juntas rotativas acopladas (2 DoF planares + giro 3D)',
      };
      if (statusEl) statusEl.textContent = labels[mode];
    });
  });

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [5.0, 3.3, 11.2],
    target: [2.4, 2.0, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: false, showBaseVector: true }));
      arm = createRoboticArm();
      arm.setTriadsVisible({ t1: true, t2: true, tE: true });
      scene.add(arm.root);

      return {
        onUpdate(_dt, t) {
          let t0 = 0;
          let t1 = 45;
          let t2 = 30;
          if (mode === 'base') {
            t0 = 45 * Math.sin(t * 1.4);
            arm.setHighlight({ base: true, shoulder: false, elbow: false });
          } else if (mode === 'shoulder') {
            t1 = 45 + 38 * Math.sin(t * 1.5);
            arm.setHighlight({ base: false, shoulder: true, elbow: false });
          } else if (mode === 'elbow') {
            t2 = 15 + 55 * Math.sin(t * 1.6);
            arm.setHighlight({ base: false, shoulder: false, elbow: true });
          } else {
            t0 = 18 * Math.sin(t * 0.7);
            t1 = 42 + 24 * Math.sin(t * 1.1);
            t2 = 28 + 34 * Math.cos(t * 1.3);
            arm.setHighlight({ base: true, shoulder: true, elbow: true });
          }
          arm.setPose(t1, t2, t0);
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 3: REFERENCIAIS LOCAIS (Rotação vs. Translação)
   ========================================================================== */
function setupSlide3Frames(sceneManager) {
  const slideEl = document.getElementById('slide-3');
  const stageEl = document.getElementById('stage-3');
  const statusEl = document.getElementById('slide3-status');
  if (!slideEl || !stageEl) return;

  let mode = 'frames'; // 'rot' | 'trans' | 'frames'
  let arm;
  let curTx = 2.0, curTy = 1.0, curT1 = 45, curT2 = 30;

  const buttons = slideEl.querySelectorAll('[data-frame-mode]');
  buttons.forEach((btn) => {
    stopEvt(btn);
    btn.addEventListener('click', () => {
      mode = btn.dataset.frameMode;
      buttons.forEach((b) => b.classList.toggle('active', b === btn));
      const msgs = {
        rot: 'Só Rotação: T(0) = 0 (origem fixa) → Transformação Linear R(θ)',
        trans: 'Só Translação: T(0) = t = (2, 1) ≠ 0 → Transformação Afim (não linear em ℝ²)',
        frames: 'Referenciais Locais: cada junta carrega seu próprio sistema {1}, {2}, {E}',
      };
      if (statusEl) statusEl.textContent = msgs[mode];
    });
  });

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [3.6, 2.8, 10.8],
    target: [2.2, 1.8, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: false, showBaseVector: true }));
      arm = createRoboticArm({ tx: 0, ty: 0 });
      arm.setTriadsVisible({ t1: true, t2: true, tE: true });
      scene.add(arm.root);

      return {
        onUpdate(dt, t) {
          let targetTx = PARAMS_REAIS.tx;
          let targetTy = PARAMS_REAIS.ty;
          let targetT1 = 45;
          let targetT2 = 30;

          if (mode === 'rot') {
            targetTx = 0;
            targetTy = 0;
            targetT1 = 40 * Math.sin(t * 1.2) + 25;
            targetT2 = 30 * Math.cos(t * 1.2);
          } else if (mode === 'trans') {
            const wave = 0.5 + 0.5 * Math.sin(t * 1.25);
            targetTx = PARAMS_REAIS.tx * wave;
            targetTy = PARAMS_REAIS.ty * wave;
            targetT1 = 0;
            targetT2 = 0;
          } else {
            targetTx = PARAMS_REAIS.tx;
            targetTy = PARAMS_REAIS.ty;
            targetT1 = 45 + 18 * Math.sin(t * 0.9);
            targetT2 = 30 + 22 * Math.cos(t * 1.1);
          }

          const k = Math.min(1, dt * 6.0);
          curTx += (targetTx - curTx) * k;
          curTy += (targetTy - curTy) * k;
          curT1 += (targetT1 - curT1) * k;
          curT2 += (targetT2 - curT2) * k;

          arm.root.position.set(curTx, curTy, 0);
          arm.setPose(curT1, curT2, 0);
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 5: ORTOGONALIDADE E MOVIMENTO RÍGIDO
   ========================================================================== */
function setupSlide5Rigidity(sceneManager) {
  const slideEl = document.getElementById('slide-5');
  const stageEl = document.getElementById('stage-5');
  const elL1 = document.getElementById('s5-l1');
  const elL2 = document.getElementById('s5-l2');
  const elDet = document.getElementById('s5-det');
  const elOrt = document.getElementById('s5-ort');
  const toggleBtn = document.getElementById('s5-toggle-btn');
  if (!slideEl || !stageEl) return;

  let paused = false;
  let localT = 0;
  let arm;

  if (toggleBtn) {
    stopEvt(toggleBtn);
    toggleBtn.addEventListener('click', () => {
      paused = !paused;
      toggleBtn.textContent = paused ? 'Retomar Rotação' : 'Pausar Rotação';
      toggleBtn.classList.toggle('active', !paused);
    });
  }

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [3.2, 2.2, 11.6],
    target: [2.0, 1.2, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: true, showBaseVector: true }));
      arm = createRoboticArm();
      arm.setTriadsVisible({ t1: true, t2: true, tE: false });
      scene.add(arm.root);

      return {
        onUpdate(dt) {
          if (!paused) localT += dt;
          const t1 = ((localT * 42) % 360) - 180;
          const t2 = 55 * Math.sin(localT * 1.4);
          arm.setPose(t1, t2, 0);

          const fk = forwardKinematics(t1, t2, 0);
          if (elL1) elL1.textContent = fk.length1.toFixed(4);
          if (elL2) elL2.textContent = fk.length2.toFixed(4);
          if (elDet) elDet.textContent = fk.detMtotal.toFixed(4);
          if (elOrt) elOrt.textContent = fk.orthoErr2.toExponential(2);
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 6: CINEMÁTICA DIRETA AO VIVO (Laboratório 3D Interativo)
   ========================================================================== */
function setupSlide6ForwardLab(sceneManager) {
  const slideEl = document.getElementById('slide-6');
  const stageEl = document.getElementById('stage-6');
  const slT1 = document.getElementById('s6-t1');
  const slT2 = document.getElementById('s6-t2');
  const slT0 = document.getElementById('s6-t0');
  const valT1 = document.getElementById('s6-t1-val');
  const valT2 = document.getElementById('s6-t2-val');
  const valT0 = document.getElementById('s6-t0-val');
  const matricesBox = document.getElementById('s6-matrices');
  const endBox = document.getElementById('s6-end-coords');
  const resetBtn = document.getElementById('s6-reset');
  if (!slideEl || !stageEl) return;

  let theta1 = PARAMS_REAIS.theta1Init;
  let theta2 = PARAMS_REAIS.theta2Init;
  let theta0 = 0;
  let arm;

  const updateHUD = () => {
    if (valT1) valT1.textContent = `${theta1.toFixed(1)}°`;
    if (valT2) valT2.textContent = `${theta2.toFixed(1)}°`;
    if (valT0) valT0.textContent = `${theta0.toFixed(1)}°`;

    const fk = forwardKinematics(theta1, theta2, theta0);
    if (matricesBox) {
      matricesBox.innerHTML =
        formatMatrixHTML(fk.M1, 'M₁ = T(2,1)·R(θ₁)', 'c-coral') +
        formatMatrixHTML(fk.M2, 'M₂ = T(3,0)·R(θ₂)', 'c-violet') +
        formatMatrixHTML(fk.Mtotal, 'M_total = M₁·M₂', 'c-cyan');
    }
    if (endBox) {
      const [ex, ey, ez] = fk.end3D;
      endBox.textContent =
        Math.abs(theta0) < 0.05
          ? `Efetuador 2D = (${fk.end2D[0].toFixed(4)}, ${fk.end2D[1].toFixed(4)})`
          : `Efetuador 3D = (${ex.toFixed(3)}, ${ey.toFixed(3)}, ${ez.toFixed(3)})`;
    }
  };

  for (const sl of [slT1, slT2, slT0]) {
    if (!sl) continue;
    stopEvt(sl);
    sl.addEventListener('input', () => {
      theta1 = parseFloat(slT1.value);
      theta2 = parseFloat(slT2.value);
      theta0 = parseFloat(slT0.value);
      updateHUD();
    });
  }

  if (resetBtn) {
    stopEvt(resetBtn);
    resetBtn.addEventListener('click', () => {
      theta1 = PARAMS_REAIS.theta1Init;
      theta2 = PARAMS_REAIS.theta2Init;
      theta0 = 0;
      if (slT1) slT1.value = theta1;
      if (slT2) slT2.value = theta2;
      if (slT0) slT0.value = theta0;
      updateHUD();
    });
  }

  updateHUD();

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [4.6, 3.2, 11.6],
    target: [2.4, 1.8, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: true, showBaseVector: true }));
      arm = createRoboticArm();
      arm.setTriadsVisible({ t1: true, t2: true, tE: true });
      scene.add(arm.root);

      return {
        onEnter() {
          updateHUD();
        },
        onUpdate() {
          arm.setPose(theta1, theta2, theta0);
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 7: NÃO-COMUTATIVIDADE NA PRÁTICA (M1*M2 != M2*M1)
   ========================================================================== */
function setupSlide7NonCommutative(sceneManager) {
  const slideEl = document.getElementById('slide-7');
  const stageEl = document.getElementById('stage-7');
  const statusEl = document.getElementById('s7-status');
  if (!slideEl || !stageEl) return;

  let mode = 'both'; // 'correct' | 'inverted' | 'both'
  let validArm, invGroup, gapLine, validMarker, invMarker;
  let animBlend = 1.0;

  const buttons = slideEl.querySelectorAll('[data-comm-mode]');
  buttons.forEach((btn) => {
    stopEvt(btn);
    btn.addEventListener('click', () => {
      mode = btn.dataset.commMode;
      buttons.forEach((b) => b.classList.toggle('active', b === btn));
      animBlend = 0.0;
      const msgs = {
        correct: 'Ordem Correta M₁·M₂: Efetuador acoplado em (4.6390, 5.0532)',
        inverted: 'Ordem Invertida M₂·M₁: quebra a junta! Efetuador vai para (4.7497, 3.7979)',
        both: 'Comparação simultânea: diferença real de Δ = 1.2602 unidades!',
      };
      if (statusEl) statusEl.textContent = msgs[mode];
    });
  });

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [4.4, 3.0, 9.0],
    target: [3.2, 2.5, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: false, showBaseVector: true }));

      const fk = forwardKinematics(45, 30, 0);

      // Braço válido (M1 * M2)
      validArm = createRoboticArm();
      validArm.setPose(45, 30, 0);
      validArm.setTriadsVisible({ t1: true, t2: true, tE: false });
      scene.add(validArm.root);

      // Representação geométrica da ordem invertida (M2 * M1):
      // M2*M1 posiciona a origem do Elo 2 em (M2*M1).t = (4.2321, 1.8660) com ângulo 75°
      // deixando o Elo 2 desconectado do Elo 1!
      invGroup = new THREE.Group();
      const matBroken = new THREE.MeshStandardMaterial({
        color: 0xfbbf24,
        emissive: 0x92400e,
        emissiveIntensity: 0.35,
        roughness: 0.3,
        metalness: 0.5,
      });
      const matBrokenJoint = new THREE.MeshStandardMaterial({
        color: 0x1e293b,
        roughness: 0.4,
        metalness: 0.7,
      });

      const brokenPivot = new THREE.Group();
      brokenPivot.position.set(fk.Minverted[0][2], fk.Minverted[1][2], 0.14);
      brokenPivot.rotation.z = degToRad(75);
      const beamInv = new THREE.Mesh(new THREE.BoxGeometry(2.0, 0.12, 0.10), matBroken);
      beamInv.position.set(1.0, 0, 0);
      const jointInv = new THREE.Mesh(
        new THREE.CylinderGeometry(0.18, 0.18, 0.25, 20),
        matBrokenJoint
      );
      jointInv.rotation.x = Math.PI / 2;
      const tipInv = new THREE.Mesh(new THREE.OctahedronGeometry(0.13, 0), matBroken);
      tipInv.position.set(2.0, 0, 0);
      brokenPivot.add(beamInv, jointInv, tipInv);
      invGroup.add(brokenPivot);
      scene.add(invGroup);

      // Linha de erro entre P_final (M1*M2) e P_inv (M2*M1)
      const pValid = new THREE.Vector3(fk.end2D[0], fk.end2D[1], 0.12);
      const pInv = new THREE.Vector3(fk.endInverted2D[0], fk.endInverted2D[1], 0.14);
      gapLine = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints([pValid, pInv]),
        new THREE.LineDashedMaterial({ color: 0xfbbf24, dashSize: 0.18, gapSize: 0.10 })
      );
      gapLine.computeLineDistances();
      scene.add(gapLine);

      validMarker = new THREE.Mesh(
        new THREE.SphereGeometry(0.14, 16, 16),
        new THREE.MeshBasicMaterial({ color: 0x38bdf8 })
      );
      validMarker.position.copy(pValid);
      scene.add(validMarker);

      invMarker = new THREE.Mesh(
        new THREE.SphereGeometry(0.14, 16, 16),
        new THREE.MeshBasicMaterial({ color: 0xfbbf24 })
      );
      invMarker.position.copy(pInv);
      scene.add(invMarker);

      return {
        onUpdate(dt, t) {
          animBlend = Math.min(1.0, animBlend + dt * 1.4);
          if (mode === 'correct') {
            validArm.root.visible = true;
            validArm.link2Group.visible = true;
            validMarker.visible = true;
            invGroup.visible = false;
            invMarker.visible = false;
            gapLine.visible = false;
            validArm.setPose(45 * animBlend, 30 * animBlend, 0);
          } else if (mode === 'inverted') {
            validArm.root.visible = true;
            validArm.link2Group.visible = false;
            validArm.setPose(45, 30, 0);
            validMarker.visible = false;
            invGroup.visible = true;
            invMarker.visible = true;
            gapLine.visible = true;
            const pulse = 1.0 + 0.16 * Math.sin(t * 5.0);
            invMarker.scale.setScalar(pulse);
          } else {
            validArm.root.visible = true;
            validArm.link2Group.visible = true;
            validArm.setPose(45, 30, 0);
            validMarker.visible = true;
            invGroup.visible = true;
            invMarker.visible = true;
            gapLine.visible = true;
            const pulse = 1.0 + 0.15 * Math.sin(t * 4.5);
            invMarker.scale.setScalar(pulse);
          }
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 8: CINEMÁTICA INVERSA, ESPAÇO DE TRABALHO E SINGULARIDADES
   ========================================================================== */
function setupSlide8InverseKinematics(sceneManager) {
  const slideEl = document.getElementById('slide-8');
  const stageEl = document.getElementById('stage-8');
  const statusEl = document.getElementById('s8-status');
  const valCoords = document.getElementById('s8-coords');
  const valAngles = document.getElementById('s8-angles');
  const valJac = document.getElementById('s8-jac');
  if (!slideEl || !stageEl) return;

  let targetX = 5.2357;
  let targetY = 0.8977;
  let branch = 'up'; // 'up' | 'down'
  let curT1 = 35.35, curT2 = -102.12;
  let goalT1 = 35.35, goalT2 = -102.12;
  let arm, targetMesh, clampedMesh, projLine;

  const solveAndUpdate = () => {
    const ik = inverseKinematics(targetX, targetY, branch);
    goalT1 = ik.theta1;
    goalT2 = ik.theta2;

    if (valCoords) {
      valCoords.textContent = `Alvo (${targetX.toFixed(2)}, ${targetY.toFixed(2)}) | d = ${ik.distOrig.toFixed(2)}`;
    }
    if (valAngles) {
      valAngles.textContent = `θ₁ = ${ik.theta1.toFixed(1)}°, θ₂ = ${ik.theta2.toFixed(1)}°`;
    }
    if (valJac) {
      valJac.textContent = `det(J) = ${ik.jacobianDet.toFixed(2)} | |det(J)| = ${Math.abs(ik.jacobianDet).toFixed(2)}`;
    }

    if (statusEl) {
      statusEl.className = 'status-banner';
      if (!ik.inReach) {
        statusEl.classList.add('warn');
        statusEl.textContent = `Fora do anel [1.0, 5.0] → projetado em (${ik.targetReachable[0].toFixed(2)}, ${ik.targetReachable[1].toFixed(2)})`;
      } else if (!ik.solutionValid) {
        statusEl.classList.add('warn');
        statusEl.textContent = `Resíduo da posição acima da tolerância (${ik.positionError.toExponential(2)}).`;
      } else if (ik.singularExact) {
        statusEl.classList.add('warn');
        statusEl.textContent = 'Configuração singular: o efetuador perde uma direção cartesiana instantânea.';
      } else if (ik.nearSingularity) {
        statusEl.classList.add('warn');
        statusEl.textContent = 'Próximo de singularidade (critério heurístico: |sen(θ₂)| < 0,06).';
      } else {
        statusEl.classList.add('ok');
        statusEl.textContent = ik.targetReached
          ? `Alvo alcançado (${branch === 'up' ? 'Cotovelo p/ Cima' : 'Cotovelo p/ Baixo'})`
          : 'A solução não reproduziu o alvo dentro da tolerância numérica.';
      }
    }

    if (targetMesh) targetMesh.position.set(targetX, targetY, 0.08);
    if (clampedMesh && projLine) {
      if (ik.inReach) {
        clampedMesh.visible = false;
        projLine.visible = false;
      } else {
        clampedMesh.visible = true;
        projLine.visible = true;
        clampedMesh.position.set(ik.targetReachable[0], ik.targetReachable[1], 0.08);
        projLine.geometry.setFromPoints([
          new THREE.Vector3(targetX, targetY, 0.06),
          new THREE.Vector3(ik.targetReachable[0], ik.targetReachable[1], 0.06),
        ]);
        projLine.computeLineDistances();
      }
    }
  };

  // Presets
  const presetBtns = slideEl.querySelectorAll('[data-ik-preset]');
  presetBtns.forEach((btn) => {
    stopEvt(btn);
    btn.addEventListener('click', () => {
      const [px, py] = btn.dataset.ikPreset.split(',').map(Number);
      targetX = px;
      targetY = py;
      solveAndUpdate();
    });
  });

  // Branch toggle
  const branchBtns = slideEl.querySelectorAll('[data-ik-branch]');
  branchBtns.forEach((btn) => {
    stopEvt(btn);
    btn.addEventListener('click', () => {
      branch = btn.dataset.ikBranch;
      branchBtns.forEach((b) => b.classList.toggle('active', b === btn));
      solveAndUpdate();
    });
  });

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [2.2, 1.2, 11.4],
    target: [2.2, 1.0, 0],
    setup({ scene, camera }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: true, showBaseVector: true }));

      arm = createRoboticArm();
      arm.setTriadsVisible({ t1: true, t2: true, tE: false });
      scene.add(arm.root);

      targetMesh = new THREE.Mesh(
        new THREE.SphereGeometry(0.16, 18, 18),
        new THREE.MeshBasicMaterial({ color: 0x22c55e })
      );
      scene.add(targetMesh);

      clampedMesh = new THREE.Mesh(
        new THREE.SphereGeometry(0.15, 16, 16),
        new THREE.MeshBasicMaterial({ color: 0xf59e0b })
      );
      clampedMesh.visible = false;
      scene.add(clampedMesh);

      projLine = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
        new THREE.LineDashedMaterial({ color: 0xf59e0b, dashSize: 0.2, gapSize: 0.12 })
      );
      projLine.visible = false;
      scene.add(projLine);

      // Raycasting no clique do plano XY (ignorando arrastos de OrbitControls e botões internos)
      const raycaster = new THREE.Raycaster();
      const xyPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
      const hitPoint = new THREE.Vector3();
      let downX = 0, downY = 0, downOnButton = false;

      stageEl.addEventListener('pointerdown', (e) => {
        downX = e.clientX;
        downY = e.clientY;
        downOnButton = Boolean(e.target.closest('button'));
      });

      stageEl.addEventListener('pointerup', (e) => {
        if (downOnButton || e.target.closest('button')) return;
        if (Math.hypot(e.clientX - downX, e.clientY - downY) > 6) return;
        const rect = stageEl.getBoundingClientRect();
        const ndc = new THREE.Vector2(
          ((e.clientX - rect.left) / rect.width) * 2 - 1,
          -((e.clientY - rect.top) / rect.height) * 2 + 1
        );
        raycaster.setFromCamera(ndc, camera);
        if (raycaster.ray.intersectPlane(xyPlane, hitPoint)) {
          targetX = Math.max(-5.5, Math.min(9.5, hitPoint.x));
          targetY = Math.max(-5.0, Math.min(7.5, hitPoint.y));
          solveAndUpdate();
        }
      });

      solveAndUpdate();

      return {
        onEnter() {
          solveAndUpdate();
        },
        onUpdate(dt) {
          const lerpAngle = (cur, target) => {
            let diff = ((target - cur + 540) % 360) - 180;
            return cur + diff * Math.min(1, dt * 8.0);
          };
          curT1 = lerpAngle(curT1, goalT1);
          curT2 = lerpAngle(curT2, goalT2);
          arm.setPose(curT1, curT2, 0);
        },
      };
    },
  });
}

/* ==========================================================================
   SLIDE 9: MATRIZ INVERSA (M^-1) E REVERSIBILIDADE GEOMÉTRICA
   ========================================================================== */
function setupSlide9InverseMatrix(sceneManager) {
  const slideEl = document.getElementById('slide-9');
  const stageEl = document.getElementById('stage-9');
  const statusEl = document.getElementById('s9-status');
  const pointEl = document.getElementById('s9-point');
  if (!slideEl || !stageEl) return;

  let dir = 1; // 1 = M -> Global, 0 = M^-1 -> Local
  let u = 1.0; // 0 = Local, 1 = Global
  let arm, movingFrame2, probePoint, trailLine;

  const fk = forwardKinematics(45, 30, 0);
  const MtotalInv = mat3InverseSE2(fk.Mtotal);
  const pLocal2 = [2.0, 0.0, 1.0];
  const pGlobal = [fk.end2D[0], fk.end2D[1], 1.0];
  const pBack = mat3VecMul(MtotalInv, pGlobal);
  const j2x = fk.joint2_2D[0];
  const j2y = fk.joint2_2D[1];

  const buttons = slideEl.querySelectorAll('[data-inv-dir]');
  buttons.forEach((btn) => {
    stopEvt(btn);
    btn.addEventListener('click', () => {
      dir = btn.dataset.invDir === 'forward' ? 1 : 0;
      buttons.forEach((b) => b.classList.toggle('active', b === btn));
      if (statusEl) {
        statusEl.textContent =
          dir === 1
            ? 'Aplicando M_total = M₁·M₂: [2, 0, 1]ᵀ → Global (4.6390, 5.0532)'
            : 'Aplicando M_total⁻¹ = M₂⁻¹·M₁⁻¹: Global → Local {2} [2.0000, 0.0000, 1]ᵀ';
      }
    });
  });

  sceneManager.register({
    slideEl,
    stageEl,
    cameraPos: [3.8, 2.8, 9.2],
    target: [2.4, 2.0, 0],
    setup({ scene }) {
      addStudioLighting(scene);
      scene.add(createWorkspaceEnvironment({ showAnnulus: false, showBaseVector: true }));

      arm = createRoboticArm({ tx: PARAMS_REAIS.tx, ty: PARAMS_REAIS.ty, ghost: true });
      arm.setPose(45, 30, 0);
      arm.setTriadsVisible({ t1: true, t2: false, tE: false });
      scene.add(arm.root);

      // Referencial móvel {2} + vetor [L2, 0, 1]^T animado por M_total / M_total^-1
      movingFrame2 = new THREE.Group();
      movingFrame2.add(createRGBTriad(0.85, 0.024));
      const linkBeam = new THREE.Mesh(
        new THREE.BoxGeometry(2.0, 0.13, 0.11),
        new THREE.MeshStandardMaterial({
          color: 0xa855f7,
          emissive: 0x581c87,
          emissiveIntensity: 0.35,
          roughness: 0.3,
          metalness: 0.5,
        })
      );
      linkBeam.position.set(1.0, 0, 0.06);
      movingFrame2.add(linkBeam);

      probePoint = new THREE.Mesh(
        new THREE.SphereGeometry(0.16, 18, 18),
        new THREE.MeshBasicMaterial({ color: 0x34d399 })
      );
      probePoint.position.set(2.0, 0, 0.14);
      movingFrame2.add(probePoint);
      scene.add(movingFrame2);

      // Trajetória tracejada do ponto entre [2, 0] local e (4.6390, 5.0532) global
      const pts = [];
      for (let i = 0; i <= 40; i++) {
        const s = i / 40;
        const ox = j2x * s;
        const oy = j2y * s;
        const ang = degToRad(75 * s);
        pts.push(new THREE.Vector3(ox + 2.0 * Math.cos(ang), oy + 2.0 * Math.sin(ang), 0.08));
      }
      trailLine = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineDashedMaterial({ color: 0x34d399, dashSize: 0.22, gapSize: 0.12 })
      );
      trailLine.computeLineDistances();
      scene.add(trailLine);

      return {
        onUpdate(dt) {
          u += (dir - u) * Math.min(1, dt * 3.2);
          const ox = j2x * u;
          const oy = j2y * u;
          const angDeg = 75 * u;
          const ang = degToRad(angDeg);
          movingFrame2.position.set(ox, oy, 0.06);
          movingFrame2.rotation.z = ang;

          const px = ox + 2.0 * Math.cos(ang);
          const py = oy + 2.0 * Math.sin(ang);

          if (pointEl) {
            if (u > 0.96) {
              pointEl.textContent = `p_global = [${pGlobal[0].toFixed(4)}, ${pGlobal[1].toFixed(4)}, 1]ᵀ`;
            } else if (u < 0.04) {
              pointEl.textContent = `M⁻¹·p_global = [${pBack[0].toFixed(4)}, ${pBack[1].toFixed(4)}, 1]ᵀ (Local {2})`;
            } else {
              pointEl.textContent = `Transformando: [${px.toFixed(3)}, ${py.toFixed(3)}, 1]ᵀ`;
            }
          }
        },
      };
    },
  });
}
