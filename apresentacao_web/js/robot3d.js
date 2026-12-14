import * as THREE from 'three';
import { degToRad, PARAMS_REAIS } from './kinematics.js';

export const WORKSPACE_LAYER = 1;

/**
 * Cria um triedro RGB (X vermelho, Y verde, Z azul) para representar referenciais locais.
 */
export function createRGBTriad(scale = 0.85, thickness = 0.026) {
  const group = new THREE.Group();
  const makeAxis = (color, rotAxis, rotAngle) => {
    const axisGroup = new THREE.Group();
    const mat = new THREE.MeshStandardMaterial({
      color,
      emissive: color,
      emissiveIntensity: 0.35,
      roughness: 0.35,
      metalness: 0.2,
    });
    const shaftLen = scale * 0.8;
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(thickness, thickness, shaftLen, 12),
      mat
    );
    shaft.position.y = shaftLen * 0.5;
    const tip = new THREE.Mesh(
      new THREE.ConeGeometry(thickness * 2.4, scale * 0.24, 14),
      mat
    );
    tip.position.y = shaftLen + scale * 0.11;
    axisGroup.add(shaft, tip);
    if (rotAxis === 'z') axisGroup.rotation.z = rotAngle;
    if (rotAxis === 'x') axisGroup.rotation.x = rotAngle;
    return axisGroup;
  };

  // Eixo X (+X) -> rodar cilindro Y de -90 deg em Z
  group.add(makeAxis(0xef4444, 'z', -Math.PI / 2));
  // Eixo Y (+Y)
  group.add(makeAxis(0x22c55e, null, 0));
  // Eixo Z (+Z) -> rodar cilindro Y de +90 deg em X
  group.add(makeAxis(0x38bdf8, 'x', Math.PI / 2));

  const core = new THREE.Mesh(
    new THREE.SphereGeometry(thickness * 1.9, 14, 14),
    new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.3, metalness: 0.5 })
  );
  group.add(core);
  return group;
}

/**
 * Iluminação padrão de estúdio acadêmico-tecnológico.
 */
export function addStudioLighting(scene) {
  const hemi = new THREE.HemisphereLight(0xdbeafe, 0x0f172a, 0.85);
  hemi.layers.enable(WORKSPACE_LAYER);
  scene.add(hemi);

  const key = new THREE.DirectionalLight(0xffffff, 1.35);
  key.position.set(6, 9, 10);
  key.layers.enable(WORKSPACE_LAYER);
  scene.add(key);

  const rim = new THREE.DirectionalLight(0x38bdf8, 0.65);
  rim.position.set(-7, -3, 6);
  rim.layers.enable(WORKSPACE_LAYER);
  scene.add(rim);

  const fill = new THREE.PointLight(0xc084fc, 0.45, 25);
  fill.position.set(4, 2, -5);
  fill.layers.enable(WORKSPACE_LAYER);
  scene.add(fill);
}

/**
 * Cria plano cartesiano XY, grade, vetor de translação até a base e anel opcional do espaço de trabalho.
 */
export function createWorkspaceEnvironment(options = {}) {
  const {
    tx = PARAMS_REAIS.tx,
    ty = PARAMS_REAIS.ty,
    rMin = PARAMS_REAIS.rMin,
    rMax = PARAMS_REAIS.rMax,
    showAnnulus = false,
    showBaseVector = true,
    showFloor = true,
  } = options;

  const env = new THREE.Group();

  // Grade cartesiana no plano XY (z = -0.08 para evitar z-fighting com o braço em z = 0)
  const grid = new THREE.GridHelper(18, 18, 0x334155, 0x1e293b);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(2, 1, -0.09);
  env.add(grid);

  // Backplate sutil atrás da grade
  const backMat = new THREE.MeshBasicMaterial({
    color: 0x090f20,
    transparent: true,
    opacity: 0.55,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  const backPlane = new THREE.Mesh(new THREE.PlaneGeometry(18, 18), backMat);
  backPlane.position.set(2, 1, -0.11);
  env.add(backPlane);

  // Eixos globais X e Y passando pela origem (0, 0, 0)
  const xLineMat = new THREE.LineBasicMaterial({
    color: 0xef4444,
    transparent: true,
    opacity: 0.65,
    depthWrite: false,
  });
  const yLineMat = new THREE.LineBasicMaterial({
    color: 0x22c55e,
    transparent: true,
    opacity: 0.65,
    depthWrite: false,
  });
  env.add(
    new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-7, 0, -0.06),
        new THREE.Vector3(11, 0, -0.06),
      ]),
      xLineMat
    )
  );
  env.add(
    new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, -6, -0.06),
        new THREE.Vector3(0, 9, -0.06),
      ]),
      yLineMat
    )
  );

  // Triedro global {0} na origem (0,0,0)
  const originTriad = createRGBTriad(0.75, 0.022);
  originTriad.position.set(0, 0, 0);
  env.add(originTriad);

  // Vetor de translação t = (tx, ty) da origem até a base
  if (showBaseVector && (Math.abs(tx) > 1e-6 || Math.abs(ty) > 1e-6)) {
    const dir = new THREE.Vector3(tx, ty, 0);
    const len = dir.length();
    const arrow = new THREE.ArrowHelper(
      dir.clone().normalize(),
      new THREE.Vector3(0, 0, -0.02),
      len,
      0x34d399,
      0.28,
      0.16
    );
    env.add(arrow);
  }

  // Plataforma sutil na base inferior
  if (showFloor) {
    const floorGrid = new THREE.GridHelper(16, 16, 0x1e293b, 0x0f172a);
    floorGrid.position.set(2, -4.5, 0);
    env.add(floorGrid);
  }

  // Anel do Espaço de Trabalho (R_min <= d <= R_max)
  if (showAnnulus) {
    const ringGeo = new THREE.RingGeometry(rMin, rMax, 96);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.14,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const ringMesh = new THREE.Mesh(ringGeo, ringMat);
    ringMesh.position.set(tx, ty, -0.05);
    env.add(ringMesh);

    const makeCircle = (radius, color, dashed = false) => {
      const pts = [];
      const segs = 128;
      for (let i = 0; i <= segs; i++) {
        const a = (i / segs) * Math.PI * 2;
        pts.push(new THREE.Vector3(tx + radius * Math.cos(a), ty + radius * Math.sin(a), -0.03));
      }
      const geo = new THREE.BufferGeometry().setFromPoints(pts);
      const mat = dashed
        ? new THREE.LineDashedMaterial({
            color,
            dashSize: 0.25,
            gapSize: 0.14,
            transparent: true,
            opacity: 0.85,
            depthWrite: false,
          })
        : new THREE.LineBasicMaterial({
            color,
            transparent: true,
            opacity: 0.85,
            depthWrite: false,
          });
      const line = new THREE.Line(geo, mat);
      if (dashed) line.computeLineDistances();
      return line;
    };

    env.add(makeCircle(rMax, 0x38bdf8, true));
    if (rMin > 0) env.add(makeCircle(rMin, 0xf97316, true));
  }

  // O ambiente é uma referência de fundo e não deve cortar o braço no buffer de profundidade.
  env.traverse((object) => object.layers.set(WORKSPACE_LAYER));

  return env;
}

/**
 * Constrói um braço robótico 3D articulado hierárquico fiel à cadeia M_1 * M_2.
 */
export function createRoboticArm(options = {}) {
  const {
    L1 = PARAMS_REAIS.L1,
    L2 = PARAMS_REAIS.L2,
    tx = PARAMS_REAIS.tx,
    ty = PARAMS_REAIS.ty,
    ghost = false,
  } = options;

  const root = new THREE.Group();
  root.position.set(tx, ty, 0);

  // Materiais
  const matDarkMetal = new THREE.MeshStandardMaterial({
    color: ghost ? 0x475569 : 0x1e293b,
    roughness: 0.38,
    metalness: 0.72,
    transparent: ghost,
    opacity: ghost ? 0.35 : 1.0,
  });

  const matCoral = new THREE.MeshStandardMaterial({
    color: ghost ? 0xf87171 : 0xe11d48,
    emissive: ghost ? 0x000000 : 0x7f1d1d,
    emissiveIntensity: 0.22,
    roughness: 0.32,
    metalness: 0.45,
    transparent: ghost,
    opacity: ghost ? 0.28 : 1.0,
  });

  const matViolet = new THREE.MeshStandardMaterial({
    color: ghost ? 0xc084fc : 0x9333ea,
    emissive: ghost ? 0x000000 : 0x4c1d95,
    emissiveIntensity: 0.25,
    roughness: 0.32,
    metalness: 0.45,
    transparent: ghost,
    opacity: ghost ? 0.28 : 1.0,
  });

  const matAccentCyan = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x0284c7,
    emissiveIntensity: ghost ? 0.1 : 0.65,
    roughness: 0.25,
    metalness: 0.3,
    transparent: ghost,
    opacity: ghost ? 0.35 : 1.0,
  });

  // Waist group (giro 3D opcional em Y: theta0)
  const waistGroup = new THREE.Group();
  root.add(waistGroup);

  // Pedestal cilíndrico na base (eixo Y)
  const basePedestal = new THREE.Mesh(
    new THREE.CylinderGeometry(0.32, 0.40, 0.32, 24),
    matDarkMetal
  );
  basePedestal.position.y = -0.22;
  waistGroup.add(basePedestal);

  const baseRing = new THREE.Mesh(
    new THREE.TorusGeometry(0.35, 0.032, 12, 32),
    new THREE.MeshStandardMaterial({
      color: 0x38bdf8,
      emissive: 0x38bdf8,
      emissiveIntensity: 0.45,
      transparent: ghost,
      opacity: ghost ? 0.3 : 1.0,
    })
  );
  baseRing.rotation.x = Math.PI / 2;
  baseRing.position.y = -0.07;
  waistGroup.add(baseRing);

  // Junta 1 (Ombro) cilindro no eixo Z
  const shoulderHousing = new THREE.Mesh(
    new THREE.CylinderGeometry(0.24, 0.24, 0.42, 24),
    matDarkMetal
  );
  shoulderHousing.rotation.x = Math.PI / 2;
  waistGroup.add(shoulderHousing);

  const shoulderCap = new THREE.Mesh(
    new THREE.CylinderGeometry(0.15, 0.15, 0.46, 20),
    matCoral
  );
  shoulderCap.rotation.x = Math.PI / 2;
  waistGroup.add(shoulderCap);

  // Anéis de destaque DoF (ocultos por padrão, ativáveis no Slide 2)
  const makeHighlightRing = (r, color) => {
    const m = new THREE.Mesh(
      new THREE.TorusGeometry(r, 0.045, 14, 40),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.9 })
    );
    m.visible = false;
    return m;
  };
  const hlBase = makeHighlightRing(0.46, 0x38bdf8);
  hlBase.rotation.x = Math.PI / 2;
  hlBase.position.y = -0.06;
  waistGroup.add(hlBase);

  const hlShoulder = makeHighlightRing(0.38, 0xf87171);
  waistGroup.add(hlShoulder);

  // Link 1 Group (roda por theta1 em torno de Z)
  const link1Group = new THREE.Group();
  waistGroup.add(link1Group);

  // Triedro {1} na Junta 1 (acompanha a rotação theta1 de M1)
  const triad1 = createRGBTriad(0.72, 0.02);
  triad1.position.z = 0.25;
  link1Group.add(triad1);

  // Vigas gêmeas do Elo 1 ao longo de +X (0 até L1)
  for (const zOff of [-0.11, 0.11]) {
    const beam1 = new THREE.Mesh(new THREE.BoxGeometry(L1, 0.14, 0.07), matCoral);
    beam1.position.set(L1 * 0.5, 0, zOff);
    link1Group.add(beam1);
  }
  // Travessas metálicas no Elo 1
  for (const frac of [0.25, 0.5, 0.75]) {
    const brace = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.18, 0.26), matDarkMetal);
    brace.position.set(L1 * frac, 0, 0);
    link1Group.add(brace);
  }

  // Junta 2 (Cotovelo) em (L1, 0, 0) no referencial do Elo 1
  const elbowGroup = new THREE.Group();
  elbowGroup.position.set(L1, 0, 0);
  link1Group.add(elbowGroup);

  const elbowHousing = new THREE.Mesh(
    new THREE.CylinderGeometry(0.20, 0.20, 0.38, 24),
    matDarkMetal
  );
  elbowHousing.rotation.x = Math.PI / 2;
  elbowGroup.add(elbowHousing);

  const elbowCap = new THREE.Mesh(
    new THREE.CylinderGeometry(0.12, 0.12, 0.42, 20),
    matViolet
  );
  elbowCap.rotation.x = Math.PI / 2;
  elbowGroup.add(elbowCap);

  const hlElbow = makeHighlightRing(0.34, 0xc084fc);
  elbowGroup.add(hlElbow);

  // Link 2 Group (roda por theta2 em torno de Z)
  const link2Group = new THREE.Group();
  elbowGroup.add(link2Group);

  // Triedro {2} na Junta 2 (acompanha a rotação acumulada theta1 + theta2 de M1·M2)
  const triad2 = createRGBTriad(0.68, 0.019);
  triad2.position.z = 0.23;
  link2Group.add(triad2);

  for (const zOff of [-0.085, 0.085]) {
    const beam2 = new THREE.Mesh(new THREE.BoxGeometry(L2, 0.11, 0.055), matViolet);
    beam2.position.set(L2 * 0.5, 0, zOff);
    link2Group.add(beam2);
  }
  for (const frac of [0.35, 0.7]) {
    const brace2 = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.14, 0.20), matDarkMetal);
    brace2.position.set(L2 * frac, 0, 0);
    link2Group.add(brace2);
  }

  // Efetuador / Garra na ponta (L2, 0, 0)
  const effectorGroup = new THREE.Group();
  effectorGroup.position.set(L2, 0, 0);
  link2Group.add(effectorGroup);

  const wrist = new THREE.Mesh(
    new THREE.CylinderGeometry(0.11, 0.13, 0.14, 18),
    matDarkMetal
  );
  wrist.rotation.z = Math.PI / 2;
  wrist.position.x = -0.05;
  effectorGroup.add(wrist);

  // Garras paralelas apontando para +X (ponta exata em x = 0 no referencial {E})
  for (const yOff of [-0.09, 0.09]) {
    const jaw = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.04, 0.09), matDarkMetal);
    jaw.position.set(-0.08, yOff, 0);
    effectorGroup.add(jaw);
  }

  const tipLed = new THREE.Mesh(new THREE.OctahedronGeometry(0.11, 0), matAccentCyan);
  effectorGroup.add(tipLed);

  const triadE = createRGBTriad(0.55, 0.016);
  effectorGroup.add(triadE);

  function setPose(theta1Deg, theta2Deg, theta0Deg = 0) {
    waistGroup.rotation.y = degToRad(theta0Deg);
    link1Group.rotation.z = degToRad(theta1Deg);
    link2Group.rotation.z = degToRad(theta2Deg);
  }

  function setTriadsVisible({ t1 = true, t2 = true, tE = false } = {}) {
    triad1.visible = t1;
    triad2.visible = t2;
    triadE.visible = tE;
  }

  function setHighlight({ base = false, shoulder = false, elbow = false } = {}) {
    hlBase.visible = base;
    hlShoulder.visible = shoulder;
    hlElbow.visible = elbow;
  }

  return {
    root,
    waistGroup,
    link1Group,
    elbowGroup,
    link2Group,
    effectorGroup,
    triad1,
    triad2,
    triadE,
    hlBase,
    hlShoulder,
    hlElbow,
    setPose,
    setTriadsVisible,
    setHighlight,
  };
}
