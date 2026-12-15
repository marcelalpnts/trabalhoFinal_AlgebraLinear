/**
 * Motor matemático de Cinemática Direta, Inversa e Matrizes Homogêneas em SE(2) / SE(3).
 * Espelha fielmente os parâmetros e equações de `braco_robotico_2d.py`.
 */

const SE2_TOLERANCE = 1e-9;
const IK_REACH_TOLERANCE = 1e-9;
const IK_POSITION_TOLERANCE = 1e-9;
const ANGLE_BOUNDARY_TOLERANCE = 1e-9;

export const PARAMS_REAIS = Object.freeze({
  L1: 3.0,
  L2: 2.0,
  tx: 2.0,
  ty: 1.0,
  theta1Init: 45.0,
  theta2Init: 30.0,
  rMin: 1.0, // |L1 - L2|
  rMax: 5.0, // L1 + L2
});

export function degToRad(deg) {
  return (deg * Math.PI) / 180.0;
}

export function radToDeg(rad) {
  return (rad * 180.0) / Math.PI;
}

export function normalizeDeg(deg) {
  let norm = ((((deg + 180.0) % 360.0) + 360.0) % 360.0) - 180.0;
  if (Math.abs(norm + 180.0) < ANGLE_BOUNDARY_TOLERANCE && deg > 0) norm = 180.0;
  return Math.max(-180.0, Math.min(180.0, norm));
}

export function mat3Identity() {
  return [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
}

export function mat3Rotation(thetaDeg) {
  const th = degToRad(thetaDeg);
  const c = Math.cos(th);
  const s = Math.sin(th);
  return [
    [c, -s, 0],
    [s, c, 0],
    [0, 0, 1],
  ];
}

export function mat3Translation(tx, ty) {
  return [
    [1, 0, tx],
    [0, 1, ty],
    [0, 0, 1],
  ];
}

export function mat3Rigid(thetaDeg, tx, ty) {
  const th = degToRad(thetaDeg);
  const c = Math.cos(th);
  const s = Math.sin(th);
  return [
    [c, -s, tx],
    [s, c, ty],
    [0, 0, 1],
  ];
}

export function mat3Mul(A, B) {
  const C = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    }
  }
  return C;
}

export function mat3VecMul(M, v) {
  return [
    M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
    M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
    M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
  ];
}

/**
 * Inversa analítica exata em SE(2): M^-1 = [ R^T, -R^T t ; 0, 1 ].
 */
export function mat3InverseSE2(M) {
  const tolerance = SE2_TOLERANCE;
  if (!Array.isArray(M) || M.length !== 3 || M.some((row) => !Array.isArray(row) || row.length !== 3)) {
    throw new RangeError('Esperada matriz 3x3 em SE(2).');
  }
  if (M.some((row) => row.some((value) => !Number.isFinite(value)))) {
    throw new RangeError('A matriz em SE(2) deve conter apenas valores finitos.');
  }
  if (Math.abs(M[2][0]) > tolerance || Math.abs(M[2][1]) > tolerance || Math.abs(M[2][2] - 1) > tolerance) {
    throw new RangeError('A última linha de uma matriz em SE(2) deve ser [0, 0, 1].');
  }
  const [[a, b], [c, d]] = M;
  const orthoResiduals = [
    a * a + c * c - 1,
    a * b + c * d,
    b * a + d * c,
    b * b + d * d - 1,
  ];
  if (orthoResiduals.some((residual) => Math.abs(residual) > tolerance)) {
    throw new RangeError('O bloco linear 2x2 não é ortogonal; matriz fora de SE(2).');
  }
  if (Math.abs(mat3Det2x2(M) - 1) > tolerance) {
    throw new RangeError('O determinante do bloco de rotação em SE(2) deve ser +1.');
  }

  const r00 = M[0][0], r01 = M[0][1];
  const r10 = M[1][0], r11 = M[1][1];
  const tx = M[0][2], ty = M[1][2];
  // R^T
  const rt00 = r00, rt01 = r10;
  const rt10 = r01, rt11 = r11;
  // -R^T * t
  const itx = -(rt00 * tx + rt01 * ty);
  const ity = -(rt10 * tx + rt11 * ty);
  return [
    [rt00, rt01, itx],
    [rt10, rt11, ity],
    [0, 0, 1],
  ];
}

export function mat3Det2x2(M) {
  return M[0][0] * M[1][1] - M[0][1] * M[1][0];
}

export function mat3OrthoError(M) {
  const a = M[0][0], b = M[0][1];
  const c = M[1][0], d = M[1][1];
  // Q^T Q - I
  const e00 = a * a + c * c - 1.0;
  const e01 = a * b + c * d;
  const e10 = b * a + d * c;
  const e11 = b * b + d * d - 1.0;
  return Math.sqrt(e00 * e00 + e01 * e01 + e10 * e10 + e11 * e11);
}

/** Jacobiana da posição do efetuador. Ângulos são recebidos em graus. */
export function calculateJacobian(theta1Deg, theta2Deg, params = PARAMS_REAIS) {
  const { L1, L2 } = params;
  if (![theta1Deg, theta2Deg, L1, L2].every(Number.isFinite)) {
    throw new RangeError('Ângulos e comprimentos devem conter valores finitos.');
  }
  if (L1 <= 0 || L2 <= 0) throw new RangeError('Os comprimentos dos segmentos devem ser positivos.');

  const theta1 = degToRad(theta1Deg);
  const theta12 = degToRad(theta1Deg + theta2Deg);
  const sin1 = Math.sin(theta1);
  const cos1 = Math.cos(theta1);
  const sin12 = Math.sin(theta12);
  const cos12 = Math.cos(theta12);
  return [
    [-L1 * sin1 - L2 * sin12, -L2 * sin12],
    [L1 * cos1 + L2 * cos12, L2 * cos12],
  ];
}

function ikPositionTolerance(targetReachable, L1, L2, tx, ty) {
  const scale = Math.max(1, L1 + L2, Math.abs(tx), Math.abs(ty), ...targetReachable.map(Math.abs));
  return IK_POSITION_TOLERANCE * scale;
}

function ikPositionCheck(theta1, theta2, targetReachable, targetOriginal, inReach, params) {
  const fk = forwardKinematics(theta1, theta2, 0, params);
  const positionError = Math.hypot(
    fk.end2D[0] - targetReachable[0],
    fk.end2D[1] - targetReachable[1]
  );
  const projectionDistance = Math.hypot(
    targetOriginal[0] - targetReachable[0],
    targetOriginal[1] - targetReachable[1]
  );
  const positionTolerance = ikPositionTolerance(
    targetReachable, params.L1, params.L2, params.tx, params.ty
  );
  const solutionValid = Number.isFinite(positionError) && positionError <= positionTolerance;
  return {
    positionError,
    projectionDistance,
    positionTolerance,
    solutionValid,
    targetReached: inReach && solutionValid && projectionDistance <= positionTolerance,
  };
}

export function mat3NormDiff(A, B) {
  let s = 0;
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const diff = A[i][j] - B[i][j];
      s += diff * diff;
    }
  }
  return Math.sqrt(s);
}

/**
 * Cinemática Direta planar em SE(2) (e extensão 3D opcional por giro theta0 em torno do eixo Y na base).
 */
export function forwardKinematics(theta1Deg, theta2Deg, theta0Deg = 0.0, params = PARAMS_REAIS) {
  const { L1, L2, tx, ty } = params;
  const M1 = mat3Rigid(theta1Deg, tx, ty);
  const M2 = mat3Rigid(theta2Deg, L1, 0);
  const Mtotal = mat3Mul(M1, M2);
  const Minverted = mat3Mul(M2, M1);

  const pBase2D = [tx, ty];
  const pJ2 = mat3VecMul(M1, [L1, 0, 1]);
  const pEnd2D = mat3VecMul(Mtotal, [L2, 0, 1]);
  const pEndInverted2D = mat3VecMul(Minverted, [L2, 0, 1]);

  // Extensão 3D por giro da base (theta0 em torno do eixo vertical Y passando por (tx, ty, 0))
  const th0 = degToRad(theta0Deg);
  const c0 = Math.cos(th0);
  const s0 = Math.sin(th0);
  const rotateYAroundBase = (x, y) => {
    const dx = x - tx;
    return [tx + dx * c0, y, -dx * s0];
  };

  return {
    M1,
    M2,
    Mtotal,
    Minverted,
    base2D: pBase2D,
    joint2_2D: [pJ2[0], pJ2[1]],
    end2D: [pEnd2D[0], pEnd2D[1]],
    endInverted2D: [pEndInverted2D[0], pEndInverted2D[1]],
    base3D: [tx, ty, 0],
    joint2_3D: rotateYAroundBase(pJ2[0], pJ2[1]),
    end3D: rotateYAroundBase(pEnd2D[0], pEnd2D[1]),
    length1: Math.hypot(pJ2[0] - tx, pJ2[1] - ty),
    length2: Math.hypot(pEnd2D[0] - pJ2[0], pEnd2D[1] - pJ2[1]),
    detM1: mat3Det2x2(M1),
    detMtotal: mat3Det2x2(Mtotal),
    orthoErr1: mat3OrthoError(M1),
    orthoErr2: mat3OrthoError(Mtotal),
  };
}

/**
 * Cinemática Inversa analítica pela Lei dos Cossenos.
 * branch: 'up' (cotovelo para cima, theta2 <= 0) ou 'down' (cotovelo para baixo, theta2 >= 0).
 */
export function inverseKinematics(targetX, targetY, branch = 'down', params = PARAMS_REAIS) {
  const { L1, L2, tx, ty } = params;
  if (![targetX, targetY, L1, L2, tx, ty].every(Number.isFinite)) {
    throw new RangeError('Alvo, base e comprimentos devem conter valores finitos.');
  }
  if (L1 <= 0 || L2 <= 0) throw new RangeError('Os comprimentos dos segmentos devem ser positivos.');
  if (branch !== 'up' && branch !== 'down') throw new RangeError("O ramo deve ser 'up' ou 'down'.");

  const dx = targetX - tx;
  const dy = targetY - ty;
  const distOrig = Math.hypot(dx, dy);
  const rMax = L1 + L2;
  const rMin = Math.abs(L1 - L2);
  const inReach = distOrig >= rMin - IK_REACH_TOLERANCE && distOrig <= rMax + IK_REACH_TOLERANCE;

  // No centro, a direção do alvo é indeterminada. Escolhemos +x; se L1=L2,
  // há infinitas configurações e esta convenção produz (theta1, theta2)=(0°,180°).
  const phi = distOrig === 0 ? 0.0 : Math.atan2(dy, dx);
  const d = Math.max(rMin, Math.min(rMax, distOrig));
  const clampedTarget = [tx + d * Math.cos(phi), ty + d * Math.sin(phi)];
  if (!clampedTarget.every(Number.isFinite)) {
    throw new RangeError('A projeção do alvo não é representável como número finito.');
  }

  if (d === 0) {
    const positionCheck = ikPositionCheck(
      0, 180, clampedTarget, [targetX, targetY], inReach, params
    );
    return {
      theta1: 0,
      theta2: 180,
      solUp: { theta1: 0, theta2: -180 },
      solDown: { theta1: 0, theta2: 180 },
      targetOriginal: [targetX, targetY],
      targetReachable: clampedTarget,
      inReach,
      distOrig,
      d,
      jacobianDet: 0,
      nearSingularity: true,
      singularExact: true,
      ...positionCheck,
    };
  }

  const cosT2 = Math.max(-1.0, Math.min(1.0, (d * d - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)));
  const sinT2Abs = Math.sqrt(Math.max(0, (rMax * rMax - d * d) * (d * d - rMin * rMin))) / (2 * L1 * L2);
  const t2Abs = Math.atan2(sinT2Abs, cosT2);
  const theta1OffsetDown = Math.atan2(L2 * sinT2Abs, L1 + L2 * cosT2);
  const theta1OffsetUp = Math.atan2(-L2 * sinT2Abs, L1 + L2 * cosT2);

  const solCotoveloCima = {
    theta1: normalizeDeg(radToDeg(phi - theta1OffsetUp)),
    theta2: normalizeDeg(radToDeg(-t2Abs)),
  };
  const solCotoveloBaixo = {
    theta1: normalizeDeg(radToDeg(phi - theta1OffsetDown)),
    theta2: normalizeDeg(radToDeg(t2Abs)),
  };
  const chosen = branch === 'up' ? solCotoveloCima : solCotoveloBaixo;
  const jacobianDet = L1 * L2 * Math.sin(degToRad(chosen.theta2));
  const nearSingularity = Math.abs(Math.sin(degToRad(chosen.theta2))) < 0.06;
  const positionCheck = ikPositionCheck(
    chosen.theta1, chosen.theta2, clampedTarget, [targetX, targetY], inReach, params
  );

  return {
    theta1: chosen.theta1,
    theta2: chosen.theta2,
    solUp: solCotoveloCima,
    solDown: solCotoveloBaixo,
    targetOriginal: [targetX, targetY],
    targetReachable: clampedTarget,
    inReach,
    distOrig,
    d,
    jacobianDet,
    nearSingularity,
    singularExact: Math.abs(jacobianDet) <= 1e-9,
    ...positionCheck,
  };
}
