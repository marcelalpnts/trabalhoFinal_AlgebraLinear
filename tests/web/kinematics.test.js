import {
  PARAMS_REAIS,
  calculateJacobian,
  forwardKinematics,
  inverseKinematics,
  mat3Det2x2,
  mat3Identity,
  mat3InverseSE2,
  mat3Mul,
  mat3NormDiff,
  mat3Rigid,
  mat3VecMul,
  normalizeDeg,
} from '../../apresentacao_web/js/kinematics.js';

const passed = [];
function test(name, callback) {
  callback();
  passed.push(name);
}
function close(actual, expected, tolerance = 1e-9) {
  if (Math.abs(actual - expected) > tolerance) {
    throw new Error(`Esperado ${expected}, recebido ${actual}`);
  }
}
function throws(callback) {
  let didThrow = false;
  try { callback(); } catch { didThrow = true; }
  if (!didThrow) throw new Error('Era esperada uma exceção.');
}

try {
  test('normalização perto de ±180 graus', () => {
    close(normalizeDeg(180), 180);
    close(normalizeDeg(-180), -180);
    close(normalizeDeg(180.00001), -179.99999);
    close(normalizeDeg(-180.00001), 179.99999);
  });

  test('cinemática direta e elos rígidos', () => {
    const fk = forwardKinematics(45, 30, 0);
    close(fk.end2D[0], 4.638958433764684);
    close(fk.end2D[1], 5.05317199613778);
    close(fk.length1, PARAMS_REAIS.L1);
    close(fk.length2, PARAMS_REAIS.L2);
    close(fk.detMtotal, 1);
  });

  test('Jacobiana analítica e determinante com sinal', () => {
    for (const [theta2, expected] of [[0, 0], [30, 3], [90, 6], [-90, -6], [180, 0]]) {
      const J = calculateJacobian(45, theta2, { L1: 3, L2: 2 });
      const determinant = J[0][0] * J[1][1] - J[0][1] * J[1][0];
      close(determinant, expected, 1e-12);
      close(determinant, 6 * Math.sin(theta2 * Math.PI / 180), 1e-12);
    }
  });

  test('Jacobiana confere com diferenças finitas', () => {
    const theta1 = 45;
    const theta2 = 30;
    const h = 1e-6;
    const pose = (t1, t2) => forwardKinematics(t1 * 180 / Math.PI, t2 * 180 / Math.PI).end2D;
    const t1 = theta1 * Math.PI / 180;
    const t2 = theta2 * Math.PI / 180;
    const plus1 = pose(t1 + h, t2), minus1 = pose(t1 - h, t2);
    const plus2 = pose(t1, t2 + h), minus2 = pose(t1, t2 - h);
    const J = calculateJacobian(theta1, theta2);
    for (let row = 0; row < 2; row++) {
      close((plus1[row] - minus1[row]) / (2 * h), J[row][0], 1e-8);
      close((plus2[row] - minus2[row]) / (2 * h), J[row][1], 1e-8);
    }
    throws(() => calculateJacobian(NaN, 0));
    throws(() => calculateJacobian(0, 0, { L1: 0, L2: 2 }));
  });

  test('transformações homogêneas e inversa analítica', () => {
    const M = mat3Rigid(37, 2, -3);
    const inv = mat3InverseSE2(M);
    const identity = mat3Mul(M, inv);
    close(mat3NormDiff(identity, mat3Identity()), 0);
    close(mat3Det2x2(M), 1);
    const point = mat3VecMul(M, [1, 4, 1]);
    const direction = mat3VecMul(M, [1, 4, 0]);
    close(point[2], 1);
    close(direction[2], 0);
    close(Math.hypot(direction[0], direction[1]), Math.hypot(1, 4));
  });

  test('rejeita reflexão e entradas não finitas em SE(2)', () => {
    throws(() => mat3InverseSE2([[-1, 0, 0], [0, 1, 0], [0, 0, 1]]));
    throws(() => mat3InverseSE2([[1, 0, NaN], [0, 1, 0], [0, 0, 1]]));
    throws(() => mat3InverseSE2([[1, 0], [0, 1]]));
  });

  test('IK com dois ramos e ida e volta', () => {
    for (const branch of ['up', 'down']) {
      const ik = inverseKinematics(5.2357, 0.8977, branch);
      const fk = forwardKinematics(ik.theta1, ik.theta2);
      close(fk.end2D[0], ik.targetReachable[0]);
      close(fk.end2D[1], ik.targetReachable[1]);
      if (!ik.solutionValid || !ik.targetReached) throw new Error('IK não validou o resíduo de posição.');
      close(ik.positionError, Math.hypot(
        fk.end2D[0] - ik.targetReachable[0], fk.end2D[1] - ik.targetReachable[1]
      ));
      if (branch === 'up' && ik.theta2 >= 0) throw new Error('Ramo up deve ter theta2 negativo.');
      if (branch === 'down' && ik.theta2 <= 0) throw new Error('Ramo down deve ter theta2 positivo.');
    }
  });

  test('singularidades interna e externa', () => {
    const outer = inverseKinematics(7, 1);
    const inner = inverseKinematics(3, 1);
    close(outer.theta2, 0);
    close(inner.theta2, 180);
    if (!outer.singularExact || !inner.singularExact) throw new Error('Fronteira não marcada como singular.');
  });

  test('projeção no ponto mais próximo do espaço de trabalho', () => {
    const outer = inverseKinematics(8, 1);
    const inner = inverseKinematics(2.5, 1);
    close(outer.targetReachable[0], 7);
    close(outer.targetReachable[1], 1);
    close(inner.targetReachable[0], 3);
    close(inner.targetReachable[1], 1);
    if (outer.inReach || inner.inReach) throw new Error('Alvo fora do alcance foi marcado como alcançável.');
    if (outer.targetReached || inner.targetReached) throw new Error('Projeção foi confundida com alcance do alvo original.');
    close(outer.projectionDistance, 1);
  });

  test('alvo muito próximo da base mantém direção na projeção', () => {
    const ik = inverseKinematics(2, 1 - 5e-10);
    close(ik.targetReachable[0], 2);
    close(ik.targetReachable[1], 0);
  });

  test('elos iguais no centro e em alvo próximo', () => {
    const params = { L1: 2, L2: 2, tx: 2, ty: 1 };
    const center = inverseKinematics(2, 1, 'down', params);
    close(center.theta1, 0);
    close(center.theta2, 180);
    const near = inverseKinematics(2 - 5e-10, 1, 'down', params);
    if (Math.abs(near.theta1) < 80) throw new Error('A direção próxima da base foi descartada.');
    if (![near.theta1, near.theta2].every(Number.isFinite)) throw new Error('IK produziu valor não finito.');
  });

  test('validação de comprimentos, coordenadas e ramo', () => {
    throws(() => inverseKinematics(NaN, 1));
    throws(() => inverseKinematics(1, 1, 'sideways'));
    throws(() => inverseKinematics(1, 1, 'down', { ...PARAMS_REAIS, L1: 0 }));
  });

  document.getElementById('result').textContent = `JS_TESTS_PASSED:${passed.length}\n${passed.join('\n')}`;
} catch (error) {
  document.getElementById('result').textContent = `JS_TESTS_FAILED:${passed.length}\n${passed.join('\n')}\n${error.stack || error}`;
}
