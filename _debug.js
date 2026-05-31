const fs = require('fs');
const code = fs.readFileSync('physicsEngine.js', 'utf-8');
eval(code);
const { PhysicsSolver6DoF, CONSTANTS } = global.WindShipPhysics;

const sol = new PhysicsSolver6DoF();
const s = sol.state;
s.windSpeed = 15;
s.windDir = 90;
s.psi = 0;
s.enginePower = 30;
s.sailAngle = 0;
s.u = 5 * CONSTANTS.KNOTS_TO_MPS;

console.log('Step, psi, sailAngle, u(kn), v, awAngle, alpha, Fx, Fy, K_sail, K_total, phi');
const TOTAL_STEPS = 1800; // 30秒 @ 60fps
for (let i = 0; i < TOTAL_STEPS; i++) {
  const awBefore = sol.computeApparentWind();
  const sfBefore = sol.computeSailForces(awBefore);
  const kSailBefore = sfBefore.K;
  sol.update(1/60, 0, 0);
  const aw = sol.computeApparentWind();
  if (i % 180 === 0) {  // 每3秒打印一次
    console.log(
      i + ', ' +
      s.psi.toFixed(1) + ', ' +
      s.sailAngle.toFixed(1) + ', ' +
      (s.u * CONSTANTS.MPS_TO_KNOTS).toFixed(2) + ', ' +
      s.v.toFixed(3) + ', ' +
      aw.angle.toFixed(1) + ', ' +
      s.sailAlpha.toFixed(1) + ', ' +
      s.sailFx.toFixed(2) + ', ' +
      s.sailFy.toFixed(2) + ', ' +
      kSailBefore.toFixed(1) + ', ' +
      s.K.toFixed(1) + ', ' +
      s.phi.toFixed(2)
    );
  }
}
console.log('\nFinal after 30s:');
console.log('phi=' + s.phi.toFixed(2) + '°, psi=' + s.psi.toFixed(2) + '°, speed=' + (s.u*CONSTANTS.MPS_TO_KNOTS).toFixed(2) + 'kn');
console.log('K_sail=' + s.K.toFixed(1) + ' kN·m, K_restore=' + (-CONSTANTS.HEEL_RESTORE_COEFF * Math.sin(deg2rad(s.phi))).toFixed(1) + ' kN·m');
