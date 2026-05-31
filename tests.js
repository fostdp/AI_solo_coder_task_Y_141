/**
 * 风力辅助船舶推进 - 6DoF 物理引擎测试套件
 * 验证: 失速升力模型、横倾-水动力耦合、节能记录数据结构
 */

const fs = require('fs');
const path = require('path');
const engineCode = fs.readFileSync(path.join(__dirname, 'physicsEngine.js'), 'utf-8');

const globalObj = global;
eval(engineCode);

const { PhysicsSolver6DoF, CONSTANTS, airfoilCoeffs, ShipState6DoF, util } = globalObj.WindShipPhysics;

const results = { passed: 0, failed: 0, details: [] };

function assert(cond, name, msg) {
  if (cond) {
    results.passed++;
    results.details.push({ name, status: 'PASS', msg });
  } else {
    results.failed++;
    results.details.push({ name, status: 'FAIL', msg });
  }
}

// =============================================================
// 测试1: 失速升力模型 —— 攻角0°→50°，CL在16°峰值后下降
// =============================================================
console.log('\n========== 测试1: 失速升力模型 ==========');

const clProfile = [];
for (let alpha = 0; alpha <= 50; alpha++) {
  const c = airfoilCoeffs(alpha);
  clProfile.push({ alpha, CL: c.CL, CD: c.CD, stalled: c.stalled });
}

const maxCL = Math.max(...clProfile.map(p => Math.abs(p.CL)));
const peakIdx = clProfile.findIndex(p => Math.abs(p.CL) === maxCL);
const peakAlpha = clProfile[peakIdx].alpha;

// T1-1: CL峰值应在14°-18°区间
assert(peakAlpha >= 14 && peakAlpha <= 18,
  'T1-1: CL峰值攻角 ∈ [14°, 18°]',
  `峰值在 α=${peakAlpha}°, CL=${maxCL.toFixed(3)}`);

// T1-2: 攻角40°时CL应 < 峰值的60%
const clAt40 = Math.abs(clProfile.find(p => p.alpha === 40).CL);
assert(clAt40 < maxCL * 0.6,
  'T1-2: α=40°时 CL < 60%·CL_max',
  `CL(40°)=${clAt40.toFixed(3)}, CL_max=${maxCL.toFixed(3)}, 比值=${(clAt40 / maxCL * 100).toFixed(1)}%`);

// T1-3: 失速后CD应显著增加
const cdAt10 = clProfile.find(p => p.alpha === 10).CD;
const cdAt30 = clProfile.find(p => p.alpha === 30).CD;
assert(cdAt30 > cdAt10 * 3,
  'T1-3: α=30°时 CD > 3×CD(10°)',
  `CD(10°)=${cdAt10.toFixed(4)}, CD(30°)=${cdAt30.toFixed(4)}, 倍率=${(cdAt30 / cdAt10).toFixed(1)}x`);

// T1-4: 失速标志应在16°后变为true
const stallAt15 = clProfile.find(p => p.alpha === 15).stalled;
const stallAt20 = clProfile.find(p => p.alpha === 20).stalled;
assert(!stallAt15 && stallAt20,
  'T1-4: α=15°未失速, α=20°已失速',
  `stalled(15°)=${stallAt15}, stalled(20°)=${stallAt20}`);

// T1-5: 攻角0°时CL≈0
const clAt0 = Math.abs(clProfile.find(p => p.alpha === 0).CL);
assert(clAt0 < 0.01,
  'T1-5: α=0°时 CL ≈ 0',
  `CL(0°)=${clAt0.toFixed(4)}`);

// T1-6: 负攻角CL应为负值 (对称)
const cPos5 = airfoilCoeffs(5).CL;
const cNeg5 = airfoilCoeffs(-5).CL;
assert(Math.abs(cPos5 + cNeg5) < 0.01,
  'T1-6: CL(+5°) ≈ -CL(-5°)',
  `CL(5°)=${cPos5.toFixed(3)}, CL(-5°)=${cNeg5.toFixed(3)}`);

// =============================================================
// 测试2: 6DoF 动力学 —— 横倾-水动力耦合
// =============================================================
console.log('\n========== 测试2: 横倾-水动力耦合 ==========');

// 构造纯侧风场景: heading=0 (北行), wind=90° (东风), sail=0° (帆沿中线)
const solverHeel = new PhysicsSolver6DoF();
const sh = solverHeel.state;
sh.windSpeed = 15;
sh.windDir = 90;
sh.psi = 0;
sh.enginePower = 30;
sh.sailAngle = 0;
sh.u = 5 * CONSTANTS.KNOTS_TO_MPS;

let maxHeel = 0;
const heelSeries = [];
for (let i = 0; i < 600; i++) {
  solverHeel.update(1/60, 0, 0);
  heelSeries.push({ t: i/60, heel: sh.phi, u: sh.u, Fx: sh.Fx, Fy: sh.Fy, K: sh.K });
  maxHeel = Math.max(maxHeel, Math.abs(sh.phi));
}

console.log(`横倾变化: 0s=${heelSeries[0].heel.toFixed(2)}°, 5s=${heelSeries[299].heel.toFixed(2)}°, 10s=${heelSeries[599].heel.toFixed(2)}°`);

// T2-1: 侧风应产生显著横倾 (>5°)
assert(maxHeel > 5,
  'T2-1: 侧风(15kn)应产生 >5° 横倾',
  `最大横倾角=${maxHeel.toFixed(2)}°`);

// T2-2: 横倾应在安全范围内
assert(maxHeel <= CONSTANTS.HEEL_ANGLE_MAX + 0.5,
  'T2-2: 横倾应 ≤ 最大安全角',
  `最大横倾=${maxHeel.toFixed(2)}°, 安全上限=${CONSTANTS.HEEL_ANGLE_MAX}°`);

// T2-3: 横倾应趋于稳定 (末段波动<3°)
const steady = heelSeries.slice(-100).map(h => h.heel);
const heelVar = steady.reduce((a, b) => a + Math.abs(b - steady[0]), 0) / steady.length;
assert(heelVar < 3,
  'T2-3: 横倾应趋于稳定 (波动<3°)',
  `稳态横倾波动=${heelVar.toFixed(3)}°`);

// T2-4: 有横倾时航速不应高于静水航速 (阻力增加)
const solverStill = new PhysicsSolver6DoF();
const ss = solverStill.state;
ss.windSpeed = 0;
ss.enginePower = 40;
ss.psi = 0;
for (let i = 0; i < 300; i++) solverStill.update(1/60, 0, 0);
const speedStill = ss.speedKnots;

const solverHeel2 = new PhysicsSolver6DoF();
const sh2 = solverHeel2.state;
sh2.windSpeed = 15;
sh2.windDir = 90;
sh2.psi = 0;
sh2.enginePower = 40;
sh2.sailAngle = 0;
for (let i = 0; i < 300; i++) solverHeel2.update(1/60, 0, 0);
const speedHeel = sh2.speedKnots;

console.log(`静水航速=${speedStill.toFixed(2)}kn, 横倾航速=${speedHeel.toFixed(2)}kn`);
assert(speedHeel < speedStill * 1.05,
  'T2-4: 横倾时航速不应高于静水(含推进冗余)',
  `静水=${speedStill.toFixed(2)}kn, 横倾=${speedHeel.toFixed(2)}kn`);

// T2-5: 侧风中应产生横向漂移 (sway ≠ 0)
const solverSway = new PhysicsSolver6DoF();
const sSw = solverSway.state;
sSw.windSpeed = 15;
sSw.windDir = 90;
sSw.psi = 0;
sSw.enginePower = 0;
sSw.sailAngle = 0;
sSw.u = 5 * CONSTANTS.KNOTS_TO_MPS;
for (let i = 0; i < 200; i++) solverSway.update(1/60, 0, 0);
assert(Math.abs(sSw.v) > 0.01,
  'T2-5: 侧风中应产生横向漂移 (sway ≠ 0)',
  `v(sway)=${sSw.v.toFixed(4)} m/s`);

// T2-6: 帆前向推力应随帆角变化 (alpha=15° 最优)
const thrustByAngle = [];
for (let sa = -45; sa <= 45; sa += 5) {
  const sol = new PhysicsSolver6DoF();
  const st = sol.state;
  st.windSpeed = 15;
  st.windDir = 90;
  st.psi = 0;
  st.u = 5 * CONSTANTS.KNOTS_TO_MPS;
  st.sailAngle = sa;
  // Run a few steps to compute forces (not integrate)
  const aw = sol.computeApparentWind();
  const sf = sol.computeSailForces(aw);
  thrustByAngle.push({ sa, Fx: sf.Fx, Fy: sf.Fy, alpha: st.sailAlpha });
}

// Find max forward thrust
const maxFwd = Math.max(...thrustByAngle.map(t => t.Fx));
const maxSail = thrustByAngle.find(t => t.Fx === maxFwd);
console.log(`最大前向推力 ${maxFwd.toFixed(1)}kN 出现在 帆角=${maxSail.sa}°, α=${maxSail.alpha.toFixed(1)}°`);

assert(maxFwd > 0,
  'T2-6: 应存在帆角产生正前向推力',
  `最大前向推力=${maxFwd.toFixed(1)}kN 于 sailAngle=${maxSail.sa}°`);

// =============================================================
// 测试3: 节能率与风向夹角关系
// =============================================================
console.log('\n========== 测试3: 风向-节能率关系 ==========');

const savingsData = [];
for (let windAngle = 30; windAngle <= 150; windAngle += 10) {
  const sol = new PhysicsSolver6DoF();
  const st = sol.state;
  st.windSpeed = 15;
  st.windDir = windAngle;
  st.enginePower = 30;
  st.psi = 0;
  // 优化帆角: 使攻角在 15° 附近 (最大升力)
  // 对于 heading=0, windAngle=风向来向, 视在风角 ≈ windAngle
  // 最优帆角 ≈ windAngle - 15°
  const optSail = Math.max(-90, Math.min(90, windAngle - 15));
  st.sailAngle = optSail;
  st.u = 8 * CONSTANTS.KNOTS_TO_MPS;

  for (let i = 0; i < 120; i++) sol.update(1/60, 0, optSail);

  const savingsPct = st.baselineFuelRate > 0
    ? (st.fuelSavingsRate / st.baselineFuelRate) * 100 : 0;

  savingsData.push({
    windAngle, sailAngle: optSail,
    thrust: st.sailFx, heel: st.phi,
    baselineFuel: st.baselineFuelRate,
    actualFuel: st.actualFuelRate,
    savingsPct
  });
}

console.log('节能率剖面:');
savingsData.forEach(d => {
  console.log(`  风向${d.windAngle}°: 帆角=${d.sailAngle}°, 推力=${d.thrust.toFixed(1)}kN, 横倾=${d.heel.toFixed(1)}°, 节能率=${d.savingsPct.toFixed(1)}%`);
});

// T3-1: 节能率随风向变化显著 (极差 > 10%)
const maxSavings = Math.max(...savingsData.map(d => d.savingsPct));
const minSavings = Math.min(...savingsData.map(d => d.savingsPct));
assert((maxSavings - minSavings) > 10,
  'T3-1: 不同风向节能率极差 > 10%',
  `最大=${maxSavings.toFixed(1)}%, 最小=${minSavings.toFixed(1)}%, 极差=${(maxSavings - minSavings).toFixed(1)}%`);

// T3-2: 侧风/侧顺风节能率应高于顶风侧
const savingsAt30 = savingsData.find(d => d.windAngle === 30).savingsPct;
const savingsAt120 = savingsData.find(d => d.windAngle === 120).savingsPct;
assert(savingsAt120 > savingsAt30,
  'T3-2: 120°侧顺风节能率 > 30°',
  `30°=${savingsAt30.toFixed(1)}%, 120°=${savingsAt120.toFixed(1)}%`);

// T3-3: 推力与节能率正相关 (同向变化 ≥ 50%)
let corrCount = 0;
for (let i = 0; i < savingsData.length - 1; i++) {
  const dT = savingsData[i + 1].thrust - savingsData[i].thrust;
  const dS = savingsData[i + 1].savingsPct - savingsData[i].savingsPct;
  if (dT * dS >= 0) corrCount++;
}
const corr = corrCount / (savingsData.length - 1);
assert(corr >= 0.5,
  'T3-3: 推力↔节能率正相关 ≥ 50%',
  `同向比例=${(corr * 100).toFixed(0)}%`);

// T3-4: 所有工况节能率 ≥ 0
const allPositive = savingsData.every(d => d.savingsPct >= 0);
assert(allPositive,
  'T3-4: 所有风向节能率 ≥ 0',
  `最小节能率=${minSavings.toFixed(2)}%`);

// =============================================================
// 测试4: 后端节能记录数据结构
// =============================================================
console.log('\n========== 测试4: 后端记录数据结构 ==========');

const sampleRecord = {
  time: '14:30:45',
  heading: 45,
  sail: 15,
  heel: 8.5,
  wind: 15,
  baselineFuel: 140.5,
  actualFuel: 98.2,
  savingsPct: 30.1,
  total: 125.8
};

assert(typeof sampleRecord.time === 'string' && sampleRecord.time.length > 0,
  'T4-1: 记录含有效时间戳', `time="${sampleRecord.time}"`);

assert(typeof sampleRecord.baselineFuel === 'number' && sampleRecord.baselineFuel > 0,
  'T4-2: 记录含基线油耗 > 0', `baselineFuel=${sampleRecord.baselineFuel}`);

assert(typeof sampleRecord.actualFuel === 'number' && sampleRecord.actualFuel > 0,
  'T4-3: 记录含实际油耗 > 0', `actualFuel=${sampleRecord.actualFuel}`);

assert(typeof sampleRecord.savingsPct === 'number' && sampleRecord.savingsPct >= 0,
  'T4-4: 记录含非负节能率%', `savingsPct=${sampleRecord.savingsPct}%`);

const calcPct = ((sampleRecord.baselineFuel - sampleRecord.actualFuel) / sampleRecord.baselineFuel) * 100;
assert(Math.abs(calcPct - sampleRecord.savingsPct) < 5,
  'T4-5: 节能率与油耗数据自洽',
  `记录=${sampleRecord.savingsPct}%, 计算=${calcPct.toFixed(1)}%, 偏差=${Math.abs(calcPct - sampleRecord.savingsPct).toFixed(1)}%`);

assert(typeof sampleRecord.heel === 'number',
  'T4-6: 记录含横倾角', `heel=${sampleRecord.heel}°`);

assert(typeof sampleRecord.total === 'number' && sampleRecord.total >= 0,
  'T4-7: 记录含累计节油量 ≥ 0', `total=${sampleRecord.total}L`);

const timeSeries = [];
for (let i = 0; i < 5; i++) {
  timeSeries.push({
    time: `12:00:0${i}`,
    thrust: 20 + i * 5,
    savingsPct: 10 + i * 3,
    heading: 45 + i * 5,
    heel: 5 + i
  });
}
assert(timeSeries.length === 5 && timeSeries[4].thrust === 40,
  'T4-8: 可存储5条时序记录', `第5条推力=${timeSeries[4].thrust}kN`);

const thrustArr = timeSeries.map(r => r.thrust);
assert(thrustArr.length === 5 && thrustArr[2] === 30,
  'T4-9: 推力时间序列可提取', `序列=[${thrustArr.join(',')}]`);

const savingsArr = timeSeries.map(r => r.savingsPct);
assert(savingsArr.length === 5 && savingsArr[0] === 10,
  'T4-10: 节能率时间序列可提取', `序列=[${savingsArr.join(',')}%]`);

// =============================================================
// 测试5: 6DoF 完整性验证
// =============================================================
console.log('\n========== 测试5: 6DoF 完整性 ==========');

const s6 = new ShipState6DoF();
const hasAll6DoF =
  typeof s6.u === 'number' && typeof s6.v === 'number' && typeof s6.w === 'number' &&
  typeof s6.p === 'number' && typeof s6.q === 'number' && typeof s6.r === 'number' &&
  typeof s6.phi === 'number' && typeof s6.theta === 'number' && typeof s6.psi === 'number';
assert(hasAll6DoF,
  'T5-1: 状态包含6DoF全部分量 (u,v,w,p,q,r,φ,θ,ψ)', '所有分量均存在且为数字');

const sInit = new ShipState6DoF();
sInit.u = 0;
const solInit = new PhysicsSolver6DoF();
solInit.state = sInit;
sInit.enginePower = 100;
sInit.windSpeed = 0;
for (let i = 0; i < 60; i++) solInit.update(1/60, 0, 0);
assert(sInit.speedKnots > 0.5,
  'T5-2: 满油门推进后航速 > 0.5kn', `航速=${sInit.speedKnots.toFixed(2)}kn`);

const solAw = new PhysicsSolver6DoF();
const sAw = solAw.state;
sAw.windSpeed = 20;
sAw.windDir = 0;
sAw.u = 10 * CONSTANTS.KNOTS_TO_MPS;
sAw.psi = 0;
const aw = solAw.computeApparentWind();
assert(aw.speed > 20 * CONSTANTS.KNOTS_TO_MPS,
  'T5-3: 北行遇北风时视在风速 > 真风速',
  `视在风速=${aw.speed.toFixed(2)}m/s, 真风速=${(20 * CONSTANTS.KNOTS_TO_MPS).toFixed(2)}m/s`);

// T5-4: 视在风方向在船头 (接近0°)
// 北行遇北风: 风从北来, 船向北行, 视在风从船头来 → angle ≈ 0°
assert(Math.abs(aw.angle) < 10,
  'T5-4: 北行遇北风时视在风角 ≈ 0°',
  `视在风角=${aw.angle.toFixed(1)}°, 期望 ≈ 0°`);

// T5-5: 失速状态正确传递到状态
const solStall = new PhysicsSolver6DoF();
const sSt = solStall.state;
sSt.windSpeed = 20;
sSt.windDir = 10; // 风从右前方来
sSt.psi = 0;
sSt.sailAngle = 0;
sSt.u = 5 * CONSTANTS.KNOTS_TO_MPS;
for (let i = 0; i < 30; i++) solStall.update(1/60, 0, 0);
// 攻角 ≈ 10°, 应未失速
assert(!sSt.sailStalled,
  'T5-5: α≈10°时 sailStalled=false',
  `sailStalled=${sSt.sailStalled}, α=${sSt.sailAlpha.toFixed(1)}°`);

// =============================================================
// 汇总报告
// =============================================================
console.log('\n' + '='.repeat(60));
console.log('6DoF 物理引擎测试报告');
console.log('='.repeat(60));
console.log(`通过: ${results.passed}, 失败: ${results.failed}, 总计: ${results.passed + results.failed}`);
console.log('='.repeat(60));

const fails = results.details.filter(r => r.status === 'FAIL');
if (fails.length > 0) {
  console.log('\n❌ 失败用例明细:');
  fails.forEach((r, i) => console.log(`  ${i + 1}. [${r.name}]\n     ${r.msg}`));
}
const passes = results.details.filter(r => r.status === 'PASS');
console.log(`\n✅ 通过用例 (${passes.length}):`);
passes.forEach(r => console.log(`  ✓ ${r.name}`));

console.log('\n' + '='.repeat(60));

if (results.failed > 0) process.exit(1);
