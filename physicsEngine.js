/**
 * 风力辅助船舶推进 - 六自由度物理引擎
 *
 * 坐标系定义:
 *   船体坐标系 (Ship-Fixed):
 *     - X轴: 船首方向 (Forward)
 *     - Y轴: 右舷方向 (Starboard)
 *     - Z轴: 向下 (Down, 右手系)
 *   自由度:
 *     - surge: 沿X轴 (纵荡, 前/后)
 *     - sway:  沿Y轴 (横荡, 左/右)
 *     - heave: 沿Z轴 (垂荡, 上/下) - 简化为0
 *     - roll:  绕X轴 (横倾/横摇)
 *     - pitch: 绕Y轴 (纵倾) - 简化为0
 *     - yaw:   绕Z轴 (首摇, 转向)
 *
 * 风力方向约定: 风向 = 风来的方向 (0°=北, 90°=东, 顺时针)
 */

(function (global) {
  'use strict';

  // ============= 物理常量 =============
  const CONSTANTS = {
    // 单位转换
    KNOTS_TO_MPS: 0.514444,
    MPS_TO_KNOTS: 1.94384,
    DEG_TO_RAD: Math.PI / 180,
    RAD_TO_DEG: 180 / Math.PI,

    // 空气动力
    AIR_DENSITY: 1.225,        // kg/m^3
    SAIL_AREA: 400,            // m^2
    SAIL_AR: 3.5,              // 展弦比 (Aspect Ratio)
    STALL_ANGLE: 16,           // deg, 静态失速角
    CL_MAX: 1.4,               // 最大升力系数
    CL_ALPHA: 0.08,            // 升力线斜率 /deg
    CD0: 0.04,                 // 零升阻力系数
    CD_INDUCED_K: 0.09,        // 诱导阻力系数 (1/(π·AR·e))
    DYNAMIC_STALL_TAU: 0.3,   // 动态失速时间常数 s

    // 水动力
    WATER_DENSITY: 1025,       // kg/m^3
    SHIP_DISPLACEMENT: 1000,   // 吨 (减小以获得游戏响应速度)
    SHIP_LENGTH: 120,          // m
    SHIP_BEAM: 20,             // m
    SHIP_DRAFT: 6,             // m
    HULL_DRAG_SURGE: 0.08,     // 纵荡阻力系数
    HULL_DRAG_SWAY: 0.6,       // 横荡阻力系数
    HULL_DRAG_YAW: 8000,       // 首摇阻尼系数 kN·m·s/rad

    // 横倾恢复 (静稳性) - 游戏调谐值
    HEEL_RESTORE_COEFF: 1500,     // kN·m/rad (越大越稳定)
    HEEL_DAMPING_COEFF: 5000,      // kN·m·s/rad (横摇阻尼, 约0.3阻尼比)
    HEEL_ANGLE_MAX: 35,           // deg, 安全极限

    // 推进
    MAX_ENGINE_THRUST: 400,    // kN
    FUEL_PER_KN: 0.35,         // L/h per kN thrust

    // 帆几何
    SAIL_CE_HEIGHT: 15,        // 帆力中心高度 m (水线以上)
    SAIL_CE_X: 10,             // 帆力中心X位置 (船中后为正)
  };

  // ============= 工具函数 =============
  function deg2rad(d) { return d * CONSTANTS.DEG_TO_RAD; }
  function rad2deg(r) { return r * CONSTANTS.RAD_TO_DEG; }
  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
  function normalizeAngle180(deg) {
    deg = deg % 360;
    if (deg > 180) deg -= 360;
    if (deg < -180) deg += 360;
    return deg;
  }
  function normalizeAngle360(deg) {
    deg = deg % 360;
    if (deg < 0) deg += 360;
    return deg;
  }

  // ============= 翼型空气动力模型 (改进失速) =============
  /**
   * 计算帆的升阻系数
   * @param {number} alpha - 攻角 (deg)
   * @param {number} re - 雷诺数 (简化为常数)
   * @returns {{CL: number, CD: number, CM: number, stalled: boolean}}
   */
  function airfoilCoeffs(alpha, re = 1e6) {
    const absA = Math.abs(alpha);
    const sign = Math.sign(alpha) || 1;

    let CL, CD, stalled = false;

    if (absA <= CONSTANTS.STALL_ANGLE) {
      // ========== 线性区 (Attached Flow) ==========
      CL = CONSTANTS.CL_ALPHA * alpha;
      // CD = CD0 + k·CL² (诱导阻力 + 摩擦阻力)
      CD = CONSTANTS.CD0 + CONSTANTS.CD_INDUCED_K * CL * CL;
    } else if (absA <= CONSTANTS.STALL_ANGLE + 12) {
      // ========== 失速过渡区 (Stall Transition) ==========
      // 基于 NACA 4412 翼型实验数据拟合
      // CL 从峰值光滑下降至 50%
      const t = (absA - CONSTANTS.STALL_ANGLE) / 12; // 0→1
      const peakCL = CONSTANTS.CL_ALPHA * CONSTANTS.STALL_ANGLE;
      // 平滑衰减函数: 1 - 0.7*t^1.5
      const decay = 1 - 0.7 * Math.pow(t, 1.5);
      CL = peakCL * decay * sign;
      // CD 二次方激增
      const cdBase = CONSTANTS.CD0 + CONSTANTS.CD_INDUCED_K * peakCL * peakCL;
      CD = cdBase + 0.15 * t * t + 0.08 * t;
      stalled = true;
    } else if (absA <= 90) {
      // ========== 深度失速区 (Deep Stall) ==========
      // CL 维持在 ~25% 峰值，CD 趋于常数 ~1.2
      const t = (absA - CONSTANTS.STALL_ANGLE - 12) / (90 - CONSTANTS.STALL_ANGLE - 12);
      const peakCL = CONSTANTS.CL_ALPHA * CONSTANTS.STALL_ANGLE;
      CL = peakCL * 0.3 * sign * (1 - 0.3 * t);
      CD = 1.1 + 0.2 * t;
      stalled = true;
    } else {
      // ========== 反向流区 (α > 90°) ==========
      // 类平板正迎风
      CL = 0;
      CD = 1.3;
      stalled = true;
    }

    // 俯仰力矩系数 (简化)
    const CM = -0.08 * CL;

    return { CL, CD, CM, stalled };
  }

  // ============= 6DoF 状态类 =============
  class ShipState6DoF {
    constructor() {
      // 线速度 (船体坐标系, m/s)
      this.u = 0;    // surge (+forward)
      this.v = 0;    // sway (+starboard)
      this.w = 0;    // heave (+down) - 忽略

      // 角速度 (rad/s)
      this.p = 0;    // roll rate
      this.q = 0;    // pitch rate - 忽略
      this.r = 0;    // yaw rate

      // 姿态角 (deg)
      this.phi = 0;      // roll angle (heel)
      this.theta = 0;    // pitch angle - 忽略
      this.psi = 45;     // yaw angle (heading, 0=N)

      // 位置 (大地坐标系)
      this.x = 0;    // East
      this.y = 0;    // North

      // 导数/力
      this.ax = 0;   // surge accel
      this.ay = 0;   // sway accel
      this.Fx = 0;   // surge force (kN)
      this.Fy = 0;   // sway force (kN)
      this.K = 0;    // roll moment (kN·m)
      this.N = 0;    // yaw moment (kN·m)

      // 气动力分项
      this.sailFx = 0;
      this.sailFy = 0;
      this.sailCL = 0;
      this.sailCD = 0;
      this.sailAlpha = 0;
      this.sailStalled = false;

      // 环境
      this.windSpeed = 15;  // knots (true wind)
      this.windDir = 90;    // deg, 风向 (来向)
      this.sailAngle = 0;   // deg, 相对船体中心线 (-90..90)
      this.enginePower = 50; // %

      // 燃油
      this.baselineFuelRate = 0; // L/h (无帆)
      this.actualFuelRate = 0;   // L/h
      this.fuelSavingsRate = 0;  // L/h
      this.totalFuelSaved = 0;   // L
    }

    get speedKnots() {
      return Math.hypot(this.u, this.v) * CONSTANTS.MPS_TO_KNOTS;
    }

    get headingDeg() {
      return normalizeAngle360(this.psi);
    }

    get heelDeg() {
      return this.phi;
    }
  }

  // ============= 6DoF 物理求解器 =============
  class PhysicsSolver6DoF {
    constructor() {
      this.state = new ShipState6DoF();
    }

    /**
     * 计算船体坐标系下的视在风 (Apparent Wind)
     * 视在风 = 真风 - 船速
     */
    computeApparentWind() {
      const s = this.state;

      // 真风矢量 (大地坐标系: x=East, y=North)
      // 风"来向" = windDir, 所以风"去向" = windDir + 180°
      const windToDir = normalizeAngle360(s.windDir + 180);
      const windRad = deg2rad(windToDir);
      const windSpeedMps = s.windSpeed * CONSTANTS.KNOTS_TO_MPS;
      const windX_e = windSpeedMps * Math.sin(windRad);  // East
      const windY_e = windSpeedMps * Math.cos(windRad);  // North

      // 船速矢量 (大地坐标系)
      // 船体速度 → 大地速度:
      // East (x)  = u·sin(ψ) + v·cos(ψ)
      // North (y) = u·cos(ψ) - v·sin(ψ)
      const headingRad = deg2rad(s.psi);
      const shipX_e = s.u * Math.sin(headingRad) + s.v * Math.cos(headingRad);
      const shipY_e = s.u * Math.cos(headingRad) - s.v * Math.sin(headingRad);

      // 视在风 (大地坐标系) = 真风 - 船速
      const awX_e = windX_e - shipX_e;
      const awY_e = windY_e - shipY_e;

      // 转换到船体坐标系
      // 大地→船体坐标系:
      // 船首方向 = 东向 × sin(ψ) + 北向 × cos(ψ)
      // 右舷方向 = 东向 × cos(ψ) - 北向 × sin(ψ)
      const c = Math.cos(headingRad);
      const s_ = Math.sin(headingRad);
      const awX_s = s_ * awX_e + c * awY_e;  // 船首方向 (+forward)
      const awY_s = c * awX_e - s_ * awY_e;  // 右舷方向 (+starboard)

      const awSpeed = Math.hypot(awX_s, awY_s);
      // 视在风"来向" (相对船体, 0=船头来, +右舷)
      // awX_s/awY_s 是风的"去向"，来向 = 去向 + 180°
      let awAngle = rad2deg(Math.atan2(-awY_s, -awX_s));

      return {
        speed: awSpeed,           // m/s
        angle: normalizeAngle180(awAngle), // deg, relative to ship bow (+starboard)
        x_s: awX_s,
        y_s: awY_s
      };
    }

    /**
     * 计算帆的气动力 (船体坐标系)
     */
    computeSailForces(apparentWind) {
      const s = this.state;

      // 帆角相对于船体中心线
      const sailRad = deg2rad(s.sailAngle);

      // 视在风相对于帆的攻角
      // 风在船体坐标系中来自 awAngle 方向
      // 帆沿 sailAngle 方向展开
      const alpha = apparentWind.angle - s.sailAngle;
      const alphaNorm = normalizeAngle180(alpha);

      // 获取翼型系数
      const coeffs = airfoilCoeffs(alphaNorm);

      // 动压
      const q = 0.5 * CONSTANTS.AIR_DENSITY * CONSTANTS.SAIL_AREA * apparentWind.speed * apparentWind.speed; // N

      // 升力和阻力 (帆坐标系)
      // 升力: 垂直于视在风方向
      // 阻力: 沿视在风方向
      const Lift = q * coeffs.CL;  // N
      const Drag = q * coeffs.CD;  // N

      // 视在风"来向" (船体坐标系)
      const windFromRad = deg2rad(apparentWind.angle);
      // 视在风"去向" = 来向 + 180° (风实际推动帆的方向)
      const windToRad = windFromRad + Math.PI;

      // 阻力沿风向 (去向) — 风推动帆
      const dragX = Drag * Math.cos(windToRad);
      const dragY = Drag * Math.sin(windToRad);
      // 升力: 垂直于风向 (来去向), 攻角正→风从右来→升力向右
      // 对去向向量旋转 +90°: [cos, sin] → [-sin, cos]
      const liftSign = Math.sign(alphaNorm) || 1;
      const liftX = -Lift * Math.sin(windToRad) * liftSign;
      const liftY =  Lift * Math.cos(windToRad) * liftSign;

      // 合力 (N)
      const Fx_sail = liftX + dragX;
      const Fy_sail = liftY + dragY;

      // 横倾力矩: 横向力 × 帆力臂高度
      // 力作用点: 帆中心高度
      const rollMoment = (Fy_sail / 1000) * CONSTANTS.SAIL_CE_HEIGHT; // kN·m

      // 首摇力矩: 横向力 × 纵向力臂
      const yawMoment = (Fy_sail / 1000) * CONSTANTS.SAIL_CE_X; // kN·m

      // 保存状态
      s.sailFx = Fx_sail / 1000;  // kN
      s.sailFy = Fy_sail / 1000;  // kN
      s.sailCL = coeffs.CL;
      s.sailCD = coeffs.CD;
      s.sailAlpha = alphaNorm;
      s.sailStalled = coeffs.stalled;

      return {
        Fx: s.sailFx,
        Fy: s.sailFy,
        K: rollMoment,
        N: yawMoment
      };
    }

    /**
     * 计算船体水动力
     * 简化模型: 二次型阻力 + 线性阻尼
     */
    computeHullForces() {
      const s = this.state;

      // 纵荡阻力 (surge) - 二次方
      const dragSurge = -CONSTANTS.HULL_DRAG_SURGE * s.u * Math.abs(s.u) * 8; // kN (经验系数)

      // 横荡阻力 (sway) - 较大, 船体非流线型
      const dragSway = -CONSTANTS.HULL_DRAG_SWAY * s.v * Math.abs(s.v) * 15;  // kN

      // 首摇阻尼
      const yawDamping = -CONSTANTS.HULL_DRAG_YAW * s.r;

      // 横倾恢复与阻尼由 integrateHeelDynamics 单独处理
      return {
        Fx: dragSurge,
        Fy: dragSway,
        N: yawDamping
      };
    }

    /**
     * 横倾动力学积分 (直接牛顿第二定律, 稳定无振荡)
     * I_roll · φ'' = ΣM_roll
     */
    integrateHeelDynamics(rollMoment, dt) {
      const s = this.state;

      // 横倾转动惯量估计: I ≈ 0.12 · m · B² (船舶经验公式)
      const I_roll = 0.12 * CONSTANTS.SHIP_DISPLACEMENT * CONSTANTS.SHIP_BEAM * CONSTANTS.SHIP_BEAM;

      // 恢复力矩 + 阻尼
      const heelRad = deg2rad(s.phi);
      const restore = -CONSTANTS.HEEL_RESTORE_COEFF * Math.sin(heelRad);
      const damping = -CONSTANTS.HEEL_DAMPING_COEFF * s.p;

      // 合力矩
      const netK = rollMoment + restore + damping;

      // 角加速度 → 角速度 → 角度
      const rollAccel = netK / I_roll; // rad/s²
      s.p += rollAccel * dt;         // rad/s
      const deltaPhi = s.p * dt;     // rad
      s.phi += rad2deg(deltaPhi);    // deg

      // 安全限制
      s.phi = clamp(s.phi, -CONSTANTS.HEEL_ANGLE_MAX, CONSTANTS.HEEL_ANGLE_MAX);
      s.p = clamp(s.p, -1.0, 1.0);
    }

    /**
     * 主更新循环
     * @param {number} dt - 时间步长 (s)
     * @param {number} targetHeading - 目标航向 (deg)
     * @param {number} targetSail - 目标帆角 (deg)
     */
    update(dt, targetHeading, targetSail) {
      const s = this.state;

      // 平滑控制输入
      const sailErr = targetSail - s.sailAngle;
      s.sailAngle += sailErr * Math.min(1, 3 * dt);
      s.sailAngle = clamp(s.sailAngle, -90, 90);

      // ========== 1. 环境 ==========
      const appWind = this.computeApparentWind();

      // ========== 2. 力计算 ==========
      const sailForces = this.computeSailForces(appWind);
      const hullForces = this.computeHullForces();

      // 主机推力
      const engineThrust = (s.enginePower / 100) * CONSTANTS.MAX_ENGINE_THRUST;

      // 合力 (船体坐标系)
      // 横倾对帆效率的影响
      const heelFactor = Math.cos(deg2rad(Math.abs(s.phi)));
      const effectiveSailFx = sailForces.Fx * heelFactor;
      const effectiveSailFy = sailForces.Fy * heelFactor;

      s.Fx = engineThrust + effectiveSailFx + hullForces.Fx;
      s.Fy = effectiveSailFy + hullForces.Fy;
      s.K = sailForces.K;  // 横倾力矩仅来自帆力 (船体力矩由单独模块处理)
      s.N = sailForces.N + hullForces.N;

      // 航向控制力矩 (简化自动驾驶)
      const headingErr = normalizeAngle180(targetHeading - s.psi);
      const rudderMoment = headingErr * 500; // kN·m
      s.N += rudderMoment;

      // ========== 3. 6DoF 积分 ==========
      const mass = CONSTANTS.SHIP_DISPLACEMENT; // tonnes

      // 纵荡加速度 (u') = Fx / m + r*v (科里奥利)
      s.ax = (s.Fx / mass) + s.r * s.v;
      s.u += s.ax * dt;
      s.u = Math.max(0, s.u); // 不后退

      // 横荡加速度 (v') = Fy / m - r*u
      s.ay = (s.Fy / mass) - s.r * s.u;
      s.v += s.ay * dt;

      // 横倾动力学积分 (直接积分二阶ODE, 稳定无振荡)
      this.integrateHeelDynamics(sailForces.K, dt);

      // 首摇角加速度
      const Izz = mass * 400; // 转动惯量估计
      const yawAccel = s.N / Izz;
      s.r += yawAccel * dt;
      s.psi += rad2deg(s.r) * dt;
      s.psi = normalizeAngle360(s.psi);

      // 大地坐标位置积分
      // 船体速度 → 大地速度:
      // East (x)  = u·sin(ψ) + v·cos(ψ)
      // North (y) = u·cos(ψ) - v·sin(ψ)
      const hdgRad = deg2rad(s.psi);
      s.x += (s.u * Math.sin(hdgRad) + s.v * Math.cos(hdgRad)) * dt;
      s.y += (s.u * Math.cos(hdgRad) - s.v * Math.sin(hdgRad)) * dt;

      // ========== 4. 燃油计算 ==========
      // 基线: 无帆时维持当前航速所需油耗 = 阻力 × 油耗系数
      // 实际: 有帆时主机所需油耗 = max(0, 阻力 - 帆前向推力) × 油耗系数
      // 节能: 基线 - 实际 = max(0, 帆前向推力) × 油耗系数
      const speedMps = Math.hypot(s.u, s.v);
      const drag = CONSTANTS.HULL_DRAG_SURGE * speedMps * Math.abs(speedMps) * 8 / Math.max(0.1, heelFactor);
      s.baselineFuelRate = Math.max(0, drag) * CONSTANTS.FUEL_PER_KN;
      const engineNeeded = Math.max(0, drag - effectiveSailFx);
      s.actualFuelRate = engineNeeded * CONSTANTS.FUEL_PER_KN;
      s.fuelSavingsRate = Math.max(0, s.baselineFuelRate - s.actualFuelRate);
      s.totalFuelSaved += s.fuelSavingsRate * (dt / 3600);

      return {
        thrust: s.Fx - engineThrust, // 纯帆推力
        heel: s.phi,
        fuelSavings: s.fuelSavingsRate,
        stalled: s.sailStalled
      };
    }
  }

  // ============= 导出 =============
  global.WindShipPhysics = {
    CONSTANTS,
    ShipState6DoF,
    PhysicsSolver6DoF,
    airfoilCoeffs,
    util: { deg2rad, rad2deg, clamp, normalizeAngle180, normalizeAngle360 }
  };

})(typeof window !== 'undefined' ? window : global);
