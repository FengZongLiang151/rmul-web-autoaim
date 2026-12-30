// rmul_aim_v80.js — 步兵对抗赛 1v1 网页自瞄（v79 骨架 + 台架口径纠偏 + 两处系统性偏置修正）
//
// v80 相对 v79 的有效改动只有两条（均已用台架四相位实测确认，见文末 NOTE）：
//  A) FSHIFT  默认 -0.010 → -0.020：整条瞄准链对"高速平动"目标系统性晚约 10~20 ms。
//     5.2 m/s 时 10 ms 就是 5.2 cm，正好一个命中半径；自旋 8 rad/s 时 10 ms 只差 1.65 cm，所以
//     这个偏置只在 strafe / spin6move 这类快平动科目上暴露（strafe 0% → 87%）。
//  B) SIG_K   默认 0.5 → 0.35：开火门的 σ 余量原来过保守，且 σ 是角度量（与距离无关）而容差是
//     角度 ∝1/距离，于是 4.8 m 以上 0.5σ 恒大于 tolY —— 约 4.2 m 以上一发都不打（far5 发 0）。
//     4.8 m 实测 ey≈2 mrad、命中率 77%，说明 0.5σ 的保守度没有依据；0.30~0.40 是平台，取 0.35。
//     改后 far5 0 发 → 82 发 66 中，且 static/spin/near2 全部无退化。
//  C) delay 缺省值 0.06 → 一帧(1/60)：页面 frames[].t 已含 60 ms 视觉延迟，把 0.06 再当"未来偏移"
//     等于二次计入，台架若不传 s.delay 就是这个错误口径（自旋科目假归零的来源）。
//
// 保留但默认关闭的两项（实测中性，留作开关，不要当成增益）：
//  D) RYEST_ON=0：四板朝向散度估 σ_yaw —— 会把开火门堵死（发数 682→98），已证伪。
//  E) WRATE_ON=0：0.35 s 长窗解缠绕 + 最小二乘拟合角速度，残差超限自动回退 IMM。
//     正确口径下 v79 66.0% → v80 66.7%，属噪声级 —— yaw 角速度不是当前短板。
//  退回 v79 行为：FSHIFT=-0.010 + SIG_K=0.5 + RYEST_ON=0 + WRATE_ON=0。
//
// 原 rmul_aim_v79.js 说明（步兵对抗赛 1v1 网页自瞄，v71 骨架 + 识别噪声/延迟的算法补偿三件套）
// v79 相对 v71 只加两层、不改开火门/走位/默认行为：
//  A) 观测层：frames[].armors[] 四板刚体拟合（板心 − R·法向 → 车心），与 frames[].x/y 自适应融合。
//     页面 x/y 到底带不带噪声我们无法预设，所以按"两者长期差值 vs 理论噪声"自动定权（RIGID_ON/RIGID_RATIO）。
//  B) 判决层：只读延迟审计（LAGAUD_ON）——把"预测的枪口角"和"同刻实测云台角"做符号偏差统计，
//     用来离线标定 FSHIFT / 伺服时间常数；它不改任何判据，只报数。
//  C) 参数层：Q_POS/THETA_POS 按"0.22 s 视界上的预测误差"重定（台架扫描得出，见文末 NOTE）。
// 原设计要点（v53=v51 开火门核心回滚版；移除 v52 的 tRel 滞后门）：
// 设计要点（见 aim_opt/v27-v50_版本总结与v51设计思路.md）：
//  1) 目标状态：三轴 KF3（位置/速度/加速度，yaw 周向），视觉帧时间戳；大新息判为跳变并重初始化。
//  2) 提前量按"到达时刻"解算：t_arr = t_fire + 飞行时间(含阻力迭代) + 云台伺服滞后 LEAD。
//  3) 云台预测：用官方二阶伺服模型（wn=46, zeta=.86, 加速度/速度饱和）把已下发指令序列外推到开火时刻，
//     开火判定比较"预测的枪口朝向"与"到达时刻弹道解"，而不是用的指令角。
//  4) 开火门 = 独立硬约束（热量/弹药/锁定/存活/新鲜度/掩体球扫/法向速度）+ 几何容差（按板半宽、半高、
//     弹丸半径折算的角度）+ 估计器不确定性余量（σ 随外推时间增长，机动时自动收紧）。
//  5) 走位：横向摆动 + 距离保持 + 防撞 + 小陀螺 + 加速；控制量按云台系旋转到车体系。

'use strict';

// ============================== 小工具 ==============================
var PI = Math.PI, HPI = PI / 2, TAU = PI * 2;
var wrap = function (a) { return Math.atan2(Math.sin(a), Math.cos(a)); };
var clamp = function (v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); };
var fin = function (v) { return typeof v === 'number' && Number.isFinite(v); };

var INFO = (typeof info !== 'undefined' && info) ? info : {};
var R = INFO.robot || {}, W = INFO.physics || {}, RULES = INFO.rules || {}, CAM = INFO.camera || {};
var DRAG = fin(W.drag) ? W.drag : 0.021;
var GRAV = fin(W.gravity) ? W.gravity : 9.81;
var SPREAD = fin(W.spread) ? W.spread : 0.0024;
var MUZZLE = fin(INFO.muzzle) ? INFO.muzzle : 23.8;
var PIVOT_Z = fin(R.pivotZ) ? R.pivotZ : 0.372;
var MUZ_OFF = Array.isArray(R.muzzle) ? R.muzzle : [0.335, 0, 0.024];
var ARMOR_Z = fin(R.armorZ) ? R.armorZ : 0.135;
var ARMOR_R = fin(R.armorR) ? R.armorR : 0.275;
var ARMOR_W = fin(R.armorW) ? R.armorW : 0.135;
var ARMOR_H = fin(R.armorH) ? R.armorH : 0.125;
var ARMOR_TILT = fin(R.armorTilt) ? R.armorTilt : 15 * PI / 180;
var PITCH_MIN = fin(R.pitchMin) ? R.pitchMin : -0.457;
var PITCH_MAX = fin(R.pitchMax) ? R.pitchMax : 0.6;
if (PITCH_MIN > PITCH_MAX) { var _pt = PITCH_MIN; PITCH_MIN = PITCH_MAX; PITCH_MAX = _pt; }
var HEAT_LIMIT = fin(RULES.heatLimit) ? RULES.heatLimit : 80;
var HEAT_SHOT = fin(RULES.heatPerShot) ? RULES.heatPerShot : 10;
var MIN_HIT = fin(RULES.minHitSpeed) ? RULES.minHitSpeed : 12;
var BALL_R = 0.0085;
var CAM_LAT = fin(CAM.latency) ? CAM.latency : 0.06;

// 官方云台二阶伺服（shared/robot.ts stepMotion）
var WN2 = 2116.0, DAMP = 2.0 * 0.86 * 46.0;
var ACC_Y = 520.0, ACC_P = 420.0, WY_MAX = 18.0, WP_MAX = 14.0;
var SERVO_DT = 1 / 120;
var LEAD = DAMP / WN2; // ≈ 0.0374 s

// ============================== 可调参数 ==============================
var TT = Object.assign({
  Q_POS: 130, TAU_POS: 0.25, Q_YAW: 120, TAU_YAW: 0.25,
  THETA_POS: 0.6,
  POS_P1: 9, POS_P2: 400, YAW_P1: 25, YAW_P2: 1500,
  JUMP_GATE: 0.25, TRACK_GAP: 0.30,
  LEAD_K: 1.0, FSHIFT: -0.020,
  SIGY_K: 1.0, SIGY_CAP: 0.06,
  YIM_ON: 1, YIM_Q1: 0.3, YIM_TAU1: 0.05, YIM_Q2: 1000, YIM_TAU2: 0.50, YIM_P12: 0.05, YIM_P21: 0.05,
  FIRE_KY: 0.88, FIRE_KP: 0.88, FACE_FLOOR: 0.25, FACE_MIN: 0.05, TOL_FLOOR: 0.004,
  SIG_K: 0.35, VN_MARGIN: 0.6, SPEED_SIG: 0.2, EXTRA_Y: 0.0, EXTRA_P: 0.0, A_UNC: 0.8,
  MIN_N: 3, MIN_AGE: 0.08, STALE_FIRE: 0.22,
  COVER_R: 0.004, COVER_HOLD: 0.10,
  PREF_DIST: 2.3, JUKE_MIN: 0.40, JUKE_MAX: 0.85,
  RIGID_ON: 1, RIGID_RATIO: 1.5, RIGID_WMAX: 0.8, RIGID_WY: 0.25,
  LAGAUD_ON: 1,
  RYEST_ON: 0, RY_YAW: 0.0, RY_YAW_MIN: 0.006, RY_YAW_MAX: 0.06, RY_EMA: 0.2,
  WRATE_ON: 0, WRATE_WIN: 0.35, WRATE_RES: 2.5, WRATE_MINN: 8, WRATE_SIG: 0, WRATE_SPAN: 0.6,
  HUD_ON: 1, HUD_DT: 1.5,
  SPIN_ON: 1, BOOST_ON: 1
}, (typeof globalThis !== 'undefined' && globalThis.__aimActualTune) || {});

// ============================== 随机数 ==============================
function mulberry32(seed) {
  var s = seed >>> 0;
  return function () {
    s += 0x6D2B79F5;
    var t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// ============================== KF3 ==============================
// 状态 [p, v, a]，a 以时间常数 tau 指数衰减；周向变量 circ=true 时差值 wrap。
function KF3(x, t, r, q, tau, p0, p1, p2, circ) {
  this.x = x; this.v = 0; this.a = 0; this.t = t;
  this.r = r; this.q = q; this.tau = tau; this.circ = !!circ;
  this.theta = 1e9; // 速度记忆时间：平动目标换向频繁，预测速度按 OU 均值回归
  this.P = [[p0, 0, 0], [0, p1, 0], [0, 0, p2]];
}
KF3.prototype.predict = function (dt) {
  if (!(dt > 0)) return;
  var decay = Math.exp(-dt / this.tau);
  var dv = Math.exp(-dt / this.theta);
  var c0v = this.theta * (1 - dv);
  var a0 = this.tau * dt - this.tau * this.tau * (1 - decay);
  var a1 = this.tau * (1 - decay);
  var x = this.x, v = this.v, a = this.a;
  this.x = x + v * c0v + a * a0;
  this.v = v * dv + a * a1;
  this.a = a * decay;
  this.t += dt;
  var F = [[1, c0v, a0], [0, dv, a1], [0, 0, decay]];
  var P = this.P, Pn = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (var i = 0; i < 3; i++) for (var j = 0; j < 3; j++) {
    var s = 0; for (var k = 0; k < 3; k++) s += F[i][k] * P[k][j];
    Pn[i][j] = s;
  }
  for (var i2 = 0; i2 < 3; i2++) for (var j2 = 0; j2 < 3; j2++) {
    var s2 = 0; for (var k2 = 0; k2 < 3; k2++) s2 += Pn[i2][k2] * F[j2][k2];
    Pn[i2][j2] = s2;
  }
  var q = this.q, d2 = dt * dt, d3 = d2 * dt, d4 = d3 * dt, d5 = d4 * dt;
  Pn[0][0] += q * d5 / 20; Pn[0][1] += q * d4 / 8; Pn[0][2] += q * d3 / 6;
  Pn[1][0] += q * d4 / 8; Pn[1][1] += q * d3 / 3; Pn[1][2] += q * d2 / 2;
  Pn[2][0] += q * d3 / 6; Pn[2][1] += q * d2 / 2; Pn[2][2] += q * dt;
  this.P = Pn;
};
KF3.prototype.update = function (z) {
  if (!fin(z)) return;
  var P = this.P;
  var y = this.circ ? wrap(z - this.x) : (z - this.x);
  var s = P[0][0] + this.r;
  if (!(s > 1e-12)) return;
  var k0 = P[0][0] / s, k1 = P[1][0] / s, k2 = P[2][0] / s;
  this.x += k0 * y; this.v += k1 * y; this.a += k2 * y;
  var r0 = P[0][0], r1 = P[0][1], r2 = P[0][2];
  P[0][0] -= k0 * r0; P[0][1] -= k0 * r1; P[0][2] -= k0 * r2;
  P[1][0] -= k1 * r0; P[1][1] -= k1 * r1; P[1][2] -= k1 * r2;
  P[2][0] -= k2 * r0; P[2][1] -= k2 * r1; P[2][2] -= k2 * r2;
  P[0][1] = P[1][0] = 0.5 * (P[0][1] + P[1][0]);
  P[0][2] = P[2][0] = 0.5 * (P[0][2] + P[2][0]);
  P[1][2] = P[2][1] = 0.5 * (P[1][2] + P[2][1]);
  if (this.circ) this.x = wrap(this.x);
};
KF3.prototype.stateAt = function (t) {
  var dt = Math.max(0, t - this.t);
  var sig = Math.sqrt(Math.max(this.P[2][2], 1e-12));
  var gate = Math.abs(this.a) < 1e-6 ? 0 : clamp((Math.abs(this.a) / sig - 0.7) / 1.0, 0, 1);
  var ae = this.a * gate;
  var decay = Math.exp(-dt / this.tau);
  var dv = Math.exp(-dt / this.theta);
  var c0v = this.theta * (1 - dv);
  var a0 = this.tau * dt - this.tau * this.tau * (1 - decay);
  var a1 = this.tau * (1 - decay);
  var x = this.x + this.v * c0v + ae * a0;
  var v = this.v * dv + ae * a1;
  if (this.circ) x = wrap(x);
  return [x, v];
};
KF3.prototype.varAt = function (t) {
  // 位置方差外推。只把 stateAt 里实际会被用到的加速度分量计入（accelEff 门控），
  // 否则 P22（初值 400、量纲 (m/s²)²）会把加速度方差放大成几十厘米的假不确定度。
  var dt = Math.max(0, t - this.t);
  var P = this.P;
  var sig = Math.sqrt(Math.max(P[2][2], 1e-12));
  var gate = Math.abs(this.a) < 1e-6 ? 0 : clamp((Math.abs(this.a) / sig - 0.7) / 1.0, 0, 1);
  var decay = Math.exp(-dt / this.tau);
  var dv = Math.exp(-dt / this.theta);
  var c0v = this.theta * (1 - dv);
  var a0 = this.tau * dt - this.tau * this.tau * (1 - decay);
  var f2 = gate * a0;
  var s = 0;
  for (var i = 0; i < 3; i++) for (var j = 0; j < 3; j++) {
    var ai = i === 0 ? 1 : (i === 1 ? c0v : f2);
    var aj = j === 0 ? 1 : (j === 1 ? c0v : f2);
    s += ai * P[i][j] * aj;
  }
  // 另外计入未建模机动（换向加速度）的不确定度
  return Math.max(0, s) + Math.pow(0.5 * TT.A_UNC * dt * dt, 2);
};

// ============================== 跟踪 ==============================
// ===== 车体角双模型 IMM（rad，wrap 感知）：M0 匀速自旋 / M1 机动 =====
function YawImm(z, t, r, q1, tau1, p1a, p1b) {
  var mk = function (q, tau) {
    var k = new KF3(z, t, r, q, tau, r, TT.YAW_P1, TT.YAW_P2, true);
    return k;
  };
  this.m = [mk(q1, tau1), mk(p1a, p1b)];
  this.mu = [0.5, 0.5];
  this.p = [[1 - TT.YIM_P12, TT.YIM_P12], [TT.YIM_P21, 1 - TT.YIM_P21]];
  this.cb = [0.5, 0.5];
}
YawImm.prototype.mix = function () {
  var m = this.m, mu = this.mu, p = this.p;
  var cb0 = p[0][0] * mu[0] + p[1][0] * mu[1], cb1 = p[0][1] * mu[0] + p[1][1] * mu[1];
  var w00 = p[0][0] * mu[0] / cb0, w10 = p[1][0] * mu[1] / cb0;
  var w01 = p[0][1] * mu[0] / cb1, w11 = p[0][1] * mu[1] / cb1;
  var x0 = m[0].x, v0 = m[0].v, a0 = m[0].a, P0 = m[0].P;
  var x1 = m[1].x, v1 = m[1].v, a1 = m[1].a, P1 = m[1].P;
  var dx = wrap(x1 - x0);
  var xs = [wrap(x0 + w10 * dx), w00 * v0 + w10 * v1, w00 * a0 + w10 * a1];
  var xt = [wrap(x0 + w11 * dx), w01 * v0 + w11 * v1, w01 * a0 + w11 * a1];
  var out = [xs, xt], srcs = [[x0, v0, a0, P0, w00, w10], [x1, v1, a1, P1, w01, w11]];
  for (var j = 0; j < 2; j++) {
    var tgt = out[j], Pn = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (var i = 0; i < 2; i++) {
      var s = srcs[i], w = i === 0 ? (j === 0 ? w00 : w01) : (j === 0 ? w10 : w11);
      var d0 = wrap(s[0] - tgt[0]), d1 = s[1] - tgt[1], d2 = s[2] - tgt[2];
      for (var r = 0; r < 3; r++) for (var c = 0; c < 3; c++) {
        var dr = r === 0 ? d0 : (r === 1 ? d1 : d2);
        var dc = c === 0 ? d0 : (c === 1 ? d1 : d2);
        Pn[r][c] += w * (s[3][r][c] + dr * dc);
      }
    }
    m[j].x = tgt[0]; m[j].v = tgt[1]; m[j].a = tgt[2]; m[j].P = Pn;
  }
  this.cb = [cb0, cb1];
};
YawImm.prototype.predict = function (dt) { this.mix(); this.m[0].predict(dt); this.m[1].predict(dt); };
YawImm.prototype.update = function (z) {
  if (!fin(z)) return;
  var lg = [0, 0];
  for (var j = 0; j < 2; j++) {
    var mm = this.m[j], y = wrap(z - mm.x), s = mm.P[0][0] + mm.r;
    lg[j] = -0.5 * (Math.log(2 * Math.PI * s) + y * y / s);
    mm.update(z);
  }
  var mx = lg[0] > lg[1] ? lg[0] : lg[1];
  var q0 = this.cb[0] * Math.exp(lg[0] - mx), q1 = this.cb[1] * Math.exp(lg[1] - mx);
  var sum = q0 + q1;
  if (!(sum > 1e-12)) return;
  this.mu = [q0 / sum, q1 / sum];
  this.adapt();
};
// 到达时刻的角度不确定度：把角速度方差按 dt^2 传播到角度（这是"到达角误差"的真正来源）
YawImm.prototype.covAt = function (t) {
  var a = this.m[0], b = this.m[1];
  var dtA = Math.max(0, t - a.t), dtB = Math.max(0, t - b.t);
  var xa = a.stateAt(t), xb = b.stateAt(t);
  var wa = this.mu[0], wb = this.mu[1];
  var dx = wrap(xb[0] - xa[0]);
  var xm = wrap(xa[0] + wb * dx), vm = wa * xa[1] + wb * xb[1];
  var da0 = wrap(xa[0] - xm), da1 = xa[1] - vm;
  var db0 = wrap(xb[0] - xm), db1 = xb[1] - vm;
  var pA0 = a.P[0][0] + a.P[1][1] * dtA * dtA;
  var pB0 = b.P[0][0] + b.P[1][1] * dtB * dtB;
  var pA1 = a.P[1][1], pB1 = b.P[1][1];
  var p00 = wa * (pA0 + da0 * da0) + wb * (pB0 + db0 * db0);
  var p11 = wa * (pA1 + da1 * da1) + wb * (pB1 + db1 * db1);
  var cap = fin(TT.SIGY_CAP) ? TT.SIGY_CAP : 0.06;
  p00 = Math.min(p00, cap * cap);
  return [[p00, 0], [0, p11]];
};
YawImm.prototype.adapt = function () {
  var mu = this.mu;
  var p12 = clamp(0.15 - 0.13 * mu[0], 0.02, 0.15);
  var p21 = clamp(0.25 - 0.20 * mu[1], 0.03, 0.25);
  this.p = [[1 - p12, p12], [p21, 1 - p21]];
};
YawImm.prototype.stateAt = function (t) {
  var a = this.m[0].stateAt(t), b = this.m[1].stateAt(t);
  var dx = wrap(b[0] - a[0]);
  return [wrap(a[0] + this.mu[1] * dx), this.mu[0] * a[1] + this.mu[1] * b[1]];
};
// ===== 车体角速度：长窗直线拟合（累计解缠绕 + 最小二乘）=====
// 目的：自旋目标的到达角误差 ≈ δw·f，短窗 KF 的瞬时角速度抖动太大。
// 做法只看原始 yaw 观测，不改任何判据；残差超限由调用方回退 IMM。
function fitYawRate(yb, tNow, win) {
  var n = yb ? yb.length : 0;
  if (!n) return null;
  var i0 = 0;
  while (i0 < n - 1 && yb[i0][0] < tNow - win) i0++;
  var cnt = n - i0;
  if (cnt < (TT.WRATE_MINN || 8)) return null;
  if (yb[n - 1][0] - yb[i0][0] < 0.18) return null;
  var u = [yb[i0][1]];
  for (var i = i0 + 1; i < n; i++) u.push(u[u.length - 1] + wrap(yb[i][1] - yb[i - 1][1]));
  var tb = 0, ub = 0;
  for (var j = 0; j < cnt; j++) { tb += yb[i0 + j][0]; ub += u[j]; }
  tb /= cnt; ub /= cnt;
  var Sxx = 0, Sxy = 0;
  for (var k2 = 0; k2 < cnt; k2++) {
    var dq = yb[i0 + k2][0] - tb;
    Sxx += dq * dq; Sxy += dq * (u[k2] - ub);
  }
  if (!(Sxx > 1e-9)) return null;
  var w = Sxy / Sxx, ss = 0;
  for (var k3 = 0; k3 < cnt; k3++) {
    var e = u[k3] - (ub + w * (yb[i0 + k3][0] - tb));
    ss += e * e;
  }
  return { tb: tb, th0: ub, w: w, res: Math.sqrt(ss / Math.max(1, cnt - 2)), n: cnt, Sxx: Sxx };
}

function Tracker() { this.tr = null; this.fd = null; this.yb = []; this.sy = 0; this.wa = null; }
Tracker.prototype.reset = function () { this.tr = null; this.yb = []; this.wa = null; };
Tracker.prototype.init = function (ft, x, y, yaw) {
  this.yb = []; this.wa = null;
  var sp = fin(CAM.noise) ? clamp(CAM.noise, 0.001, 0.1) : 0.008;
  var rp = sp * sp, ry = sp * sp;
  var kx = new KF3(x, ft, rp, TT.Q_POS, TT.TAU_POS, rp, TT.POS_P1, TT.POS_P2, false);
  var ky = new KF3(y, ft, rp, TT.Q_POS, TT.TAU_POS, rp, TT.POS_P1, TT.POS_P2, false);
  var ka = TT.YIM_ON
    ? new YawImm(yaw, ft, ry, TT.YIM_Q1, TT.YIM_TAU1, TT.YIM_Q2, TT.YIM_TAU2)
    : new KF3(yaw, ft, ry, TT.Q_YAW, TT.TAU_YAW, ry, TT.YAW_P1, TT.YAW_P2, true);
  kx.theta = ky.theta = TT.THETA_POS;
  this.tr = { t: ft, t0: ft, n: 1, kx: kx, ky: ky, ka: ka };
};
Tracker.prototype.add = function (f) {
  if (!f || !fin(f.t)) return;
  var ft = f.t;
  var x = f.x, y = f.y, yaw = f.yaw;
  var A = Array.isArray(f.armors) ? f.armors : null;
  // —— 四板刚体拟合 ——
  // 关键：四块板按 id·90° 等间隔分布，故 Σu(β)=0，**板心均值本身就是车心**（无偏，噪声降到 8/√n mm）。
  // 不要用"板心 − R·板法向"反推：那会把 R×朝向噪声 一起引进来（8 mm 位置噪声 + R·0.48° ≈ 16 mm），得不偿失。
  // 车体角则用 (板yaw − id·90°) 的圆周平均，这一路只用朝向噪声，与位置通道互不污染。
  var nA = 0, cx = 0, cy = 0, cu = 0, su = 0;
  if (A && A.length) {
    for (var i = 0; i < A.length; i++) {
      var a0 = A[i];
      if (!a0 || !fin(a0.x) || !fin(a0.y)) continue;
      cx += a0.x; cy += a0.y;
      if (fin(a0.yaw)) {
        var bo = a0.yaw - ((a0.id | 0) % 4) * HPI;
        cu += Math.cos(bo); su += Math.sin(bo);
      }
      nA++;
    }
  }
  var rx = null, ry = null, ryaw = null;
  if (nA >= 2) {
    rx = cx / nA; ry = cy / nA;
    if (cu * cu + su * su > 1e-9) ryaw = Math.atan2(su, cu);
  }
  // 自适应定权：若 frames[].x/y 是真值，它与刚体估计之差应≈ σ/√n；明显更大即说明 x/y 自身也带噪声，
  // 此时才提高刚体权重。全程只读判定，不需要知道页面到底噪不噪。
  var trustFrame = true;
  if (rx !== null && fin(x) && fin(y)) {
    var spN = fin(CAM.noise) ? clamp(CAM.noise, 0.001, 0.1) : 0.008;
    var dd = Math.hypot(x - rx, y - ry);
    this.fd = fin(this.fd) ? 0.85 * this.fd + 0.15 * dd : dd;
    trustFrame = !(TT.RIGID_ON && this.fd > TT.RIGID_RATIO * (spN / Math.sqrt(nA)));
  }
  if (rx !== null) {
    var wr = 0;
    if (!fin(x) || !fin(y)) { x = rx; y = ry; wr = 1; }
    else if (TT.RIGID_ON) {
      wr = trustFrame ? 0.2 : (nA / (nA + 1));
      if (wr > TT.RIGID_WMAX) wr = TT.RIGID_WMAX;
      x += wr * (rx - x); y += wr * (ry - y);
    }
    if (TT.RIGID_ON && ryaw !== null) {
      if (!fin(yaw)) yaw = ryaw;
      else {
        var wy = fin(TT.RIGID_WY) ? clamp(TT.RIGID_WY, 0, 1) : 0;
        if (wy > 0) yaw = wrap(yaw + wy * wrap(ryaw - yaw));
      }
    }
  } else if (!fin(x) || !fin(y)) {
    if (A && A.length) {
      x = 0; y = 0;
      for (var i3 = 0; i3 < A.length; i3++) { x += A[i3].x || 0; y += A[i3].y || 0; }
      x /= A.length; y /= A.length;
    } else return;
  }
  if (!fin(yaw)) {
    if (A && A.length && fin(A[0].yaw)) yaw = A[0].yaw - (A[0].id || 0) * HPI; else yaw = 0;
  }
  // —— yaw 观测噪声：不再借用位置噪声（CAM.noise 单位是米），四块板朝向散度本身就是 σ_yaw 的无偏估计 ——
  var rYaw = (fin(TT.RY_YAW) && TT.RY_YAW > 0) ? TT.RY_YAW : 0.025;
  if (A && A.length >= 2 && ryaw !== null) {
    var ssr = 0, cntY = 0;
    for (var i5 = 0; i5 < A.length; i5++) {
      var a5 = A[i5];
      if (!a5 || !fin(a5.yaw)) continue;
      var rr5 = wrap(a5.yaw - ((a5.id | 0) % 4) * HPI - ryaw);
      ssr += rr5 * rr5; cntY++;
    }
    if (cntY >= 2 && TT.RYEST_ON) {
      var sh = Math.sqrt(ssr / (cntY - 1));
      var em = fin(TT.RY_EMA) ? clamp(TT.RY_EMA, 0.02, 1) : 0.2;
      this.sy = this.sy > 0 ? (1 - em) * this.sy + em * sh : sh;
      rYaw = clamp(this.sy, TT.RY_YAW_MIN || 0.006, TT.RY_YAW_MAX || 0.06);
    }
  }
  var tr = this.tr;
  if (!tr) { this.init(ft, x, y, yaw); return; }
  var dt = ft - tr.t;
  if (dt > TT.TRACK_GAP || dt < -0.02) { this.init(ft, x, y, yaw); return; }
  if (dt <= 1e-5) return;
  tr.kx.predict(dt); tr.ky.predict(dt); tr.ka.predict(dt);
  var ex = x - tr.kx.x, ey = y - tr.ky.x;
  if (Math.hypot(ex, ey) > TT.JUMP_GATE) { this.init(ft, x, y, yaw); return; }
  // yaw 通道测量方差：只有在显式开启时才改写（默认保持 v79 的 r，避免把开火门的 σ 弄大）
  if (TT.RYEST_ON || (fin(TT.RY_YAW) && TT.RY_YAW > 0)) {
    if (TT.YIM_ON && tr.ka.m) { tr.ka.m[0].r = rYaw * rYaw; tr.ka.m[1].r = rYaw * rYaw; }
    else tr.ka.r = rYaw * rYaw;
  }
  tr.kx.update(x); tr.ky.update(y); tr.ka.update(yaw);
  tr.t = ft; tr.n++;
  // —— 角速度长窗拟合（只喂观测，不改判据）——
  this.yb.push([ft, yaw]);
  if (this.yb.length > 120) this.yb.shift();
  if (TT.WRATE_ON) {
    var wf = fitYawRate(this.yb, ft, TT.WRATE_WIN || 0.35);
    this.wa = (wf && wf.res <= (TT.WRATE_RES || 2.5) * Math.max(rYaw, 1e-3)) ? wf : null;
  } else this.wa = null;
  if (tr.n > 600) tr.n = 600;
};

// ============================== 掩体 ==============================
function Covers(inf) {
  var fd = (inf && inf.field) || {};
  this.half = fin(fd.half) ? fd.half : 2.5;
  this.h = fin(fd.coverHeight) ? fd.coverHeight : 0.42;
  this.polys = [];
  var raw = Array.isArray(fd.covers) ? fd.covers : [];
  for (var q = 0; q < raw.length; q++) {
    var p0 = raw[q];
    if (!Array.isArray(p0) || p0.length < 3) continue;
    var pts = [];
    for (var i = 0; i < p0.length; i++) { if (Array.isArray(p0[i]) && fin(p0[i][0]) && fin(p0[i][1])) pts.push([p0[i][0], p0[i][1]]); }
    if (pts.length < 3) continue;
    var area = 0;
    for (var a = 0; a < pts.length; a++) { var A = pts[a], B = pts[(a + 1) % pts.length]; area += A[0] * B[1] - B[0] * A[1]; }
    if (area < 0) pts = pts.reverse();
    this.polys.push(pts);
  }
}
Covers.prototype.sdf = function (x, y) {
  var best = this.half - Math.max(Math.abs(x), Math.abs(y));
  for (var q = 0; q < this.polys.length; q++) {
    var pts = this.polys[q], n = pts.length, inside = true, dmin = 1e9;
    for (var i = 0; i < n; i++) {
      var a = pts[i], b = pts[(i + 1) % n];
      var ex = b[0] - a[0], ey = b[1] - a[1], ln = Math.hypot(ex, ey);
      if (ln < 1e-9) continue;
      var nx = -ey / ln, ny = ex / ln;
      var val = (x - a[0]) * nx + (y - a[1]) * ny;
      if (val < -1e-9) inside = false;
      var t = clamp(((x - a[0]) * ex + (y - a[1]) * ey) / (ln * ln), 0, 1);
      var d = Math.hypot(x - (a[0] + t * ex), y - (a[1] + t * ey));
      if (d < dmin) dmin = d;
    }
    if (inside) dmin = -dmin;
    if (dmin < best) best = dmin;
  }
  return best;
};
// 线段 (p0→p1) 是否穿过任一掩体（掩体按 r 膨胀），且穿过处高度 ≤ coverHeight + r
Covers.prototype.blocked = function (x0, y0, z0, x1, y1, z1, r) {
  var Hc = this.h + r;
  var dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
  for (var q = 0; q < this.polys.length; q++) {
    var pts = this.polys[q], n = pts.length, lo = 0, hi = 1, out = false;
    for (var i = 0; i < n; i++) {
      var a = pts[i], b = pts[(i + 1) % n];
      var ex = b[0] - a[0], ey = b[1] - a[1], ln = Math.hypot(ex, ey);
      if (ln < 1e-9) continue;
      var nx = -ey / ln, ny = ex / ln;
      var al = nx * (x0 - a[0]) + ny * (y0 - a[1]) + r;
      var be = nx * dx + ny * dy;
      if (Math.abs(be) < 1e-12) { if (al < 0) { out = true; break; } continue; }
      var t = -al / be;
      if (be > 0) { if (t > lo) lo = t; } else { if (t < hi) hi = t; }
      if (lo > hi) { out = true; break; }
    }
    if (out) continue;
    if (hi < 0 || lo > 1) continue;
    lo = Math.max(lo, 0); hi = Math.min(hi, 1);
    if (lo > hi) continue;
    var za = z0 + dz * lo, zb = z0 + dz * hi;
    if (Math.min(za, zb) <= Hc) return true;
  }
  return false;
};
