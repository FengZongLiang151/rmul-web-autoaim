// aim_gate_check.mjs — 复现 rmul 网页自瞄里那两个"量纲级"结论（纯算术，不含自瞄代码）
//
// 为什么单独拿这个出来：自瞄代码本身换一份页面/换一次更新就可能失效，但这两个结论是
// 关于"角度 vs 距离"和"时间偏置 × 切向速度"的物理事实，跟具体实现无关，值得单独传播。
//
// 用法：node aim_gate_check.mjs
//
// 结论一（σ 是角度，容差是长度）：
//   开火门一般写成   ey + k·σ ≤ tol
//   ey / σ 是角度量(rad)，tol 却是"装甲板半宽折算成的角度"，∝ 1/距离。
//   于是 k·σ 是一条水平线，tol 是一条双曲线，两者必然相交；交点之外不等式永不成立，
//   目标瞄得再准也一发不打 —— 而且不会报错，表现为"脚本在自旋的敌人面前干看着"。
//
// 结论二（固定时间偏置 × 切向速度 = 固定脱靶距离）：
//   时间偏置 Δt 造成的脱靶 = v_tangential · Δt。
//   自旋的切向速度只有 ω·R（R≈0.275 m，8 rad/s → 2.2 m/s），10 ms 只差 2.2 cm；
//   而 5.2 m/s 的平动 10 ms 就是 5.2 cm —— 已经接近半块板的宽度。
//   这就是"同样的偏置，只在快平动科目上暴露"的定量原因。

// ---- 页面官方默认常量 ----
const P = {
  armorW: 0.135,      // 装甲板宽 m
  armorH: 0.125,      // 装甲板高 m
  armorR: 0.275,      // 板心到车心的半径 m
  ballR: 0.0085,      // 弹丸半径 m
  fireKY: 0.88,       // 容差折算系数（宽）
  fireKP: 0.88,       // 容差折算系数（高）
  faceFloor: 0.25,    // face 下限（避免完全侧对时容差为 0）
  tolFloor: 0.004,    // 容差下限 rad
  sigmaAng: 0.029,    // 到达时刻的 1σ 角度不确定度 rad（自旋方差外推得到的量级）
  heatLimit: 80,
  heatPerShot: 10,
  cooling: 12,        // 热/秒
};

const r3 = (v) => Math.round(v * 1000) / 1000;

// 水平方向容差（角度）：与距离成反比
function tolY(dist, face) {
  const f = Math.max(P.faceFloor, face);
  return Math.max(P.tolFloor, P.fireKY * (P.armorW * 0.5 * f + P.ballR) / dist);
}

// 给定 σ 余量系数 k 和板面朝向 face，求"k·σ 恰好等于容差"的临界距离
function crossDist(k, face, sigma = P.sigmaAng) {
  const num = P.fireKY * (P.armorW * 0.5 * Math.max(P.faceFloor, face) + P.ballR);
  const den = k * sigma;
  return den > 1e-9 ? num / den : Infinity;
}

console.log('== 结论一：σ 余量 vs 容差，交叉点在哪 ==');
console.log('σ =', P.sigmaAng, 'rad   (k·σ 是水平线，tol 是双曲线)');
console.log('');
console.log('  face   k=0.50 交点   k=0.35 交点   k=0.30 交点');
for (const face of [1.0, 0.9, 0.85, 0.7, 0.6, 0.4]) {
  const a = crossDist(0.50, face), b = crossDist(0.35, face), c = crossDist(0.30, face);
  console.log(
    '  ' + face.toFixed(2).padEnd(6) +
    (isFinite(a) ? a.toFixed(2) + ' m' : '   —  ').padEnd(14) +
    (isFinite(b) ? b.toFixed(2) + ' m' : '   —  ').padEnd(14) +
    (isFinite(c) ? c.toFixed(2) + ' m' : '   —  ')
  );
}
console.log('');
console.log('读法：交点以外，即使 ey = 0（瞄得完美）也无法满足不等式 → 永久不开火。');
console.log('实测的 4.2 m 就落在 face≈0.85~0.9 这一行；把 k 从 0.5 放到 0.35，');
console.log('该行交点被推到 6 m 以外，5 m 科目才从"0 发"变成"82 发 66 中"。');
console.log('');

console.log('== 若把 k·σ 直接压到 0（对齐"看见就开火"）会损失什么 ==');
console.log('  那只剩 tol 兜底：5 m 处的角度容差只剩', r3(tolY(5, 1)), 'rad =', r3(tolY(5, 1) * 1000), 'mrad，');
console.log('  已接近 σ 本身的量级 → 开火量上去了，命中率反而掉（实测该方向 25 发 8 中）。');
console.log('  σ 项在替"预测置信度"把关，不能当成纯粹的保守度砍掉。');
console.log('');

console.log('== 结论二：时间偏置 Δt × 切向速度 = 脱靶距离 ==');
const halfW = P.armorW * 0.5 + P.ballR;
console.log('装甲板半宽 + 弹丸半径 =', r3(halfW * 100), 'cm（横向命中窗口的一半）');
console.log('');
console.log('  目标运动              v_t (m/s)   Δt=10ms   Δt=20ms');
const cases = [
  ['自旋 8 rad/s', 8 * P.armorR],
  ['自旋 6 rad/s', 6 * P.armorR],
  ['平动 3.5 m/s', 3.5],
  ['平动 5.2 m/s', 5.2],
  ['平动 7.0 m/s', 7.0],
];
for (const [name, vt] of cases) {
  console.log(
    '  ' + name.padEnd(22) + vt.toFixed(2).padEnd(10) +
    (vt * 0.010 * 100).toFixed(1).padStart(6) + ' cm' +
    (vt * 0.020 * 100).toFixed(1).padStart(9) + ' cm'
  );
}
console.log('');
console.log('读法：命中窗口半宽', r3(halfW * 100), 'cm。自旋在 20 ms 偏置下也只差', (8 * P.armorR * 0.02 * 100).toFixed(1), 'cm，');
console.log('而 5.2 m/s 平动 10 ms 就吃掉', (5.2 * 0.01 * 100).toFixed(1), 'cm —— 同一个偏置，一边无感一边致命。');
console.log('所以"整链前移 10~20 ms"在自旋科目上看不出差别，在 strafe 上从 0% 变 87%。');
console.log('');

console.log('== 附带：热量预算 ==');
const burst = Math.floor(P.heatLimit / P.heatPerShot);
const sustained = P.cooling / P.heatPerShot;
console.log('  一局热量上限', P.heatLimit, '，单发', P.heatPerShot, '→ 满热连发', burst, '发');
console.log('  冷却', P.cooling, '/s → 持续开火上限', r3(sustained), '发/秒');
console.log('  结论：开火量是硬预算，"多开火"必然挤压后面的开火窗口 —— 任何"用开火量换命中率"的改动都不划算。');
