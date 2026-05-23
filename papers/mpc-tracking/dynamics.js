// Paper-2 reference trajectory, constraints, and quadrotor dynamics.
// Based on "MPC-Based Trajectory Tracking for a Quadrotor UAV with
// Uniform Semi-Global Asymptotic Stability Guarantees".

const MPC_G = 9.81;
const MPC_E3 = [0, 0, 1];
const MPC_D = [0.2, 0.2, 0.2];
const MPC_J = [0.0159, 0.0150, 0.0297];
const MPC_J_INV = [1 / MPC_J[0], 1 / MPC_J[1], 1 / MPC_J[2]];
const MPC_T_MAX = 25;
const MPC_REF_PERIOD = 2 * Math.PI;

const MPC_DEFAULT_PARAMS = {
    simDt: 0.01,
    mpcDt: 0.05,
    horizon: 25,
    mpcIterations: 20,
    terminalTheta: 1.1,
    positionWeight: 10,
    velocityWeight: 4,
    muWeight: 0.2,
    etaWeight: 0.05,
    gammaScale: 0.1,
    k_R: 1.5,
    k_w: 0.2,
    k_theta: 10,
    thetaSetDeg: 162,
    epsConstraint: 0.01
};

window.refPos = refPos;
window.refVel = refVel;
window.refAcc = refAcc;
window.refJerk = refJerk;
window.refSnap = refSnap;
window.MPC_DEFAULT_PARAMS = MPC_DEFAULT_PARAMS;
window.MPC_T_MAX = MPC_T_MAX;
window.MPC_REF_PERIOD = MPC_REF_PERIOD;

function refPos(t) {
    return [3 * Math.sin(2 * t), 3 * Math.cos(2 * t), 8 + 4 * Math.cos(t)];
}

function refVel(t) {
    return [6 * Math.cos(2 * t), -6 * Math.sin(2 * t), -4 * Math.sin(t)];
}

function refAcc(t) {
    return [-12 * Math.sin(2 * t), -12 * Math.cos(2 * t), -4 * Math.cos(t)];
}

function refJerk(t) {
    return [-24 * Math.cos(2 * t), 24 * Math.sin(2 * t), 4 * Math.sin(t)];
}

function refSnap(t) {
    return [48 * Math.sin(2 * t), 48 * Math.cos(2 * t), 4 * Math.cos(t)];
}

function refYaw(t) {
    return {
        yaw: 0.5 * t,
        dyaw: 0.5,
        ddyaw: 0
    };
}

function dragMul(v) {
    return [MPC_D[0] * v[0], MPC_D[1] * v[1], MPC_D[2] * v[2]];
}

function inertiaMul(w) {
    return [MPC_J[0] * w[0], MPC_J[1] * w[1], MPC_J[2] * w[2]];
}

function inertiaInvMul(v) {
    return [MPC_J_INV[0] * v[0], MPC_J_INV[1] * v[1], MPC_J_INV[2] * v[2]];
}

function thrustVectorWithoutMu(t) {
    const dr = refVel(t);
    const ddr = refAcc(t);
    const ddrPlusDrag = add3(ddr, dragMul(dr));
    return sub3(scale3(MPC_E3, MPC_G), ddrPlusDrag);
}

function admissibleBound(t, params = MPC_DEFAULT_PARAMS) {
    const dr = refVel(t);
    const ddr = refAcc(t);
    const b1 = MPC_G - MPC_D[2] * dr[2] - ddr[2] - params.epsConstraint;
    const b2 = MPC_T_MAX - norm3(thrustVectorWithoutMu(t));
    return Math.max(0.02, Math.min(b1, b2));
}

function componentBound(t, params = MPC_DEFAULT_PARAMS) {
    return admissibleBound(t, params) / Math.sqrt(3);
}

function boundSequence(t, params = MPC_DEFAULT_PARAMS) {
    const bounds = [];
    const h = params.mpcDt;
    for (let k = 0; k < params.horizon; k++) {
        const t0 = t + k * h;
        const samples = [
            componentBound(t0, params),
            componentBound(t0 + 0.5 * h, params),
            componentBound(t0 + h, params)
        ];
        bounds.push(Math.max(0.02, Math.min(...samples)));
    }
    return bounds;
}

function scanTrajectoryStats(params = MPC_DEFAULT_PARAMS) {
    const samples = 1600;
    let delta = Infinity;
    let maxAcc = 0;
    let maxJerk = 0;
    for (let i = 0; i <= samples; i++) {
        const t = (MPC_REF_PERIOD * i) / samples;
        delta = Math.min(delta, componentBound(t, params));
        maxAcc = Math.max(maxAcc, norm3(refAcc(t)));
        maxJerk = Math.max(maxJerk, norm3(refJerk(t)));
    }
    return { delta, maxAcc, maxJerk };
}

function computeOuterLoopScale(params = MPC_DEFAULT_PARAMS) {
    const stats = scanTrajectoryStats(params);
    const dMax = Math.max(...MPC_D);
    const lBar = Math.max(1e-6, (dMax * stats.maxAcc + stats.maxJerk) / Math.sqrt(3));
    const gammaUpper = stats.delta / lBar;
    const gammaScale = Math.max(0.02, Math.min(0.95, params.gammaScale));
    const gamma = Math.max(1e-4, gammaScale * gammaUpper);
    const beta = stats.delta / (stats.delta + lBar * params.mpcDt);
    const expTerm = Math.exp(-params.mpcDt / gamma);
    const alphaUpper = (beta - expTerm) / Math.max(1e-9, 1 - expTerm);
    const alpha = Math.max(0.02, Math.min(0.98, alphaUpper));
    return {
        delta: stats.delta,
        lBar,
        gammaUpper,
        gamma,
        beta,
        alpha,
        alphaUpper
    };
}

function makeDefaultInitialState(params = MPC_DEFAULT_PARAMS) {
    const scale = computeOuterLoopScale(params);
    const zero = [0, 0, 0];
    const attitude = desiredAttitude(0, zero, zero, zero, params, scale);
    const flip = rotX(Math.PI);
    const R0 = mat3Mul(attitude.Rd, flip);
    return {
        p: [-3, -2, 0],
        v: [0, 0, 0],
        Q: rotToQuat(R0),
        w: [0, 0, 0],
        mu: [0, 0, 0],
        eta: [0, 0, 0],
        theta: 0,
        flipBiasDeg: 0
    };
}

function dynamicsFlow(t, state, uMpc, controllerType, params, scale) {
    const ctrl = computeAttitudeControl(t, state, uMpc, controllerType, params, scale);
    const R = quatToRot(state.Q);
    const Re3 = mat3MulVec(R, MPC_E3);
    const pdot = [...state.v];
    const vdot = sub3(scale3(MPC_E3, MPC_G), add3(scale3(Re3, ctrl.thrust), dragMul(state.v)));
    const Qdot = quatKinematics(state.Q, state.w);
    const crossTerm = cross3(state.w, inertiaMul(state.w));
    const wdot = inertiaInvMul(sub3(ctrl.tau, crossTerm));
    const mudot = scale3(sub3(scale3(state.eta, scale.alpha), state.mu), 1 / scale.gamma);
    const etadot = scale3(sub3(scale3(uMpc, scale.alpha), state.eta), 1 / scale.gamma);
    return {
        p: pdot,
        v: vdot,
        Q: Qdot,
        w: wdot,
        mu: mudot,
        eta: etadot,
        theta: ctrl.thetaDot
    };
}

function sanitizeState(state, fallback) {
    const base = fallback || makeDefaultInitialState();
    const vec = (value, alt) => {
        const src = Array.isArray(value) ? value : alt;
        return [0, 1, 2].map((i) => Number.isFinite(Number(src[i])) ? Number(src[i]) : alt[i]);
    };
    const q = Array.isArray(state?.Q) ? state.Q : base.Q;
    return {
        p: vec(state?.p, base.p),
        v: vec(state?.v, base.v),
        Q: quatNormalize(q),
        w: vec(state?.w, base.w),
        mu: vec(state?.mu, base.mu),
        eta: vec(state?.eta, base.eta),
        theta: Number.isFinite(Number(state?.theta)) ? Number(state.theta) : base.theta,
        flipBiasDeg: Number.isFinite(Number(state?.flipBiasDeg)) ? Number(state.flipBiasDeg) : (base.flipBiasDeg || 0)
    };
}
