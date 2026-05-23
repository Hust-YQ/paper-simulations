// Three attitude controllers for quadrotor trajectory tracking
// 1. Non-hybrid: standard continuous quaternion feedback (h fixed = 1)
// 2. Hybrid: with discrete switching variable h in {-1, 1}
// 3. Smooth-hybrid: continuous h_hat tracks switching variable h

// ---- Default Parameters (from paper) ----
const DEFAULT_PARAMS = {
    Kp: [3, 3, 5],
    kv: 3,
    kq: 30,
    K_Omega: [10, 10, 10],
    kh: 500,
    delta: 0.1,
};

// ---- Bounded function (Eq. 7): sigma(x) = x / sqrt(1 + xTx) ----
function sigma(x) {
    var n = Math.sqrt(1 + dot3(x, x));
    return [x[0]/n, x[1]/n, x[2]/n];
}

// ---- Position Controller (Eq. 6): mu_d = r_ddot - Kp*sigma(p_tilde) - kv*sigma(v_tilde) ----
function positionControl(t, state, params) {
    var r = refPos(t);
    var rd = refVel(t);
    var rdd = refAcc(t);
    var pt = state.p;
    var vt = state.v;
    // Tracking errors
    var ep = [pt[0]-r[0], pt[1]-r[1], pt[2]-r[2]];
    var ev = [vt[0]-rd[0], vt[1]-rd[1], vt[2]-rd[2]];
    // Bounded PD
    var sig_ep = sigma(ep);
    var sig_ev = sigma(ev);
    var mu_d = [rdd[0], rdd[1], rdd[2]];
    mu_d[0] -= params.Kp[0] * sig_ep[0] + params.kv * sig_ev[0];
    mu_d[1] -= params.Kp[1] * sig_ep[1] + params.kv * sig_ev[1];
    mu_d[2] -= params.Kp[2] * sig_ep[2] + params.kv * sig_ev[2];

    return { mu_d: mu_d, ep: ep, ev: ev };
}

// ---- Attitude Extraction (Lemma 1, Eq. 10) ----
function extractAttitude(mu_d) {
    var beta = [-mu_d[0], -mu_d[1], G - mu_d[2]]; // g*e3 - mu_d
    var uT = norm3(beta);
    if (uT < 1e-6) return { uT: G, Qd: [1, 0, 0, 0], nu: [0, 0, 1] };
    var eta = [beta[0]/uT, beta[1]/uT, beta[2]/uT];
    var qd0 = Math.sqrt(Math.max(0, (1 + eta[2]) / 2));
    var qd;
    if (qd0 < 1e-6) {
        qd = [eta[1], -eta[0], 0];
        var nq = Math.sqrt(qd[0]*qd[0] + qd[1]*qd[1]);
        if (nq > 1e-6) { qd[0] /= nq; qd[1] /= nq; }
        return { uT: uT, Qd: quatNormalize([0, qd[0], qd[1], qd[2]]), nu: eta };
    }
    qd = [-eta[1]/(2*qd0), eta[0]/(2*qd0), 0];
    return { uT: uT, Qd: [qd0, qd[0], qd[1], qd[2]], nu: eta };
}

function resetOmegadMemory() {}

// Compute Omega_d from Q_d using central finite differences
// Called inside computeControl - uses fixed epsilon independent of RK4 timing
function computeOmegadCentral(t, state, params, controllerType) {
    var eps = 0.01; // 10x integration step, large enough for stable FD

    // Q_d at t+eps
    var pc_fwd = positionControl(t + eps, state, params);
    var att_fwd = extractAttitude(pc_fwd.mu_d);

    // Q_d at t-eps
    var pc_bwd = positionControl(t - eps, state, params);
    var att_bwd = extractAttitude(pc_bwd.mu_d);

    // Central difference: Q_dot ≈ (Q_fwd - Q_bwd) / (2*eps)
    // NOTE: we don't use quatInverse because we compute the FINITE DIFFERENCE
    // of Q_d first, then extract Omega_d via quaternion kinematics
    var Q_dot = [
        (att_fwd.Qd[0] - att_bwd.Qd[0]) / (2*eps),
        (att_fwd.Qd[1] - att_bwd.Qd[1]) / (2*eps),
        (att_fwd.Qd[2] - att_bwd.Qd[2]) / (2*eps),
        (att_fwd.Qd[3] - att_bwd.Qd[3]) / (2*eps)
    ];

    // Omega_d = 2 * vec(Q_d^{-1} * Q_dot) where Q_d = att.Qd at time t
    // But we don't have Q_d at t here - use the average of fwd and bwd
    var Qd_avg = quatNormalize([
        (att_fwd.Qd[0] + att_bwd.Qd[0]) / 2,
        (att_fwd.Qd[1] + att_bwd.Qd[1]) / 2,
        (att_fwd.Qd[2] + att_bwd.Qd[2]) / 2,
        (att_fwd.Qd[3] + att_bwd.Qd[3]) / 2
    ]);
    var Qd_inv = quatInverse(Qd_avg);
    var tmp = quatMultiply(Qd_inv, Q_dot);
    return [2*tmp[1], 2*tmp[2], 2*tmp[3]];
}

function diagMul(d, v) {
    return [d[0]*v[0], d[1]*v[1], d[2]*v[2]];
}

function diagInvMul(d, v) {
    return [v[0]/d[0], v[1]/d[1], v[2]/d[2]];
}

function mat3Mul(A, B) {
    return [
        A[0]*B[0] + A[1]*B[3] + A[2]*B[6],
        A[0]*B[1] + A[1]*B[4] + A[2]*B[7],
        A[0]*B[2] + A[1]*B[5] + A[2]*B[8],
        A[3]*B[0] + A[4]*B[3] + A[5]*B[6],
        A[3]*B[1] + A[4]*B[4] + A[5]*B[7],
        A[3]*B[2] + A[4]*B[5] + A[5]*B[8],
        A[6]*B[0] + A[7]*B[3] + A[8]*B[6],
        A[6]*B[1] + A[7]*B[4] + A[8]*B[7],
        A[6]*B[2] + A[7]*B[5] + A[8]*B[8]
    ];
}

function mat3Add(A, B) {
    var out = [];
    for (var i = 0; i < 9; i++) out[i] = A[i] + B[i];
    return out;
}

function mat3Scale(M, s) {
    var out = [];
    for (var i = 0; i < 9; i++) out[i] = M[i] * s;
    return out;
}

function mat3TransposeMulVec(M, v) {
    return [
        M[0]*v[0] + M[3]*v[1] + M[6]*v[2],
        M[1]*v[0] + M[4]*v[1] + M[7]*v[2],
        M[2]*v[0] + M[5]*v[1] + M[8]*v[2]
    ];
}

function dSigmaMul(x, y) {
    var s2 = 1 + dot3(x, x);
    var s = Math.sqrt(s2);
    var xdty = dot3(x, y);
    var s3 = s2 * s;
    return [
        y[0]/s - x[0]*xdty/s3,
        y[1]/s - x[1]*xdty/s3,
        y[2]/s - x[2]*xdty/s3
    ];
}

function d2SigmaMul(x, xdot, y) {
    var s2 = 1 + dot3(x, x);
    var s = Math.sqrt(s2);
    var s3 = s2 * s;
    var s5 = s3 * s2;
    var a = dot3(x, xdot);
    var b = dot3(x, y);
    var c = dot3(xdot, y);
    return [
        -y[0]*a/s3 - xdot[0]*b/s3 - x[0]*c/s3 + 3*x[0]*b*a/s5,
        -y[1]*a/s3 - xdot[1]*b/s3 - x[1]*c/s3 + 3*x[1]*b*a/s5,
        -y[2]*a/s3 - xdot[2]*b/s3 - x[2]*c/s3 + 3*x[2]*b*a/s5
    ];
}

function desiredQuatDerivatives(Qd, nu, nuDot, nuDDot) {
    var q0 = Math.max(Qd[0], 1e-6);
    var c = cross3(E3, nu);
    var cDot = cross3(E3, nuDot);
    var cDDot = cross3(E3, nuDDot);
    var q0Dot = nuDot[2] / (4 * q0);
    var q0DDot = nuDDot[2] / (4 * q0) - (nuDot[2] * q0Dot) / (4 * q0 * q0);
    var a = 1 / (2 * q0);
    var aDot = -q0Dot / (2 * q0 * q0);
    var aDDot = q0Dot*q0Dot/(q0*q0*q0) - q0DDot/(2*q0*q0);
    var qDot = add3(scale3(cDot, a), scale3(c, aDot));
    var qDDot = add3(add3(scale3(cDDot, a), scale3(cDot, 2*aDot)), scale3(c, aDDot));
    var QdDot = [q0Dot, qDot[0], qDot[1], qDot[2]];
    var QdDDot = [q0DDot, qDDot[0], qDDot[1], qDDot[2]];
    var qInv = quatInverse(Qd);
    var omegaQ = quatMultiply(qInv, QdDot);
    var omegaDotQ = quatMultiply(qInv, QdDDot);
    return {
        Omegad: [2*omegaQ[1], 2*omegaQ[2], 2*omegaQ[3]],
        OmegadDot: [2*omegaDotQ[1], 2*omegaDotQ[2], 2*omegaDotQ[3]]
    };
}

function nuSecondDerivative(nu, nuDot, muDot, muDDot, uT) {
    var safeUT = Math.max(uT, 1e-6);
    var pDotMuDot = add3(
        scale3(nuDot, dot3(nu, muDot)),
        scale3(nu, dot3(nuDot, muDot))
    );
    var pMuDDot = mat3MulVec(skew3(nu), cross3(nu, muDDot));
    var pMuDot = scale3(nuDot, safeUT);
    return add3(
        add3(scale3(pDotMuDot, 1 / safeUT), scale3(pMuDDot, 1 / safeUT)),
        scale3(pMuDot, dot3(nu, muDot) / (safeUT * safeUT))
    );
}

function computeFeedforwardTerms(t, state, params, pc, att, Q_tilde_n, q_tilde0, q_tilde) {
    var uT = att.uT;
    var Qd = att.Qd;
    var nu = att.nu;
    var R_Q = quatToRot(state.Q);
    var R_QT = quatToRot(quatInverse(state.Q));
    var Re3 = mat3MulVec(R_Q, E3);
    var actualAccel = [-uT*Re3[0], -uT*Re3[1], G - uT*Re3[2]];
    var evDot = sub3(actualAccel, refAcc(t));

    var muDot = refJerk(t);
    muDot = sub3(muDot, diagMul(params.Kp, dSigmaMul(pc.ep, pc.ev)));
    muDot = sub3(muDot, scale3(dSigmaMul(pc.ev, evDot), params.kv));

    var uTDot = -dot3(nu, muDot);
    var nuDot = scale3(mat3MulVec(skew3(nu), cross3(nu, muDot)), 1 / Math.max(uT, 1e-6));
    var kinFirst = desiredQuatDerivatives(Qd, nu, nuDot, [0, 0, 0]);
    var Omegad = kinFirst.Omegad;

    var R_Qt = quatToRot(quatInverse(Q_tilde_n));
    var RtOmegad = mat3MulVec(R_Qt, Omegad);
    var Omega_tilde = sub3(state.Omega, RtOmegad);
    var q_tilde_dot_q = quatKinematics(Q_tilde_n, Omega_tilde);
    var q_tilde_dot = [q_tilde_dot_q[1], q_tilde_dot_q[2], q_tilde_dot_q[3]];
    var q_bar = [-q_tilde[1], q_tilde[0], q_tilde0];
    var q_bar_dot = [-q_tilde_dot[1], q_tilde_dot[0], q_tilde_dot_q[0]];

    var W1 = mat3Scale(mat3Mul(skew3(q_bar), R_QT), -2 * uT);
    var omegaSkew = skew3(state.Omega);
    var W1Dot = mat3Add(
        mat3Scale(mat3Mul(skew3(q_bar), R_QT), -2 * uTDot),
        mat3Scale(mat3Mul(mat3Add(skew3(q_bar_dot), mat3Scale(mat3Mul(skew3(q_bar), omegaSkew), -1)), R_QT), -2 * uT)
    );

    var muTildeDot = add3(
        mat3TransposeMulVec(W1Dot, q_tilde),
        mat3TransposeMulVec(W1, q_tilde_dot)
    );
    var evDDot = add3(sub3(muDot, refJerk(t)), muTildeDot);

    var muDDot = refSnap(t);
    muDDot = sub3(muDDot, diagMul(params.Kp, d2SigmaMul(pc.ep, pc.ev, pc.ev)));
    muDDot = sub3(muDDot, diagMul(params.Kp, dSigmaMul(pc.ep, evDot)));
    muDDot = sub3(muDDot, scale3(d2SigmaMul(pc.ev, evDot, evDot), params.kv));
    muDDot = sub3(muDDot, scale3(dSigmaMul(pc.ev, evDDot), params.kv));

    var nuDDot = nuSecondDerivative(nu, nuDot, muDot, muDDot, uT);
    var kin = desiredQuatDerivatives(Qd, nu, nuDot, nuDDot);
    Omegad = kin.Omegad;
    RtOmegad = mat3MulVec(R_Qt, Omegad);
    Omega_tilde = sub3(state.Omega, RtOmegad);

    q_tilde_dot_q = quatKinematics(Q_tilde_n, Omega_tilde);
    q_tilde_dot = [q_tilde_dot_q[1], q_tilde_dot_q[2], q_tilde_dot_q[3]];
    q_bar_dot = [-q_tilde_dot[1], q_tilde_dot[0], q_tilde_dot_q[0]];
    W1Dot = mat3Add(
        mat3Scale(mat3Mul(skew3(q_bar), R_QT), -2 * uTDot),
        mat3Scale(mat3Mul(mat3Add(skew3(q_bar_dot), mat3Scale(mat3Mul(skew3(q_bar), omegaSkew), -1)), R_QT), -2 * uT)
    );

    var KpInvEv = diagInvMul(params.Kp, pc.ev);
    var KpInvEvDot = diagInvMul(params.Kp, evDot);
    var beta = scale3(mat3MulVec(W1, KpInvEv), -1 / params.kq);
    var betaDot = scale3(add3(
        mat3MulVec(W1Dot, KpInvEv),
        mat3MulVec(W1, KpInvEvDot)
    ), -1 / params.kq);

    var JOmega = diagMul(J_DIAG, state.Omega);
    var Sigma = add3(
        scale3(cross3(state.Omega, JOmega), -1),
        sub3(
            diagMul(J_DIAG, cross3(state.Omega, RtOmegad)),
            diagMul(J_DIAG, mat3MulVec(R_Qt, kin.OmegadDot))
        )
    );

    return {
        Omegad: Omegad,
        OmegadDot: kin.OmegadDot,
        Omegad_tilde: Omega_tilde,
        Sigma: Sigma,
        beta: beta,
        betaDot: betaDot,
        evDot: evDot,
        muDot: muDot,
        nuDot: nuDot
    };
}

// ---- Main Controller Function ----
function computeControl(t, state, params, controllerType) {
    // 1. Position control
    var pc = positionControl(t, state, params);
    var mu_d = pc.mu_d, ep = pc.ep, ev = pc.ev;

    // 2. Attitude extraction
    var att = extractAttitude(mu_d);
    var uT = att.uT, Qd = att.Qd;

    // 3. Attitude tracking errors
    var Qd_inv = quatInverse(Qd);
    var Q_tilde = quatMultiply(Qd_inv, state.Q);
    var Q_tilde_n = quatNormalize(Q_tilde);
    var q_tilde0 = Q_tilde_n[0];
    var q_tilde = [Q_tilde_n[1], Q_tilde_n[2], Q_tilde_n[3]];

    // 4. Feedforward terms from Eq. (14), (16), (17), and Appendix (36)-(40).
    var ff = computeFeedforwardTerms(t, state, params, pc, att, Q_tilde_n, q_tilde0, q_tilde);
    var Omegad = ff.Omegad;
    var Omegad_tilde = ff.Omegad_tilde;
    var Sigma = ff.Sigma;
    var beta = ff.beta;
    var betaDot = ff.betaDot;

    // 5. Attitude controller torque (Eq. 16 and Eq. 29)
    var h = (state.h != null) ? state.h : 1;
    var h_hat = (state.h_hat != null) ? state.h_hat : h;

    var h_eff;
    if (controllerType === 'nonhybrid') {
        h_eff = 1;
    } else if (controllerType === 'smooth') {
        h_eff = h_hat;
    } else {
        h_eff = h;
    }

    var tau = [
        -h_eff * params.kq * q_tilde[0] - params.K_Omega[0] * Omegad_tilde[0] + h_eff * params.K_Omega[0] * beta[0] - Sigma[0] + h_eff * J_DIAG[0] * betaDot[0],
        -h_eff * params.kq * q_tilde[1] - params.K_Omega[1] * Omegad_tilde[1] + h_eff * params.K_Omega[1] * beta[1] - Sigma[1] + h_eff * J_DIAG[1] * betaDot[1],
        -h_eff * params.kq * q_tilde[2] - params.K_Omega[2] * Omegad_tilde[2] + h_eff * params.K_Omega[2] * beta[2] - Sigma[2] + h_eff * J_DIAG[2] * betaDot[2]
    ];

    // 6. Smooth hybrid: dh_hat/dt (Eq. 29)
    var hdot_hat = 0;
    if (controllerType === 'smooth') {
        var h_tilde = h - h_hat;
        var barOmega = sub3(Omegad_tilde, scale3(beta, h));
        var smoothInner = add3(
            add3(scale3(q_tilde, -params.kq), diagMul(params.K_Omega, beta)),
            diagMul(J_DIAG, betaDot)
        );
        hdot_hat = params.kh * h_tilde - dot3(barOmega, smoothInner);
    }

    // 7. Diagnostics
    var posErr = norm3(ep);

    return {
        uT: uT, tau: tau, hdot_hat: hdot_hat,
        Qd: Qd, Q_tilde: Q_tilde_n,
        Omegad_tilde: Omegad_tilde,
        ep: ep, ev: ev, posErr: posErr,
        q_tilde0: q_tilde0, q_tilde: q_tilde,
        h: h, h_hat: h_hat, Omegad: Omegad,
        OmegadDot: ff.OmegadDot,
        beta: beta, betaDot: betaDot,
        zeta: beta,
        Sigma: Sigma,
        evDot: ff.evDot
    };
}

// ---- Jump set detection (Eq. 16 and Eq. 29) ----
function inJumpSet(state, params, controllerType) {
    var Q_tilde = state._Q_tilde || [1, 0, 0, 0];
    var q_tilde0 = Q_tilde[0];
    var h = (state.h != null) ? state.h : 1;
    var Omega_tilde = state._Omegad_tilde || [0, 0, 0];
    var beta = state._beta || (state._diag && state._diag.beta) || [0, 0, 0];

    var energy =
        J_DIAG[0] * (beta[0]*beta[0] + Omega_tilde[0]*Omega_tilde[0]) +
        J_DIAG[1] * (beta[1]*beta[1] + Omega_tilde[1]*Omega_tilde[1]) +
        J_DIAG[2] * (beta[2]*beta[2] + Omega_tilde[2]*Omega_tilde[2]);

    if (controllerType === 'smooth') {
        var hHat = (state.h_hat != null) ? state.h_hat : h;
        energy += 2 * Math.abs(hHat);
    }

    return (h * q_tilde0 <= -params.delta) && (energy <= 2 * params.kq * params.delta);
}

// ---- Jump map: h^+ = sgn(q0_tilde) ----
function applyJump(state) {
    var Q_tilde = state._Q_tilde || [1, 0, 0, 0];
    var q_tilde0 = Q_tilde[0];
    var newH = q_tilde0 >= 0 ? 1 : -1;
    var newState = {};
    var keys = Object.keys(state);
    for (var i = 0; i < keys.length; i++) {
        newState[keys[i]] = state[keys[i]];
    }
    newState.h = newH;
    return newState;
}
