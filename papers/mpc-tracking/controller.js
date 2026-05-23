// Desired attitude extraction and SO(3) attitude controllers.

function eye3() {
    return [1, 0, 0, 0, 1, 0, 0, 0, 1];
}

function mat3Add(A, B) {
    return A.map((v, i) => v + B[i]);
}

function mat3Sub(A, B) {
    return A.map((v, i) => v - B[i]);
}

function mat3Scale(A, s) {
    return A.map((v) => v * s);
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

function mat3Transpose(A) {
    return [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];
}

function mat3TransposeMul(A, B) {
    return mat3Mul(mat3Transpose(A), B);
}

function outer3(a, b) {
    return [
        a[0]*b[0], a[0]*b[1], a[0]*b[2],
        a[1]*b[0], a[1]*b[1], a[1]*b[2],
        a[2]*b[0], a[2]*b[1], a[2]*b[2]
    ];
}

function mat3FromColumns(c1, c2, c3) {
    return [
        c1[0], c2[0], c3[0],
        c1[1], c2[1], c3[1],
        c1[2], c2[2], c3[2]
    ];
}

function mat3Trace(A) {
    return A[0] + A[4] + A[8];
}

function mat3Diag(a, b, c) {
    return [a, 0, 0, 0, b, 0, 0, 0, c];
}

function invSkew(M) {
    return [
        0.5 * (M[7] - M[5]),
        0.5 * (M[2] - M[6]),
        0.5 * (M[3] - M[1])
    ];
}

function psiSO3(P) {
    return [
        0.5 * (P[7] - P[5]),
        0.5 * (P[2] - P[6]),
        0.5 * (P[3] - P[1])
    ];
}

function rotAxisAngle(theta, u) {
    const ux = normalize3(u);
    const K = skew3(ux);
    const K2 = mat3Mul(K, K);
    return mat3Add(mat3Add(eye3(), mat3Scale(K, Math.sin(theta))), mat3Scale(K2, 1 - Math.cos(theta)));
}

function rotX(theta) {
    const c = Math.cos(theta);
    const s = Math.sin(theta);
    return [1, 0, 0, 0, c, -s, 0, s, c];
}

function rotToQuat(R) {
    const tr = mat3Trace(R);
    let q;
    if (tr > 0) {
        const s = Math.sqrt(tr + 1) * 2;
        q = [0.25 * s, (R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s];
    } else if (R[0] > R[4] && R[0] > R[8]) {
        const s = Math.sqrt(1 + R[0] - R[4] - R[8]) * 2;
        q = [(R[7] - R[5]) / s, 0.25 * s, (R[1] + R[3]) / s, (R[2] + R[6]) / s];
    } else if (R[4] > R[8]) {
        const s = Math.sqrt(1 + R[4] - R[0] - R[8]) * 2;
        q = [(R[2] - R[6]) / s, (R[1] + R[3]) / s, 0.25 * s, (R[5] + R[7]) / s];
    } else {
        const s = Math.sqrt(1 + R[8] - R[0] - R[4]) * 2;
        q = [(R[3] - R[1]) / s, (R[2] + R[6]) / s, (R[5] + R[7]) / s, 0.25 * s];
    }
    return quatNormalize(q);
}

function desiredAttitude(t, mu, eta, u, params, scale) {
    const I = eye3();
    const yaw = refYaw(t);
    const xb = [Math.cos(yaw.yaw), Math.sin(yaw.yaw), 0];
    const dxb = [-Math.sin(yaw.yaw) * yaw.dyaw, Math.cos(yaw.yaw) * yaw.dyaw, 0];
    const ddxb = [
        -Math.cos(yaw.yaw) * yaw.dyaw * yaw.dyaw - Math.sin(yaw.yaw) * yaw.ddyaw,
        -Math.sin(yaw.yaw) * yaw.dyaw * yaw.dyaw + Math.cos(yaw.yaw) * yaw.ddyaw,
        0
    ];

    const dr = refVel(t);
    const ddr = refAcc(t);
    const dddr = refJerk(t);
    const ddddr = refSnap(t);
    const nuz = sub3(sub3(scale3(MPC_E3, MPC_G), dragMul(dr)), add3(ddr, mu));
    const thrust = Math.max(1e-6, norm3(nuz));
    const zd = scale3(nuz, 1 / thrust);
    const piz = mat3Sub(I, outer3(zd, zd));
    let nux = mat3MulVec(piz, xb);
    if (norm3(nux) < 1e-7) nux = [1, 0, 0];
    const xd = normalize3(nux);
    const yd = cross3(zd, xd);
    const Rd = mat3FromColumns(xd, yd, zd);

    const dnuz = add3(
        sub3(scale3(mu, 1 / scale.gamma), scale3(eta, scale.alpha / scale.gamma)),
        sub3(scale3(dragMul(ddr), -1), dddr)
    );
    const dzd = scale3(mat3MulVec(piz, dnuz), 1 / thrust);
    const dpiz = mat3Scale(mat3Add(outer3(dzd, zd), outer3(zd, dzd)), -1);
    const dnux = add3(mat3MulVec(dpiz, xb), mat3MulVec(piz, dxb));
    const pix = mat3Sub(I, outer3(xd, xd));
    const nuxNorm = Math.max(1e-6, norm3(nux));
    const dxd = scale3(mat3MulVec(pix, dnux), 1 / nuxNorm);
    const dyd = add3(cross3(dzd, xd), cross3(zd, dxd));
    const dRd = mat3FromColumns(dxd, dyd, dzd);
    const wd = invSkew(mat3TransposeMul(Rd, dRd));

    const ddnuz = add3(
        add3(scale3(mu, -1 / (scale.gamma * scale.gamma)), scale3(eta, 2 * scale.alpha / (scale.gamma * scale.gamma))),
        add3(scale3(u, -scale.alpha * scale.alpha / (scale.gamma * scale.gamma)), sub3(scale3(dragMul(dddr), -1), ddddr))
    );
    const zdDotDnuz = dot3(zd, dnuz);
    const ddzd = scale3(
        sub3(add3(mat3MulVec(dpiz, dnuz), mat3MulVec(piz, ddnuz)), scale3(dzd, zdDotDnuz)),
        1 / thrust
    );
    const dpix = mat3Scale(mat3Add(outer3(dxd, xd), outer3(xd, dxd)), -1);
    const ddpiz = mat3Sub(mat3Scale(mat3Add(outer3(ddzd, zd), outer3(zd, ddzd)), -1), mat3Scale(outer3(dzd, dzd), 2));
    const ddnux = add3(add3(mat3MulVec(ddpiz, xb), scale3(mat3MulVec(dpiz, dxb), 2)), mat3MulVec(piz, ddxb));
    const xdDotDnux = dot3(xd, dnux);
    const ddxd = scale3(sub3(add3(mat3MulVec(dpix, dnux), mat3MulVec(pix, ddnux)), scale3(dxd, xdDotDnux)), 1 / nuxNorm);
    const ddyd = add3(add3(cross3(ddzd, xd), scale3(cross3(dzd, dxd), 2)), cross3(zd, ddxd));
    const ddRd = mat3FromColumns(ddxd, ddyd, ddzd);
    const dwd = invSkew(mat3Add(mat3TransposeMul(dRd, dRd), mat3TransposeMul(Rd, ddRd)));

    return { Rd, wd, dwd, thrust, zd, xd };
}

function hybridGeometry(params) {
    const A = mat3Diag(2, 4, 6);
    const thetaSet = (params.thetaSetDeg || 162) * Math.PI / 180;
    const deltaA = 2;
    const gammaTheta = (7 / 8) * (4 * deltaA) / (Math.PI * Math.PI);
    const deltaJump = 0.8 * (((4 * deltaA) / (Math.PI * Math.PI)) - gammaTheta) * (thetaSet * thetaSet / 2);
    return {
        A,
        u: [0, Math.sqrt(4 / 10), Math.sqrt(6 / 10)],
        thetaSet,
        gammaTheta,
        deltaJump
    };
}

function attitudePotential(Re, theta, hp) {
    const Ru = rotAxisAngle(theta, hp.u);
    const T = mat3Mul(Re, Ru);
    const shaped = hp.A[0] * (1 - T[0]) + hp.A[4] * (1 - T[4]) + hp.A[8] * (1 - T[8]);
    return shaped + 0.5 * hp.gammaTheta * theta * theta;
}

function shouldHybridJump(t, state, uMpc, params, scale) {
    const hp = hybridGeometry(params);
    const att = desiredAttitude(t, state.mu, state.eta, uMpc, params, scale);
    const Re = mat3Mul(mat3Transpose(att.Rd), quatToRot(state.Q));
    const current = attitudePotential(Re, state.theta, hp);
    const candidate = attitudePotential(Re, hp.thetaSet, hp);
    return {
        jump: current - candidate >= hp.deltaJump,
        thetaPlus: hp.thetaSet,
        gap: current - candidate,
        threshold: hp.deltaJump
    };
}

function applyHybridJump(t, state, uMpc, controllerType, params, scale) {
    if (controllerType !== 'hybrid') return false;
    const jump = shouldHybridJump(t, state, uMpc, params, scale);
    if (!jump.jump) return false;
    state.theta = jump.thetaPlus;
    return true;
}

function computeAttitudeControl(t, state, uMpc, controllerType, params, scale) {
    const att = desiredAttitude(t, state.mu, state.eta, uMpc, params, scale);
    const R = quatToRot(state.Q);
    const Re = mat3Mul(mat3Transpose(att.Rd), R);
    const ReT = mat3Transpose(Re);
    const reTwd = mat3MulVec(ReT, att.wd);
    const we = sub3(state.w, reTwd);
    const feedforward = add3(inertiaMul(mat3MulVec(ReT, att.dwd)), mat3MulVec(skew3(reTwd), inertiaMul(reTwd)));

    const hp = hybridGeometry(params);
    const ARe = mat3Mul(hp.A, Re);
    let theta = controllerType === 'hybrid' ? state.theta : 0;
    let thetaDot = 0;
    let tau;
    let psi;

    if (controllerType === 'hybrid') {
        const Ru = rotAxisAngle(theta, hp.u);
        psi = psiSO3(mat3Mul(ARe, Ru));
        const shapedError = mat3MulVec(Ru, psi);
        tau = sub3(sub3(feedforward, scale3(shapedError, 2 * params.k_R)), scale3(we, params.k_w));
        thetaDot = -params.k_theta * (hp.gammaTheta * theta + 2 * dot3(hp.u, psi));
    } else {
        psi = psiSO3(ARe);
        tau = sub3(sub3(feedforward, scale3(psi, 2 * params.k_R)), scale3(we, params.k_w));
        theta = 0;
        thetaDot = 0;
    }

    const angleCos = Math.max(-1, Math.min(1, (mat3Trace(Re) - 1) / 2));
    return {
        tau,
        theta,
        thetaDot,
        thrust: att.thrust,
        Rd: att.Rd,
        wd: att.wd,
        dwd: att.dwd,
        Re,
        we,
        attitudeErrorDeg: Math.acos(angleCos) * 180 / Math.PI,
        psiNorm: norm3(psi)
    };
}
