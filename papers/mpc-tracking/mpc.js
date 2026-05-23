// Browser-side constrained MPC for the three scalar outer-loop subsystems.

function mat(n, values) {
    return values ? values.slice() : new Array(n * n).fill(0);
}

function matIdentity(n) {
    const A = mat(n);
    for (let i = 0; i < n; i++) A[i * n + i] = 1;
    return A;
}

function matAddN(A, B) {
    return A.map((v, i) => v + B[i]);
}

function matScaleN(A, s) {
    return A.map((v) => v * s);
}

function matMulN(A, B, n, m, p) {
    const C = new Array(n * p).fill(0);
    for (let i = 0; i < n; i++) {
        for (let k = 0; k < m; k++) {
            const aik = A[i * m + k];
            for (let j = 0; j < p; j++) C[i * p + j] += aik * B[k * p + j];
        }
    }
    return C;
}

function matVecN(A, x, rows, cols) {
    const y = new Array(rows).fill(0);
    for (let i = 0; i < rows; i++) {
        let s = 0;
        for (let j = 0; j < cols; j++) s += A[i * cols + j] * x[j];
        y[i] = s;
    }
    return y;
}

function matTransposeN(A, rows, cols) {
    const T = new Array(rows * cols);
    for (let i = 0; i < rows; i++) {
        for (let j = 0; j < cols; j++) T[j * rows + i] = A[i * cols + j];
    }
    return T;
}

function dotN(a, b) {
    let s = 0;
    for (let i = 0; i < a.length; i++) s += a[i] * b[i];
    return s;
}

function addN(a, b) {
    return a.map((v, i) => v + b[i]);
}

function scaleN(a, s) {
    return a.map((v) => v * s);
}

function quad(A, x, n) {
    return dotN(x, matVecN(A, x, n, n));
}

function matInfNorm(A, n) {
    let best = 0;
    for (let i = 0; i < n; i++) {
        let row = 0;
        for (let j = 0; j < n; j++) row += Math.abs(A[i * n + j]);
        best = Math.max(best, row);
    }
    return best;
}

function matrixExp(A, n) {
    const norm = matInfNorm(A, n);
    const s = Math.max(0, Math.ceil(Math.log2(Math.max(norm, 1e-12) / 0.5)));
    const As = matScaleN(A, 1 / Math.pow(2, s));
    let E = matIdentity(n);
    let term = matIdentity(n);
    for (let k = 1; k <= 34; k++) {
        term = matScaleN(matMulN(term, As, n, n, n), 1 / k);
        E = matAddN(E, term);
    }
    for (let i = 0; i < s; i++) E = matMulN(E, E, n, n, n);
    return E;
}

function discretize(A0, B0, h) {
    const M = new Array(25).fill(0);
    for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) M[r * 5 + c] = A0[r * 4 + c] * h;
        M[r * 5 + 4] = B0[r] * h;
    }
    const E = matrixExp(M, 5);
    const A = new Array(16);
    const B = new Array(4);
    for (let r = 0; r < 4; r++) {
        for (let c = 0; c < 4; c++) A[r * 4 + c] = E[r * 5 + c];
        B[r] = E[r * 5 + 4];
    }
    return { A, B };
}

function dlyap3(A) {
    let W = matIdentity(3);
    let term = matIdentity(3);
    const AT = matTransposeN(A, 3, 3);
    for (let i = 0; i < 500; i++) {
        term = matMulN(matMulN(AT, term, 3, 3, 3), A, 3, 3, 3);
        W = matAddN(W, term);
        if (matInfNorm(term, 3) < 1e-10) break;
    }
    return W;
}

function buildMpcAxisModel(d, params, scale) {
    const gamma = scale.gamma;
    const alpha = scale.alpha;
    const A0 = [
        0, 1, 0, 0,
        0, -d, 1, 0,
        0, 0, -1 / gamma, alpha / gamma,
        0, 0, 0, -1 / gamma
    ];
    const B0 = [0, 0, 0, alpha / gamma];
    const disc = discretize(A0, B0, params.mpcDt);

    const gd = gamma * d;
    const P = [
        1, -gamma * gamma, -(gamma ** 3) + (gamma ** 3) / (gd - 1), 1,
        -d, gamma, gamma * gamma / (1 - gd), 0,
        0, gd - 1, 0, 0,
        0, 0, gamma * (gd - 1) / alpha, 0
    ];
    const invP = [
        0, -1 / d, gamma / (d * (gd - 1)), -alpha * gamma / (d * (gd - 1) ** 2),
        0, 0, 1 / (gd - 1), 0,
        0, 0, 0, alpha / (gamma * (gd - 1)),
        1, 1 / d, gamma / d, alpha * gamma / d
    ];
    const barA = matMulN(matMulN(invP, disc.A, 4, 4, 4), P, 4, 4, 4);
    const barB = matVecN(invP, disc.B, 4, 4);
    const A1 = [
        barA[0], barA[1], barA[2],
        barA[4], barA[5], barA[6],
        barA[8], barA[9], barA[10]
    ];
    const B1 = [barB[0], barB[1], barB[2]];
    const b2 = barB[3];
    const P1 = invP.slice(0, 12);
    const P2 = invP.slice(12, 16);
    const W = dlyap3(A1);
    let Q = matMulN(matTransposeN(P1, 3, 4), P1, 4, 3, 4);
    const eps = 1 / (2 * Math.max(1e-6, quad(matMulN(matMulN(matTransposeN(A1, 3, 3), W, 3, 3, 3), W, 3, 3, 3), [1, 1, 1], 3)));
    const B1WB1 = dotN(B1, matVecN(W, B1, 3, 3));
    const B1B1 = dotN(B1, B1);
    const Gamma = b2 * b2 + B1WB1 + B1B1 / Math.max(1e-6, eps) + Math.abs(b2);
    const thetaLower = Math.min(0.5, Math.abs(b2), (b2 * b2) / Math.max(1e-6, Gamma));
    let Theta = 1.1 / Math.max(1e-6, thetaLower);
    const block = [
        W[0], W[1], W[2], 0,
        W[3], W[4], W[5], 0,
        W[6], W[7], W[8], 0,
        0, 0, 0, 1
    ];
    const F = matMulN(matMulN(matTransposeN(invP, 4, 4), block, 4, 4, 4), invP, 4, 4, 4);
    let H = matMulN(matTransposeN(F, 4, 4), F, 4, 4, 4);
    const proofBlend = 0.002;
    Q = [
        (params.positionWeight || 10) + proofBlend * Q[0], proofBlend * Q[1], proofBlend * Q[2], proofBlend * Q[3],
        proofBlend * Q[4], (params.velocityWeight || 4) + proofBlend * Q[5], proofBlend * Q[6], proofBlend * Q[7],
        proofBlend * Q[8], proofBlend * Q[9], (params.muWeight || 0.2) + proofBlend * Q[10], proofBlend * Q[11],
        proofBlend * Q[12], proofBlend * Q[13], proofBlend * Q[14], (params.etaWeight || 0.05) + proofBlend * Q[15]
    ];
    H = [
        18, 0, 0, 0,
        0, 8, 0, 0,
        0, 0, 0.6, 0,
        0, 0, 0, 0.12
    ];
    Theta = Math.max(1, params.terminalTheta || 1.1);
    return {
        A: disc.A,
        B: disc.B,
        P2,
        Q,
        H,
        Theta,
        delta: scale.delta,
        lastStep: 0.04
    };
}

function stableLogCosh(x) {
    const a = Math.abs(x);
    return a + Math.log1p(Math.exp(-2 * a)) - Math.log(2);
}

function psiCost(z, delta) {
    const d = Math.max(1e-6, delta);
    return d * d * stableLogCosh(z / d);
}

function sat(z, delta) {
    const d = Math.max(1e-6, delta);
    return d * Math.tanh(z / d);
}

function projectSequence(U, bounds) {
    return U.map((v, i) => Math.max(-bounds[i], Math.min(bounds[i], v)));
}

function costOnly(model, x0, U) {
    let x = x0.slice();
    let cost = 0;
    for (let k = 0; k < U.length; k++) {
        const z = dotN(model.P2, x);
        cost += quad(model.Q, x, 4) + psiCost(z, model.delta) + U[k] * U[k];
        x = addN(matVecN(model.A, x, 4, 4), scaleN(model.B, U[k]));
    }
    cost += model.Theta * quad(model.H, x, 4);
    return cost;
}

function costAndGrad(model, x0, U) {
    const N = U.length;
    const xs = new Array(N + 1);
    xs[0] = x0.slice();
    let cost = 0;
    for (let k = 0; k < N; k++) {
        const x = xs[k];
        const z = dotN(model.P2, x);
        cost += quad(model.Q, x, 4) + psiCost(z, model.delta) + U[k] * U[k];
        xs[k + 1] = addN(matVecN(model.A, x, 4, 4), scaleN(model.B, U[k]));
    }
    cost += model.Theta * quad(model.H, xs[N], 4);

    let lambda = scaleN(matVecN(model.H, xs[N], 4, 4), 2 * model.Theta);
    const grad = new Array(N).fill(0);
    const AT = matTransposeN(model.A, 4, 4);
    for (let k = N - 1; k >= 0; k--) {
        grad[k] = 2 * U[k] + dotN(model.B, lambda);
        const x = xs[k];
        const qx = scaleN(matVecN(model.Q, x, 4, 4), 2);
        const stageGrad = addN(qx, scaleN(model.P2, sat(dotN(model.P2, x), model.delta)));
        lambda = addN(stageGrad, matVecN(AT, lambda, 4, 4));
    }
    return { cost, grad };
}

function makeInitialSequence(model, x0, bounds) {
    const U = new Array(bounds.length).fill(0);
    let x = x0.slice();
    for (let i = 0; i < U.length; i++) {
        const z = dotN(model.P2, x);
        U[i] = Math.max(-bounds[i], Math.min(bounds[i], -sat(z, model.delta)));
        x = addN(matVecN(model.A, x, 4, 4), scaleN(model.B, U[i]));
    }
    return U;
}

function solveMpcAxis(model, x0, bounds, warm, iterations) {
    let U;
    if (warm && warm.length === bounds.length) {
        U = warm.slice(1).concat(warm[warm.length - 1]);
        U = projectSequence(U, bounds);
    } else {
        U = makeInitialSequence(model, x0, bounds);
    }

    let step = model.lastStep || 0.04;
    let current = costAndGrad(model, x0, U);
    const maxIter = Math.max(4, Math.min(60, Math.round(iterations || 20)));
    for (let iter = 0; iter < maxIter; iter++) {
        const gNorm = Math.sqrt(dotN(current.grad, current.grad));
        if (gNorm < 1e-5) break;
        let accepted = false;
        let trialStep = step;
        for (let ls = 0; ls < 8; ls++) {
            const trial = projectSequence(U.map((v, i) => v - trialStep * current.grad[i]), bounds);
            const trialCost = costOnly(model, x0, trial);
            if (trialCost <= current.cost || ls === 7) {
                U = trial;
                current = costAndGrad(model, x0, U);
                step = trialCost <= current.cost ? trialStep * 1.04 : trialStep;
                accepted = true;
                break;
            }
            trialStep *= 0.45;
        }
        if (!accepted) break;
    }
    model.lastStep = Math.max(1e-4, Math.min(0.2, step));
    return {
        u0: U[0],
        sequence: U,
        cost: current.cost
    };
}

function buildMpcModels(params, scale) {
    return MPC_D.map((d) => buildMpcAxisModel(d, params, scale));
}

function solveOuterMpc(state, t, models, params, warm) {
    const r = refPos(t);
    const rd = refVel(t);
    const bounds = boundSequence(t, params);
    const out = [0, 0, 0];
    const nextWarm = [];
    let cost = 0;
    for (let axis = 0; axis < 3; axis++) {
        const x0 = [
            state.p[axis] - r[axis],
            state.v[axis] - rd[axis],
            state.mu[axis],
            state.eta[axis]
        ];
        const sol = solveMpcAxis(models[axis], x0, bounds, warm?.[axis], params.mpcIterations);
        out[axis] = sol.u0;
        nextWarm[axis] = sol.sequence;
        cost += sol.cost;
    }
    return {
        u: out,
        warm: nextWarm,
        bounds,
        cost
    };
}
