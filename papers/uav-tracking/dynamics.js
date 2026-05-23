// Reference trajectory and quadrotor dynamics
// Based on: "Quaternion-Based Hybrid Feedback for Global Trajectory
// Tracking Control of a Quadrotor UAV with Smooth Control Input" (YAC 2025)

const G = 9.81;
const E3 = [0, 0, 1];

// Inertia matrix: J = diag(0.2, 0.2, 0.8)
const J_DIAG = [0.2, 0.2, 0.8];
const J_INV_DIAG = [5, 5, 1.25];

// Expose reference trajectory functions globally (for module scripts)
window.refPos = refPos;
window.refVel = refVel;
window.refAcc = refAcc;
window.refJerk = refJerk;
window.refSnap = refSnap;

// ---- Reference Trajectory r(t) = [2*sin(0.5*t), sin(t), 2] ----

function refPos(t) {
    return [2 * Math.sin(0.5 * t), Math.sin(t), 2];
}

function refVel(t) {
    return [Math.cos(0.5 * t), Math.cos(t), 0];
}

function refAcc(t) {
    return [-0.5 * Math.sin(0.5 * t), -Math.sin(t), 0];
}

function refJerk(t) {
    return [-0.25 * Math.cos(0.5 * t), -Math.cos(t), 0];
}

function refSnap(t) {
    return [0.125 * Math.sin(0.5 * t), Math.sin(t), 0];
}

// ---- Quadrotor Dynamics (RHS of ODE) ----

/**
 * Flow map: computes state derivative xdot = F(t, x, uT, tau)
 * State order: p(3), v(3), Q(4), Omega(3), h(1), h_hat(1)
 * Returns derivative of same shape.
 */
function dynamicsFlow(t, state, uT, tau) {
    const Q = state.Q;
    const Omega = state.Omega;
    const v = state.v;

    // Position kinematics: pdot = v
    const pdot = [...v];

    // Velocity dynamics: vdot = g*e3 - uT * R(Q) * e3
    const R = quatToRot(Q);
    const Re3 = mat3MulVec(R, E3);
    const vdot = [0, 0, G];
    vdot[0] -= uT * Re3[0];
    vdot[1] -= uT * Re3[1];
    vdot[2] -= uT * Re3[2];

    // Quaternion kinematics: Qdot = 1/2 * Q ∘ (0, Omega)
    const q0 = Q[0], q1 = Q[1], q2 = Q[2], q3 = Q[3];
    const wx = Omega[0], wy = Omega[1], wz = Omega[2];
    const Qdot = [
        -0.5 * (q1*wx + q2*wy + q3*wz),
         0.5 * (q0*wx + q2*wz - q3*wy),
         0.5 * (q0*wy + q3*wx - q1*wz),
         0.5 * (q0*wz + q1*wy - q2*wx)
    ];

    // Angular velocity dynamics: J * Omegadot = -Omega × J*Omega + tau
    const JOmega = [J_DIAG[0]*wx, J_DIAG[1]*wy, J_DIAG[2]*wz];
    const crossTerm = cross3(Omega, JOmega); // Omega × (J*Omega)
    const Omegadot = [
        J_INV_DIAG[0] * (-crossTerm[0] + tau[0]),
        J_INV_DIAG[1] * (-crossTerm[1] + tau[1]),
        J_INV_DIAG[2] * (-crossTerm[2] + tau[2])
    ];
    return {
        p: pdot,
        v: vdot,
        Q: Qdot,
        Omega: Omegadot,
        h: 0,       // h doesn't change during flow
        h_hat: 0    // will be set by controller for smooth variant
    };
}
