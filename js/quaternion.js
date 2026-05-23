// Quaternion math library for control theory simulations
// Unit quaternions represent attitude in SO(3)

/**
 * Create a quaternion [q0, q1, q2, q3] where q0 is scalar part
 */
function Quat(q0, q1, q2, q3) {
    return [q0, q1, q2, q3];
}

function quatScalar(Q) { return Q[0]; }
function quatVector(Q) { return [Q[1], Q[2], Q[3]]; }
const quatIdentity = () => Quat(1, 0, 0, 0);

/** Normalize a quaternion to unit length */
function quatNormalize(Q) {
    const n = Math.sqrt(Q[0]*Q[0] + Q[1]*Q[1] + Q[2]*Q[2] + Q[3]*Q[3]);
    if (n < 1e-12) return Quat(1, 0, 0, 0);
    return [Q[0]/n, Q[1]/n, Q[2]/n, Q[3]/n];
}

/** Quaternion multiplication: Q ∘ P */
function quatMultiply(Q, P) {
    const q0 = Q[0], q = [Q[1], Q[2], Q[3]];
    const p0 = P[0], p = [P[1], P[2], P[3]];
    const s = q0*p0 - dot3(q, p);
    const v = add3(
        scale3(p, q0),
        add3(scale3(q, p0), cross3(q, p))
    );
    return [s, v[0], v[1], v[2]];
}

/** Quaternion inverse: Q⁻¹ = (q0, -q) for unit quaternion */
function quatInverse(Q) {
    return [Q[0], -Q[1], -Q[2], -Q[3]];
}

/**
 * Rotation matrix from unit quaternion:
 * R(Q) = I₃ + 2q₀(q)× + 2(q)×²
 */
function quatToRot(Q) {
    const q0 = Q[0], q1 = Q[1], q2 = Q[2], q3 = Q[3];
    return [
        1 - 2*(q2*q2 + q3*q3),     2*(q1*q2 - q0*q3),       2*(q1*q3 + q0*q2),
        2*(q1*q2 + q0*q3),         1 - 2*(q1*q1 + q3*q3),   2*(q2*q3 - q0*q1),
        2*(q1*q3 - q0*q2),         2*(q2*q3 + q0*q1),       1 - 2*(q1*q1 + q2*q2)
    ];
}

/** Rotate vector v by quaternion Q: R(Q) * v */
function quatRotate(Q, v) {
    const R = quatToRot(Q);
    return [
        R[0]*v[0] + R[1]*v[1] + R[2]*v[2],
        R[3]*v[0] + R[4]*v[1] + R[5]*v[2],
        R[6]*v[0] + R[7]*v[1] + R[8]*v[2]
    ];
}

/** Quaternion kinematics: Q̇ = 1/2 * [-qᵀ; q₀I₃ + (q)×] * Ω */
function quatKinematics(Q, Omega) {
    const q0 = Q[0], q = [Q[1], Q[2], Q[3]];
    return [
        -0.5 * dot3(q, Omega),
        0.5 * (q0*Omega[0] + q[1]*Omega[2] - q[2]*Omega[1]),
        0.5 * (q0*Omega[1] + q[2]*Omega[0] - q[0]*Omega[2]),
        0.5 * (q0*Omega[2] + q[0]*Omega[1] - q[1]*Omega[0])
    ];
    // Simplified: [0.5 * (-q1*w1 - q2*w2 - q3*w3), 0.5*(q0*w1 + q2*w3 - q3*w2), ...]
}

// ---- Vector operations ----

function dot3(a, b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }

function cross3(a, b) {
    return [
        a[1]*b[2] - a[2]*b[1],
        a[2]*b[0] - a[0]*b[2],
        a[0]*b[1] - a[1]*b[0]
    ];
}

function skew3(v) {
    return [
        0, -v[2], v[1],
        v[2], 0, -v[0],
        -v[1], v[0], 0
    ];
}

/** skew(v) * w = v × w */
function skewMul(skew, w) {
    return [
        skew[0]*w[0] + skew[1]*w[1] + skew[2]*w[2],
        skew[3]*w[0] + skew[4]*w[1] + skew[5]*w[2],
        skew[6]*w[0] + skew[7]*w[1] + skew[8]*w[2]
    ];
}

function add3(a, b) { return [a[0]+b[0], a[1]+b[1], a[2]+b[2]]; }
function sub3(a, b) { return [a[0]-b[0], a[1]-b[1], a[2]-b[2]]; }
function scale3(v, s) { return [v[0]*s, v[1]*s, v[2]*s]; }
function norm3(v) { return Math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); }
function norm3Sq(v) { return v[0]*v[0] + v[1]*v[1] + v[2]*v[2]; }
function normalize3(v) {
    const n = norm3(v);
    return n < 1e-12 ? [0,0,0] : [v[0]/n, v[1]/n, v[2]/n];
}

// ---- Matrix operations ----

function mat3MulVec(M, v) {
    return [
        M[0]*v[0] + M[1]*v[1] + M[2]*v[2],
        M[3]*v[0] + M[4]*v[1] + M[5]*v[2],
        M[6]*v[0] + M[7]*v[1] + M[8]*v[2]
    ];
}

function diag3(a, b, c) {
    return [a, 0, 0, 0, b, 0, 0, 0, c];
}

function mat3Inv(M) {
    const det = M[0]*(M[4]*M[8]-M[5]*M[7]) - M[1]*(M[3]*M[8]-M[5]*M[6]) + M[2]*(M[3]*M[7]-M[4]*M[6]);
    if (Math.abs(det) < 1e-12) return diag3(1,1,1);
    const invDet = 1/det;
    return [
        (M[4]*M[8]-M[5]*M[7])*invDet, (M[2]*M[7]-M[1]*M[8])*invDet, (M[1]*M[5]-M[2]*M[4])*invDet,
        (M[5]*M[6]-M[3]*M[8])*invDet, (M[0]*M[8]-M[2]*M[6])*invDet, (M[2]*M[3]-M[0]*M[5])*invDet,
        (M[3]*M[7]-M[4]*M[6])*invDet, (M[1]*M[6]-M[0]*M[7])*invDet, (M[0]*M[4]-M[1]*M[3])*invDet
    ];
}
