// Hybrid system ODE solver with jump detection
// Implements RK4 with flow/jump set checking for hybrid dynamical systems

function createHybridSolver(flowMap, inJumpSet, jumpMap, x0, dt, onStep) {
    let t = 0;
    let x = deepCopy(x0);
    let running = false;
    let rafId = null;
    let speed = 1.0;
    let lastWallTime = null;
    let firstFrame = true;

    function deepCopy(obj) {
        if (Array.isArray(obj)) return obj.map(deepCopy);
        if (obj !== null && typeof obj === 'object') {
            const copy = {};
            for (const k of Object.keys(obj)) copy[k] = deepCopy(obj[k]);
            return copy;
        }
        return obj;
    }

    /** Single RK4 step with error protection */
    function rk4Step(tx, xin, stepDt) {
        if (stepDt === undefined) stepDt = dt;
        try {
            const k1 = flowMap(tx, xin);
            const x2 = stateAdd(xin, k1, stepDt / 2);
            const k2 = flowMap(tx + stepDt / 2, x2);
            const x3 = stateAdd(xin, k2, stepDt / 2);
            const k3 = flowMap(tx + stepDt / 2, x3);
            const x4 = stateAdd(xin, k3, stepDt);
            const k4 = flowMap(tx + stepDt, x4);
            const result = stateAdd(xin, weightedSum([1/6, 1/3, 1/3, 1/6], [k1, k2, k3, k4]), stepDt);
            for (const k of Object.keys(x4)) {
                if (k.startsWith('_')) result[k] = x4[k];
            }
            return result;
        } catch (e) {
            console.error('RK4 step error at t=' + tx + ':', e);
            return deepCopy(xin);
        }
    }

    function stateAdd(x, dx, scale) {
        if (scale === undefined) scale = 1;
        // Handle scalar (number) fields like h, h_hat
        if (typeof x === 'number') {
            return x + ((typeof dx === 'number' ? dx : 0)) * scale;
        }
        if (Array.isArray(x)) {
            var out = [];
            for (var i = 0; i < x.length; i++) {
                out[i] = x[i] + (dx[i] || 0) * scale;
            }
            return out;
        }
        var out = {};
        var keys = Object.keys(x);
        for (var i = 0; i < keys.length; i++) {
            var k = keys[i];
            if (dx[k] !== undefined) {
                out[k] = stateAdd(x[k], dx[k], scale);
            } else {
                out[k] = deepCopy(x[k]);
            }
        }
        return out;
    }

    function weightedSum(ws, arrs) {
        if (typeof arrs[0] === 'number') {
            var sum = 0;
            for (var i = 0; i < ws.length; i++) sum += ws[i] * arrs[i];
            return sum;
        }
        if (Array.isArray(arrs[0])) {
            var n = arrs[0].length;
            var out = new Array(n);
            for (var j = 0; j < n; j++) out[j] = 0;
            for (var i = 0; i < ws.length; i++) {
                for (var j = 0; j < n; j++) out[j] += ws[i] * arrs[i][j];
            }
            return out;
        }
        var out = {};
        var keys = Object.keys(arrs[0]);
        for (var i = 0; i < keys.length; i++) {
            var k = keys[i];
            var fields = [];
            for (var j = 0; j < arrs.length; j++) fields[j] = arrs[j][k];
            out[k] = weightedSum(ws, fields);
        }
        return out;
    }

    function loop(wallTime) {
        if (!running) return;

        if (firstFrame) {
            lastWallTime = wallTime;
            firstFrame = false;
            // Take a single dt step on first frame
            try {
                x = rk4Step(t, x, dt);
                if (x.Q) {
                    var nq = Math.sqrt(x.Q[0]*x.Q[0]+x.Q[1]*x.Q[1]+x.Q[2]*x.Q[2]+x.Q[3]*x.Q[3]);
                    if (nq > 1e-10) { x.Q[0]/=nq; x.Q[1]/=nq; x.Q[2]/=nq; x.Q[3]/=nq; }
                }
                t += dt;
                if (inJumpSet(x)) x = jumpMap(x);
                onStep(t, x);
            } catch (e) {
                console.error('Simulation error:', e);
            }
            rafId = requestAnimationFrame(loop);
            return;
        }

        var elapsed = (wallTime - lastWallTime) / 1000;
        lastWallTime = wallTime;
        if (elapsed > 0.1) elapsed = 0.1;

        var simTime = elapsed * speed;
        var stepsToAdvance = Math.max(1, Math.round(simTime / dt));
        var effectiveDt = simTime / stepsToAdvance;

        try {
            for (var s = 0; s < stepsToAdvance; s++) {
                x = rk4Step(t, x, effectiveDt);
                // Normalize quaternion to prevent numerical drift
                if (x.Q) {
                    var nq = Math.sqrt(x.Q[0]*x.Q[0] + x.Q[1]*x.Q[1] + x.Q[2]*x.Q[2] + x.Q[3]*x.Q[3]);
                    if (nq > 1e-10) {
                        x.Q[0] /= nq; x.Q[1] /= nq; x.Q[2] /= nq; x.Q[3] /= nq;
                    }
                }
                t += effectiveDt;
                if (inJumpSet(x)) x = jumpMap(x);
            }
            onStep(t, x);
        } catch (e) {
            console.error('Simulation loop error:', e);
        }

        rafId = requestAnimationFrame(loop);
    }

    function start() {
        if (running) return;
        running = true;
        firstFrame = true;
        lastWallTime = null;
        rafId = requestAnimationFrame(loop);
    }

    function stop() {
        running = false;
        if (rafId) { cancelAnimationFrame(rafId); rafId = null; }
    }

    function setSpeed(s) { speed = s; }
    function getState() { return { t: t, x: deepCopy(x), running: running }; }

    function reset(xNew) {
        stop();
        t = 0;
        x = deepCopy(xNew);
        firstFrame = true;
        lastWallTime = null;
    }

    return { start: start, stop: stop, setSpeed: setSpeed, getState: getState, reset: reset };
}
