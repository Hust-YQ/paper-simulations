// Simulation engine: connects solver, dynamics, and controller
// Manages simulation state (play/pause/reset/speed)

const SIM_DT = 0.001;  // Integration step size (1ms)
const MAX_SPEED = 10;
const MIN_SPEED = 0.1;

const CONTROLLER_TYPES = ['nonhybrid', 'hybrid', 'smooth'];

function createSimulation(initialControllerType = 'hybrid') {
    let params = { ...DEFAULT_PARAMS };
    let controllerType = initialControllerType; // 'nonhybrid' | 'hybrid' | 'smooth'
    let speed = 1.0;
    let running = false;
    let solver = null;
    let lastDiag = null;       // Latest diagnostics for UI
    let historyBuffer = [];    // Trajectory history for 3D rendering
    let historyMaxLen = 10000; // Max history points
    let onUpdate = null;       // Callback(t, state, diag, history)
    let tCurrent = 0;
    let stateCurrent = null;
    let jumpCount = 0;

    function clone(obj) {
        return JSON.parse(JSON.stringify(obj));
    }

    function normalizeQuat(Q) {
        const q = Array.isArray(Q) && Q.length === 4 ? Q : [1, 0, 0, 0];
        const n = Math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
        if (n < 1e-9) return [1, 0, 0, 0];
        return [q[0]/n, q[1]/n, q[2]/n, q[3]/n];
    }

    function vector3(value, fallback) {
        const src = Array.isArray(value) ? value : fallback;
        return [
            Number.isFinite(Number(src[0])) ? Number(src[0]) : fallback[0],
            Number.isFinite(Number(src[1])) ? Number(src[1]) : fallback[1],
            Number.isFinite(Number(src[2])) ? Number(src[2]) : fallback[2]
        ];
    }

    function defaultInitialState() {
        return {
            p: [0, 0, 0],
            v: [0, 0, 0],
            Q: [-Math.SQRT1_2, 0, 0, Math.SQRT1_2], // (-√2/2, 0, 0, √2/2): ~90° initial attitude error
            Omega: [0, 0, 0],
            h: 1,
            h_hat: 1
        };
    }

    let initialState = defaultInitialState();

    function sanitizeInitialState(next) {
        const base = defaultInitialState();
        const src = next || {};
        const h = Number(src.h);
        const hHat = Number(src.h_hat);
        return {
            p: vector3(src.p, base.p),
            v: vector3(src.v, base.v),
            Q: normalizeQuat(src.Q || base.Q),
            Omega: vector3(src.Omega, base.Omega),
            h: h < 0 ? -1 : 1,
            h_hat: Number.isFinite(hHat) ? Math.max(-1, Math.min(1, hHat)) : (h < 0 ? -1 : 1)
        };
    }

    // ---- Initial state ----
    function makeInitialState() {
        return clone(sanitizeInitialState(initialState));
    }

    // ---- Flow map: state -> statedot ----
    // This is a closure that captures controllerType and params
    function makeFlowMap() {
        return function(t, state) {
            // Ensure h_hat exists
            if (state.h_hat === undefined) state.h_hat = state.h;

            // Compute control
            const ctrl = computeControl(t, state, params, controllerType);

            // Compute dynamics
            const ds = dynamicsFlow(t, state, ctrl.uT, ctrl.tau);

            // h doesn't change during flow
            ds.h = 0;

            // h_hat evolves continuously for smooth controller
            if (controllerType === 'smooth') {
                ds.h_hat = ctrl.hdot_hat;
            } else {
                ds.h_hat = 0;
                // For non-smooth, keep h_hat = h
                // (no actual dynamics, just an identity)
            }

            // Store diagnostics in state for jump detection and UI
            state._Q_tilde = ctrl.Q_tilde;
            state._Omegad_tilde = ctrl.Omegad_tilde;
            state._beta = ctrl.beta;
            state._diag = ctrl;
            state._Qd = ctrl.Qd;
            state._Omegad = ctrl.Omegad;

            return ds;
        };
    }

    // ---- Jump detection (hybrid controller only) ----
    function makeJumpDetect() {
        return function(state) {
            if (controllerType === 'nonhybrid') return false;
            return inJumpSet(state, params, controllerType);
        };
    }

    // ---- Jump map ----
    function makeJumpMap() {
        return function(state) {
            const newState = applyJump(state);
            if (newState.h !== state.h) jumpCount++;
            // For smooth controller, h_hat is continuous (don't jump)
            // h̃ = h - h_hat will drive h_hat toward new h
            if (controllerType === 'smooth') {
                newState.h_hat = state.h_hat;
            } else {
                newState.h_hat = newState.h;
            }
            // Clear stored diagnostics (will be recomputed next step)
            newState._Q_tilde = state._Q_tilde;
            newState._Omegad_tilde = state._Omegad_tilde;
            newState._beta = state._beta;
            newState._diag = state._diag;
            newState._Qd = state._Qd;
            newState._Omegad = state._Omegad;
            newState._jumpCount = jumpCount;
            return newState;
        };
    }

    // ---- Step callback ----
    function onStep(t, state) {
        tCurrent = t;
        stateCurrent = state;
        lastDiag = state._diag || lastDiag;

        const diagSample = lastDiag ? {
            posErr: lastDiag.posErr,
            velErr: lastDiag.ev ? norm3(lastDiag.ev) : null,
            q_tilde0: lastDiag.q_tilde0,
            uT: lastDiag.uT,
            tauNorm: lastDiag.tau ? norm3(lastDiag.tau) : null,
            h: state.h,
            h_hat: state.h_hat
        } : null;

        // Record trajectory point (subsample for history and charts)
        if (historyBuffer.length === 0 ||
            t - historyBuffer[historyBuffer.length-1].t > 0.05) {
            historyBuffer.push({
                t: t,
                p: [...state.p],
                Q: [...state.Q],
                Qd: state._Qd ? [...state._Qd] : null,
                ref: refPos(t),
                diag: diagSample
            });
            if (historyBuffer.length > historyMaxLen) {
                historyBuffer = historyBuffer.slice(-historyMaxLen);
            }
        }

        if (onUpdate) onUpdate(t, state, lastDiag, historyBuffer);
    }

    // ---- Public API ----
    function init() {
        resetOmegadMemory();
        jumpCount = 0;
        const x0 = makeInitialState();
        x0._jumpCount = jumpCount;
        tCurrent = 0;
        stateCurrent = x0;
        historyBuffer = [{ t: 0, p: [...x0.p], Q: [...x0.Q], Qd: null, ref: refPos(0) }];
        lastDiag = null;

        solver = createHybridSolver(
            makeFlowMap(),
            makeJumpDetect(),
            makeJumpMap(),
            x0,
            SIM_DT,
            onStep
        );
        solver.setSpeed(speed);

        if (onUpdate) onUpdate(0, x0, null, historyBuffer);
    }

    function play() {
        if (running) return;
        if (!solver) init();
        running = true;
        solver.start();
    }

    function pause() {
        running = false;
        if (solver) solver.stop();
    }

    function reset() {
        pause();
        historyBuffer = [];
        init();
        // Render one frame
        if (onUpdate) onUpdate(0, stateCurrent, null, historyBuffer);
    }

    function setSpeed(s) {
        speed = Math.max(MIN_SPEED, Math.min(MAX_SPEED, s));
        if (solver) solver.setSpeed(speed);
    }

    function setControllerType(type) {
        pause();
        controllerType = type;
        resetOmegadMemory();
        init();
    }

    function setParams(newParams) {
        pause();
        params = { ...params, ...newParams };
        resetOmegadMemory();
        init();
    }

    function setInitialState(nextInitialState) {
        pause();
        initialState = sanitizeInitialState(nextInitialState);
        init();
    }

    function resetInitialState() {
        setInitialState(defaultInitialState());
    }

    function setOnUpdate(fn) { onUpdate = fn; }

    function getState() {
        return { t: tCurrent, state: stateCurrent, diag: lastDiag, history: historyBuffer,
                 running, speed, controllerType, params, jumpCount,
                 initialState: clone(initialState) };
    }

    function getInitialState() {
        return clone(initialState);
    }

    return {
        init, play, pause, reset,
        setSpeed, setControllerType, setParams,
        setInitialState, resetInitialState, getInitialState,
        setOnUpdate, getState
    };
}

function createComparisonSimulation() {
    const branches = {};
    let selectedControllers = [...CONTROLLER_TYPES];
    let running = false;
    let speed = 1.0;
    let onUpdate = null;
    let emitScheduled = false;

    function defer(fn) {
        if (typeof requestAnimationFrame === 'function') requestAnimationFrame(fn);
        else setTimeout(fn, 0);
    }

    function primaryType() {
        if (selectedControllers.includes('hybrid')) return 'hybrid';
        return selectedControllers[0] || 'hybrid';
    }

    function snapshot() {
        const states = {};
        CONTROLLER_TYPES.forEach((type) => {
            states[type] = branches[type].getState();
        });
        const primary = states[primaryType()];
        const t = selectedControllers.reduce((maxT, type) => {
            const branch = states[type];
            return Math.max(maxT, branch ? branch.t : 0);
        }, 0);

        return {
            t,
            states,
            selectedControllers: [...selectedControllers],
            running,
            speed,
            controllerType: primary.controllerType,
            state: primary.state,
            diag: primary.diag,
            history: primary.history,
            jumpCount: primary.jumpCount,
            params: primary.params,
            initialState: primary.initialState
        };
    }

    function emitNow() {
        if (onUpdate) onUpdate(snapshot());
    }

    function scheduleEmit() {
        if (!onUpdate || emitScheduled) return;
        emitScheduled = true;
        defer(() => {
            emitScheduled = false;
            emitNow();
        });
    }

    CONTROLLER_TYPES.forEach((type) => {
        const branch = createSimulation(type);
        branch.setOnUpdate(scheduleEmit);
        branches[type] = branch;
    });

    function init() {
        CONTROLLER_TYPES.forEach((type) => branches[type].init());
        emitNow();
    }

    function play() {
        if (running) return;
        running = true;
        selectedControllers.forEach((type) => branches[type].play());
        emitNow();
    }

    function pause() {
        running = false;
        CONTROLLER_TYPES.forEach((type) => branches[type].pause());
        emitNow();
    }

    function reset() {
        const wasRunning = running;
        pause();
        CONTROLLER_TYPES.forEach((type) => branches[type].reset());
        if (wasRunning) play();
        else emitNow();
    }

    function setEnabledControllers(nextTypes) {
        const clean = CONTROLLER_TYPES.filter((type) => nextTypes.includes(type));
        if (clean.length === 0) return;
        const changed = clean.join('|') !== selectedControllers.join('|');
        if (!changed) return;
        const wasRunning = running;
        pause();
        selectedControllers = clean;
        CONTROLLER_TYPES.forEach((type) => branches[type].init());
        if (wasRunning) play();
        else emitNow();
    }

    function setSpeed(nextSpeed) {
        speed = nextSpeed;
        CONTROLLER_TYPES.forEach((type) => branches[type].setSpeed(nextSpeed));
        emitNow();
    }

    function setParams(params) {
        const wasRunning = running;
        pause();
        CONTROLLER_TYPES.forEach((type) => branches[type].setParams(params));
        if (wasRunning) play();
        else emitNow();
    }

    function setInitialState(nextInitialState) {
        const wasRunning = running;
        pause();
        CONTROLLER_TYPES.forEach((type) => branches[type].setInitialState(nextInitialState));
        if (wasRunning) play();
        else emitNow();
    }

    function resetInitialState() {
        const wasRunning = running;
        pause();
        CONTROLLER_TYPES.forEach((type) => branches[type].resetInitialState());
        if (wasRunning) play();
        else emitNow();
    }

    function setOnUpdate(fn) {
        onUpdate = fn;
    }

    function getState() {
        return snapshot();
    }

    function getInitialState() {
        return branches[primaryType()].getInitialState();
    }

    init();

    return {
        init, play, pause, reset,
        setSpeed, setParams,
        setInitialState, resetInitialState, getInitialState,
        setEnabledControllers, setOnUpdate, getState
    };
}
