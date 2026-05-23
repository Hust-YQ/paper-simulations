// Simulation engine for the MPC+Hybrid / MPC+Non-Hybrid comparison.

const MPC_CONTROLLER_TYPES = ['nonhybrid', 'hybrid'];

function deepClone(obj) {
    return JSON.parse(JSON.stringify(obj));
}

function initialStateFromConfig(config, params) {
    const scale = computeOuterLoopScale(params);
    const zero = [0, 0, 0];
    const att = desiredAttitude(0, zero, zero, zero, params, scale);
    const mode = config?.attitudeMode || 'eq-e1';
    const presetAxes = {
        'eq-e1': [1, 0, 0],
        'eq-e2': [0, 1, 0],
        'eq-e3': [0, 0, 1]
    };
    const R0 = mode === 'custom'
        ? eulerZyxDegToRot(vector3(config?.eulerDeg, [0, 0, 0]))
        : mat3Mul(att.Rd, rotAxisAngle(Math.PI, presetAxes[mode] || presetAxes['eq-e1']));
    return sanitizeState({
        p: vector3(config?.p, [-3, -2, 0]),
        v: vector3(config?.v, [0, 0, 0]),
        Q: rotToQuat(R0),
        w: vector3(config?.w, [0, 0, 0]),
        mu: [0, 0, 0],
        eta: [0, 0, 0],
        theta: 0
    });
}

function eulerZyxDegToRot(eulerDeg) {
    const roll = eulerDeg[0] * Math.PI / 180;
    const pitch = eulerDeg[1] * Math.PI / 180;
    const yaw = eulerDeg[2] * Math.PI / 180;
    return mat3Mul(mat3Mul(rotAxisAngle(yaw, [0, 0, 1]), rotAxisAngle(pitch, [0, 1, 0])), rotAxisAngle(roll, [1, 0, 0]));
}

function vector3(value, fallback) {
    const src = Array.isArray(value) ? value : fallback;
    return [0, 1, 2].map((i) => Number.isFinite(Number(src[i])) ? Number(src[i]) : fallback[i]);
}

function defaultInitialConfig() {
    return {
        p: [-3, -2, 0],
        v: [0, 0, 0],
        w: [0, 0, 0],
        attitudeMode: 'eq-e1',
        eulerDeg: [0, 0, 0]
    };
}

window.defaultInitialConfig = defaultInitialConfig;

function stateAdd(x, dx, scale) {
    const out = {};
    Object.keys(x).forEach((key) => {
        if (Array.isArray(x[key])) {
            out[key] = x[key].map((v, i) => v + ((dx[key] && dx[key][i]) || 0) * scale);
        } else if (typeof x[key] === 'number') {
            out[key] = x[key] + ((typeof dx[key] === 'number' ? dx[key] : 0) * scale);
        } else {
            out[key] = deepClone(x[key]);
        }
    });
    return out;
}

function weightedDx(weights, dxs) {
    const out = {};
    Object.keys(dxs[0]).forEach((key) => {
        if (Array.isArray(dxs[0][key])) {
            out[key] = dxs[0][key].map((_, i) => weights.reduce((s, w, k) => s + w * dxs[k][key][i], 0));
        } else {
            out[key] = weights.reduce((s, w, k) => s + w * dxs[k][key], 0);
        }
    });
    return out;
}

function normalizeState(state) {
    state.Q = quatNormalize(state.Q);
    state.theta = Math.max(-Math.PI, Math.min(Math.PI, state.theta || 0));
    return state;
}

function rk4Step(t, state, dt, u, controllerType, params, scale) {
    const k1 = dynamicsFlow(t, state, u, controllerType, params, scale);
    const k2 = dynamicsFlow(t + dt / 2, stateAdd(state, k1, dt / 2), u, controllerType, params, scale);
    const k3 = dynamicsFlow(t + dt / 2, stateAdd(state, k2, dt / 2), u, controllerType, params, scale);
    const k4 = dynamicsFlow(t + dt, stateAdd(state, k3, dt), u, controllerType, params, scale);
    return normalizeState(stateAdd(state, weightedDx([1/6, 1/3, 1/3, 1/6], [k1, k2, k3, k4]), dt));
}

function diagnostics(t, state, u, controllerType, params, scale, jumps, mpcCost) {
    const r = refPos(t);
    const rd = refVel(t);
    const ctrl = computeAttitudeControl(t, state, u, controllerType, params, scale);
    const posErrVec = sub3(state.p, r);
    const velErrVec = sub3(state.v, rd);
    const bound = admissibleBound(t, params);
    const component = componentBound(t, params);
    return {
        posErr: norm3(posErrVec),
        velErr: norm3(velErrVec),
        posErrVec,
        velErrVec,
        attitudeErrorDeg: ctrl.attitudeErrorDeg,
        attitudeTrace: Math.sqrt(Math.max(0, 3 - mat3Trace(ctrl.Re))) / 2,
        thrust: ctrl.thrust,
        thrustMargin: MPC_T_MAX - ctrl.thrust,
        muNorm: norm3(state.mu),
        mu: [...state.mu],
        muBound: bound,
        componentBound: component,
        muMargin: bound - norm3(state.mu),
        mpcNorm: norm3(u),
        mpcU: [...u],
        theta: controllerType === 'hybrid' ? state.theta : 0,
        jumps,
        alpha: scale.alpha,
        gamma: scale.gamma,
        gammaUpper: scale.gammaUpper,
        terminalTheta: params.terminalTheta,
        delta: scale.delta,
        mpcCost
    };
}

function createMpcBranch(controllerType) {
    let params = { ...MPC_DEFAULT_PARAMS };
    let scale = computeOuterLoopScale(params);
    let models = buildMpcModels(params, scale);
    let initialConfig = defaultInitialConfig();
    let state = initialStateFromConfig(initialConfig, params);
    let t = 0;
    let nextMpcTime = 0;
    let currentU = [0, 0, 0];
    let warm = null;
    let history = [];
    let running = false;
    let speed = 1;
    let rafId = null;
    let lastWallTime = null;
    let onUpdate = null;
    let jumps = 0;
    let mpcCost = 0;

    function rebuild() {
        scale = computeOuterLoopScale(params);
        models = buildMpcModels(params, scale);
        warm = null;
    }

    function solveMpcIfNeeded(force = false) {
        if (!force && t + 1e-9 < nextMpcTime) return;
        const sol = solveOuterMpc(state, t, models, params, warm);
        currentU = sol.u;
        warm = sol.warm;
        mpcCost = sol.cost;
        nextMpcTime = Math.floor(t / params.mpcDt + 1) * params.mpcDt;
    }

    function pushHistory(force = false) {
        const diag = diagnostics(t, state, currentU, controllerType, params, scale, jumps, mpcCost);
        if (force || history.length === 0 || t - history[history.length - 1].t >= 0.04) {
            history.push({
                t,
                p: [...state.p],
                Q: [...state.Q],
                ref: refPos(t),
                diag
            });
            if (history.length > 900) history = history.slice(-900);
        }
        return diag;
    }

    function init() {
        rebuild();
        state = initialStateFromConfig(initialConfig, params);
        t = 0;
        nextMpcTime = 0;
        currentU = [0, 0, 0];
        warm = null;
        jumps = 0;
        solveMpcIfNeeded(true);
        history = [];
        pushHistory(true);
        if (onUpdate) onUpdate();
    }

    function advance(dt) {
        const target = t + dt;
        while (t < target - 1e-10) {
            solveMpcIfNeeded();
            if (applyHybridJump(t, state, currentU, controllerType, params, scale)) jumps++;
            const step = Math.min(params.simDt, target - t);
            state = rk4Step(t, state, step, currentU, controllerType, params, scale);
            t += step;
            pushHistory();
        }
        if (onUpdate) onUpdate();
    }

    function loop(wallTime) {
        if (!running) return;
        if (lastWallTime === null) lastWallTime = wallTime;
        let elapsed = (wallTime - lastWallTime) / 1000;
        lastWallTime = wallTime;
        elapsed = Math.min(0.08, Math.max(0, elapsed));
        advance(elapsed * speed);
        rafId = requestAnimationFrame(loop);
    }

    function play() {
        if (running) return;
        running = true;
        lastWallTime = null;
        rafId = requestAnimationFrame(loop);
        if (onUpdate) onUpdate();
    }

    function pause() {
        running = false;
        if (rafId) {
            cancelAnimationFrame(rafId);
            rafId = null;
        }
        if (onUpdate) onUpdate();
    }

    function reset() {
        pause();
        init();
    }

    function setSpeed(next) {
        speed = Math.max(0.1, Math.min(8, Number(next) || 1));
    }

    function setParams(nextParams) {
        params = { ...params, ...nextParams };
        init();
    }

    function setInitialState(config) {
        initialConfig = {
            ...initialConfig,
            p: vector3(config?.p, initialConfig.p),
            v: vector3(config?.v, initialConfig.v),
            w: vector3(config?.w, initialConfig.w),
            attitudeMode: ['eq-e1', 'eq-e2', 'eq-e3', 'custom'].includes(config?.attitudeMode) ? config.attitudeMode : initialConfig.attitudeMode,
            eulerDeg: vector3(config?.eulerDeg, initialConfig.eulerDeg)
        };
        init();
    }

    function resetInitialState() {
        initialConfig = defaultInitialConfig();
        init();
    }

    function getState() {
        const diag = diagnostics(t, state, currentU, controllerType, params, scale, jumps, mpcCost);
        return {
            t,
            state: deepClone(state),
            diag,
            history: deepClone(history),
            running,
            speed,
            controllerType,
            params: deepClone(params),
            scale: deepClone(scale),
            jumpCount: jumps,
            initialState: deepClone(initialConfig)
        };
    }

    function setOnUpdate(fn) {
        onUpdate = fn;
    }

    init();

    return {
        init,
        play,
        pause,
        reset,
        setSpeed,
        setParams,
        setInitialState,
        resetInitialState,
        setOnUpdate,
        getState,
        getInitialState: () => deepClone(initialConfig)
    };
}

function createMpcComparisonSimulation() {
    const branches = {};
    let selectedControllers = [...MPC_CONTROLLER_TYPES];
    let running = false;
    let speed = 1;
    let onUpdate = null;
    let scheduled = false;

    function defer(fn) {
        if (typeof requestAnimationFrame === 'function') requestAnimationFrame(fn);
        else setTimeout(fn, 0);
    }

    function scheduleEmit() {
        if (!onUpdate || scheduled) return;
        scheduled = true;
        defer(() => {
            scheduled = false;
            onUpdate(snapshot());
        });
    }

    MPC_CONTROLLER_TYPES.forEach((type) => {
        branches[type] = createMpcBranch(type);
        branches[type].setOnUpdate(scheduleEmit);
    });

    function primaryType() {
        return selectedControllers.includes('hybrid') ? 'hybrid' : selectedControllers[0];
    }

    function snapshot() {
        const states = {};
        MPC_CONTROLLER_TYPES.forEach((type) => {
            states[type] = branches[type].getState();
        });
        const primary = states[primaryType()];
        return {
            t: selectedControllers.reduce((m, type) => Math.max(m, states[type]?.t || 0), 0),
            states,
            selectedControllers: [...selectedControllers],
            running,
            speed,
            state: primary.state,
            diag: primary.diag,
            history: primary.history,
            params: primary.params,
            scale: primary.scale,
            initialState: primary.initialState,
            jumpCount: primary.jumpCount
        };
    }

    function emit() {
        if (onUpdate) onUpdate(snapshot());
    }

    function play() {
        if (running) return;
        running = true;
        selectedControllers.forEach((type) => branches[type].play());
        emit();
    }

    function pause() {
        running = false;
        MPC_CONTROLLER_TYPES.forEach((type) => branches[type].pause());
        emit();
    }

    function reset() {
        const wasRunning = running;
        pause();
        MPC_CONTROLLER_TYPES.forEach((type) => branches[type].reset());
        if (wasRunning) play();
        else emit();
    }

    function setSpeed(next) {
        speed = Math.max(0.1, Math.min(8, Number(next) || 1));
        MPC_CONTROLLER_TYPES.forEach((type) => branches[type].setSpeed(speed));
        emit();
    }

    function setParams(nextParams) {
        const wasRunning = running;
        pause();
        MPC_CONTROLLER_TYPES.forEach((type) => branches[type].setParams(nextParams));
        if (wasRunning) play();
        else emit();
    }

    function setInitialState(config) {
        const wasRunning = running;
        pause();
        MPC_CONTROLLER_TYPES.forEach((type) => branches[type].setInitialState(config));
        if (wasRunning) play();
        else emit();
    }

    function resetInitialState() {
        const wasRunning = running;
        pause();
        MPC_CONTROLLER_TYPES.forEach((type) => branches[type].resetInitialState());
        if (wasRunning) play();
        else emit();
    }

    function setEnabledControllers(nextTypes) {
        const clean = MPC_CONTROLLER_TYPES.filter((type) => nextTypes.includes(type));
        if (clean.length === 0 || clean.join('|') === selectedControllers.join('|')) return;
        const wasRunning = running;
        pause();
        selectedControllers = clean;
        if (wasRunning) play();
        else emit();
    }

    function setOnUpdate(fn) {
        onUpdate = fn;
    }

    return {
        play,
        pause,
        reset,
        setSpeed,
        setParams,
        setInitialState,
        resetInitialState,
        setEnabledControllers,
        setOnUpdate,
        getState: snapshot,
        getInitialState: () => branches[primaryType()].getInitialState()
    };
}

window.createMpcComparisonSimulation = createMpcComparisonSimulation;
