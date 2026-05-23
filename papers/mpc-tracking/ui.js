// UI and telemetry charts for the MPC trajectory-tracking demo.

export function createMpcUI(sim, controlsContainer, dashboardContainer, sceneControlsContainer = null, initialContainer = null) {
    const CONTROLLERS = [
        { type: 'nonhybrid', label: 'MPC+Non-Hybrid', shortLabel: 'Non-Hybrid', color: '#70a7ff' },
        { type: 'hybrid', label: 'MPC+Hybrid', shortLabel: 'Hybrid', color: '#12b8a6' }
    ];

    controlsContainer.innerHTML = '';
    if (dashboardContainer) dashboardContainer.innerHTML = '';
    if (sceneControlsContainer) sceneControlsContainer.innerHTML = '';
    if (initialContainer) initialContainer.innerHTML = '';

    function el(tag, className, text) {
        const node = document.createElement(tag);
        if (className) node.className = className;
        if (text !== undefined) node.textContent = text;
        return node;
    }

    function formatNumber(value, digits = 2) {
        const n = Number(value);
        if (!Number.isFinite(n)) return '--';
        return n.toFixed(digits);
    }

    function trimNumber(value, digits = 4) {
        const n = Number(value);
        if (!Number.isFinite(n)) return '';
        return n.toFixed(digits).replace(/\.?0+$/, '');
    }

    function typesetMath() {
        if (window.MathJax?.typesetPromise) {
            window.MathJax.typesetPromise([controlsContainer, dashboardContainer, sceneControlsContainer, initialContainer].filter(Boolean)).catch(() => {});
        }
    }

    function makePanel(title, eyebrow, options = {}) {
        const panel = document.createElement(options.details ? 'details' : 'section');
        panel.className = ['control-panel', options.details ? 'control-panel--details' : '', options.compact ? 'control-panel--compact' : '']
            .filter(Boolean)
            .join(' ');
        if (options.open) panel.open = true;
        const header = el(options.details ? 'summary' : 'div', 'panel-heading');
        header.appendChild(el('h3', '', title));
        if (eyebrow) header.appendChild(el('span', 'panel-eyebrow', eyebrow));
        panel.appendChild(header);
        return panel;
    }

    function makeAnalysisPanel(title, eyebrow) {
        const panel = el('section', 'analysis-panel');
        const header = el('div', 'panel-heading');
        header.appendChild(el('h3', '', title));
        if (eyebrow) header.appendChild(el('span', 'panel-eyebrow', eyebrow));
        panel.appendChild(header);
        return panel;
    }

    function makeButton(text, className, onClick) {
        const btn = el('button', `btn ${className}`, text);
        btn.type = 'button';
        btn.addEventListener('click', onClick);
        return btn;
    }

    function makeSceneButton(text, className, onClick, title = text) {
        const btn = makeButton(text, className, onClick);
        btn.classList.add('scene-action-btn');
        btn.title = title;
        return btn;
    }

    function makeControllerToggles() {
        const wrap = el('div', 'controller-toggle-grid mpc-toggle-grid');
        const selected = new Set(sim.getState().selectedControllers || ['hybrid']);
        const buttons = {};

        function currentSelection() {
            return CONTROLLERS.map((def) => def.type).filter((type) => selected.has(type));
        }

        function refresh() {
            CONTROLLERS.forEach((def) => {
                const active = selected.has(def.type);
                buttons[def.type].classList.toggle('is-active', active);
                buttons[def.type].setAttribute('aria-pressed', active ? 'true' : 'false');
            });
        }

        CONTROLLERS.forEach((def) => {
            const button = el('button', 'controller-toggle');
            button.type = 'button';
            button.style.setProperty('--series', def.color);
            button.appendChild(el('span', 'toggle-dot'));
            button.appendChild(el('span', 'toggle-label', def.shortLabel));
            button.addEventListener('click', () => {
                if (selected.has(def.type)) {
                    if (selected.size === 1) return;
                    selected.delete(def.type);
                } else {
                    selected.add(def.type);
                }
                refresh();
                sim.setEnabledControllers(currentSelection());
            });
            buttons[def.type] = button;
            wrap.appendChild(button);
        });
        refresh();
        return wrap;
    }

    function makeSlider(def, onChange) {
        const row = el('div', 'slider-row');
        const head = el('div', 'slider-head');
        const label = el('label', '', def.label);
        label.htmlFor = def.key;
        const value = document.createElement('input');
        value.className = 'slider-current';
        value.type = 'number';
        value.min = def.min;
        value.max = def.max;
        value.step = def.step;
        value.value = trimNumber(def.initial, 4);
        head.appendChild(label);
        head.appendChild(value);

        const input = document.createElement('input');
        input.type = 'range';
        input.id = def.key;
        input.min = def.min;
        input.max = def.max;
        input.step = def.step;
        input.value = def.initial;

        const scale = el('div', 'slider-scale');
        scale.appendChild(el('span', '', String(def.min)));
        scale.appendChild(el('span', '', String(def.max)));

        const apply = (raw) => {
            const n = Number(raw);
            if (!Number.isFinite(n)) return;
            const v = Math.min(Number(def.max), Math.max(Number(def.min), n));
            input.value = v;
            value.value = trimNumber(v, 4);
            onChange(v);
        };
        input.addEventListener('input', () => apply(input.value));
        value.addEventListener('change', () => apply(value.value));
        value.addEventListener('keydown', (event) => {
            if (event.key === 'Enter') {
                apply(value.value);
                value.blur();
            }
        });

        row.appendChild(head);
        row.appendChild(input);
        row.appendChild(scale);
        return { row };
    }

    function applyParam(key, value) {
        const params = {};
        if (key === 'mpcIterations' || key === 'horizon') params[key] = Math.round(value);
        else params[key] = value;
        sim.setParams(params);
    }

    const speedSlider = makeSlider(
        { key: 'speed', label: 'speed', min: 0.1, max: 8, step: 0.1, initial: sim.getState().speed || 1 },
        (val) => sim.setSpeed(val)
    );

    if (sceneControlsContainer) {
        const algorithmTools = el('div', 'scene-tool scene-algorithm-tools');
        algorithmTools.appendChild(makeControllerToggles());
        sceneControlsContainer.appendChild(algorithmTools);

        const runTools = el('div', 'scene-tool scene-run-tools');
        runTools.appendChild(makeSceneButton('播放', 'btn-primary', () => sim.play(), '播放仿真'));
        runTools.appendChild(makeSceneButton('暂停', 'btn-secondary', () => sim.pause(), '暂停仿真'));
        runTools.appendChild(makeSceneButton('重置', 'btn-secondary', () => sim.reset(), '重置仿真'));
        sceneControlsContainer.appendChild(runTools);

        const speedTools = el('div', 'scene-tool scene-speed-tools');
        speedTools.appendChild(speedSlider.row);
        sceneControlsContainer.appendChild(speedTools);
    }

    const currentParams = sim.getState().params;
    const mpcPanel = makePanel('外环 MPC 参数', 'Outer Loop', { details: true, open: true });
    const mpcGrid = el('div', 'slider-grid');
    [
        { key: 'mpcDt', label: '\\(h\\) MPC', min: 0.02, max: 0.12, step: 0.01, initial: currentParams.mpcDt },
        { key: 'horizon', label: '\\(N\\) steps', min: 8, max: 50, step: 1, initial: currentParams.horizon },
        { key: 'gammaScale', label: '\\(\\gamma/\\gamma_{max}\\)', min: 0.05, max: 0.9, step: 0.05, initial: currentParams.gammaScale },
        { key: 'terminalTheta', label: '\\(\\Theta\\)', min: 1, max: 5, step: 0.1, initial: currentParams.terminalTheta }
    ].forEach((def) => mpcGrid.appendChild(makeSlider(def, (val) => applyParam(def.key, val)).row));
    mpcPanel.appendChild(mpcGrid);
    controlsContainer.appendChild(mpcPanel);

    const attitudePanel = makePanel('姿态环与混杂参数', 'Inner Loop', { details: true, open: true });
    const attitudeGrid = el('div', 'slider-grid');
    [
        { key: 'k_R', label: '\\(k_R\\)', min: 0.2, max: 5, step: 0.1, initial: currentParams.k_R },
        { key: 'k_w', label: '\\(k_\\omega\\)', min: 0.05, max: 2, step: 0.05, initial: currentParams.k_w },
        { key: 'k_theta', label: '\\(k_\\theta\\)', min: 1, max: 30, step: 1, initial: currentParams.k_theta },
        { key: 'thetaSetDeg', label: '\\(\\Theta_h\\) deg', min: 120, max: 178, step: 1, initial: currentParams.thetaSetDeg }
    ].forEach((def) => attitudeGrid.appendChild(makeSlider(def, (val) => applyParam(def.key, val)).row));
    attitudePanel.appendChild(attitudeGrid);
    controlsContainer.appendChild(attitudePanel);

    const initialFields = {};
    function makeField(label, key, type = 'text', step = 0.1, min = null, max = null) {
        const field = el('label', 'field');
        field.appendChild(el('span', '', label));
        const input = document.createElement('input');
        input.type = type;
        if (type === 'number') input.step = step;
        if (min !== null) input.min = min;
        if (max !== null) input.max = max;
        if (type === 'text') input.placeholder = '0, 0, 0';
        initialFields[key] = input;
        field.appendChild(input);
        return field;
    }

    function vectorText(v) {
        return v.map((x) => trimNumber(x)).join(', ');
    }

    function parseVector(key, fallback) {
        const raw = (initialFields[key]?.value || '').trim();
        const nums = raw
            .replace(/[，;；\[\]()]/g, ' ')
            .split(/[\s,]+/)
            .filter(Boolean)
            .map(Number);
        if (nums.length !== 3 || nums.some((n) => !Number.isFinite(n))) return fallback;
        return nums;
    }

    function localNormalize(v) {
        const n = Math.hypot(v[0], v[1], v[2]);
        return n < 1e-9 ? [1, 0, 0] : v.map((x) => x / n);
    }

    function localCross(a, b) {
        return [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]
        ];
    }

    function localMatMul(A, B) {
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

    function localRotAxis(theta, axis) {
        const u = localNormalize(axis);
        const [x, y, z] = u;
        const c = Math.cos(theta);
        const s = Math.sin(theta);
        const v = 1 - c;
        return [
            c + x*x*v, x*y*v - z*s, x*z*v + y*s,
            y*x*v + z*s, c + y*y*v, y*z*v - x*s,
            z*x*v - y*s, z*y*v + x*s, c + z*z*v
        ];
    }

    function matFromCols(x, y, z) {
        return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]];
    }

    function desiredRdAtZero() {
        const z = localNormalize([-1.2, 12, 13.81]);
        const xb = [1, 0, 0];
        const dot = xb[0] * z[0] + xb[1] * z[1] + xb[2] * z[2];
        const x = localNormalize([xb[0] - dot * z[0], xb[1] - dot * z[1], xb[2] - dot * z[2]]);
        const y = localCross(z, x);
        return matFromCols(x, y, z);
    }

    function matToEulerZyxDeg(R) {
        const pitch = Math.asin(Math.max(-1, Math.min(1, -R[6])));
        const cp = Math.cos(pitch);
        let roll;
        let yaw;
        if (Math.abs(cp) > 1e-7) {
            roll = Math.atan2(R[7], R[8]);
            yaw = Math.atan2(R[3], R[0]);
        } else {
            roll = 0;
            yaw = Math.atan2(-R[1], R[4]);
        }
        return [roll, pitch, yaw].map((x) => x * 180 / Math.PI);
    }

    const presetAttitudeEuler = (() => {
        const Rd0 = desiredRdAtZero();
        return {
            'eq-e1': matToEulerZyxDeg(localMatMul(Rd0, localRotAxis(Math.PI, [1, 0, 0]))),
            'eq-e2': matToEulerZyxDeg(localMatMul(Rd0, localRotAxis(Math.PI, [0, 1, 0]))),
            'eq-e3': matToEulerZyxDeg(localMatMul(Rd0, localRotAxis(Math.PI, [0, 0, 1])))
        };
    })();

    function setInitialField(key, value, isVector = false) {
        if (!initialFields[key]) return;
        initialFields[key].value = isVector ? vectorText(value) : trimNumber(value, 3);
    }

    function loadInitialForm(config = sim.getInitialState()) {
        const mode = config.attitudeMode || 'eq-e1';
        setInitialField('p', config.p, true);
        setInitialField('v', config.v, true);
        setInitialField('w', config.w, true);
        initialFields.attitudeMode.value = mode;
        setInitialField('eulerDeg', mode === 'custom' ? (config.eulerDeg || [0, 0, 0]) : presetAttitudeEuler[mode], true);
    }

    function readInitialForm() {
        return {
            p: parseVector('p', [-3, -2, 0]),
            v: parseVector('v', [0, 0, 0]),
            w: parseVector('w', [0, 0, 0]),
            attitudeMode: initialFields.attitudeMode.value,
            eulerDeg: parseVector('eulerDeg', [0, 0, 0])
        };
    }

    function makeFieldset(title, children, className = '') {
        const box = el('div', 'field-group');
        box.appendChild(el('h4', '', title));
        const grid = el('div', `field-grid ${className}`.trim());
        children.forEach((child) => grid.appendChild(child));
        box.appendChild(grid);
        return box;
    }

    function makeAttitudeModeField() {
        const field = el('label', 'field');
        field.appendChild(el('span', '', '初始姿态'));
        const select = document.createElement('select');
        [
            ['eq-e1', '不稳定平衡点 e1'],
            ['eq-e2', '不稳定平衡点 e2'],
            ['eq-e3', '不稳定平衡点 e3'],
            ['custom', '自定义欧拉角']
        ].forEach(([value, label]) => {
            const option = document.createElement('option');
            option.value = value;
            option.textContent = label;
            select.appendChild(option);
        });
        initialFields.attitudeMode = select;
        select.addEventListener('change', () => {
            if (select.value !== 'custom') {
                setInitialField('eulerDeg', presetAttitudeEuler[select.value], true);
            }
        });
        field.appendChild(select);
        return field;
    }

    const initialPanel = makePanel('初始状态', 'Initial State', { details: true, open: true });
    const initialBody = el('div', 'initial-panel-body');
    const translationBox = makeFieldset('平移状态 \\(p,v\\)', [
        makeField('\\(p(0)\\)', 'p'),
        makeField('\\(v(0)\\)', 'v')
    ], 'initial-translation-grid');
    translationBox.classList.add('initial-row-translation');
    initialBody.appendChild(translationBox);

    const attitudeBox = makeFieldset('姿态与角速度', [
        makeAttitudeModeField(),
        makeField('Euler deg \\((\\phi,\\theta,\\psi)\\)', 'eulerDeg'),
        makeField('\\(\\omega(0)\\)', 'w')
    ], 'initial-attitude-grid');
    attitudeBox.classList.add('initial-row-attitude');
    initialBody.appendChild(attitudeBox);
    initialFields.eulerDeg.addEventListener('input', () => {
        if (initialFields.attitudeMode.value !== 'custom') {
            initialFields.attitudeMode.value = 'custom';
        }
    });
    const initialActions = el('div', 'initial-actions');
    initialActions.appendChild(makeButton('恢复论文初值', 'btn-secondary', () => {
        const defaults = window.defaultInitialConfig();
        loadInitialForm(defaults);
        sim.setInitialState(defaults);
    }));
    initialActions.appendChild(makeButton('保存并重置', 'btn-primary', () => {
        const config = readInitialForm();
        loadInitialForm(config);
        sim.setInitialState(config);
    }));
    initialBody.appendChild(initialActions);
    initialPanel.appendChild(initialBody);
    (initialContainer || controlsContainer).appendChild(initialPanel);
    loadInitialForm();

    function makeDashboard(container) {
        if (!container) return { update: () => {} };

        const summaryPanel = makeAnalysisPanel('算法状态对比', 'Live Comparison');
        const cardsWrap = el('div', 'controller-status-grid');
        const cards = {};
        CONTROLLERS.forEach((def) => {
            const card = el('article', 'controller-status-card');
            card.style.setProperty('--series', def.color);
            const top = el('div', 'controller-card-top');
            top.appendChild(el('span', 'toggle-dot'));
            top.appendChild(el('strong', '', def.label));
            card.appendChild(top);
            const values = el('div', 'controller-card-values');
            const pos = makeCardMetric('位置误差');
            const att = makeCardMetric('姿态误差');
            const margin = makeCardMetric('μ约束裕度');
            const jumps = makeCardMetric('混杂状态');
            values.appendChild(pos);
            values.appendChild(att);
            values.appendChild(margin);
            values.appendChild(jumps);
            card.appendChild(values);
            cards[def.type] = { card, pos, att, margin, jumps };
            cardsWrap.appendChild(card);
        });
        summaryPanel.appendChild(cardsWrap);
        container.appendChild(summaryPanel);

        function makeCardMetric(label) {
            const cell = el('span', 'status-cell');
            cell.appendChild(el('small', '', label));
            cell.appendChild(el('b', '', '--'));
            return cell;
        }

        function setCardMetric(cell, value) {
            const valueNode = cell.querySelector('b');
            if (valueNode) valueNode.textContent = value;
            else cell.textContent = value;
        }

        const scalePanel = makeAnalysisPanel('尺度因子', '\\(\\alpha,\\gamma\\)');
        const scaleFactorRow = el('div', 'scale-factor-row');
        const alphaMetric = el('span', 'scale-factor-item', 'α: --');
        const gammaMetric = el('span', 'scale-factor-item', 'γ: --');
        scaleFactorRow.appendChild(alphaMetric);
        scaleFactorRow.appendChild(gammaMetric);
        scalePanel.appendChild(scaleFactorRow);
        container.appendChild(scalePanel);

        const chartGrid = el('div', 'chart-grid');
        function makeAxisSeries(axis, selected, simState) {
            const axisNames = ['x', 'y', 'z'];
            const series = [];
            const paperColors = {
                hybridMu: ['#ff7f0e', '#d62728', '#e377c2'],
                hybridU: ['#ffbb78', '#ff9896', '#f7b6d2'],
                nonhybridMu: ['#1f77b4', '#2ca02c', '#17becf'],
                nonhybridU: ['#729ece', '#98df8a', '#9edae5']
            };
            const defs = [
                { type: 'hybrid', mu: paperColors.hybridMu[axis], u: paperColors.hybridU[axis], prefix: `${axisNames[axis]}-Hybrid` },
                { type: 'nonhybrid', mu: paperColors.nonhybridMu[axis], u: paperColors.nonhybridU[axis], prefix: `${axisNames[axis]}-Non-Hybrid` }
            ];
            defs.forEach((def) => {
                if (!selected.has(def.type)) return;
                const history = simState.states?.[def.type]?.history || [];
                series.push({
                    label: `${def.prefix} μd`,
                    color: def.mu,
                    points: history.map((p) => ({ t: p.t, y: p.diag?.mu?.[axis] })).filter(validPoint)
                });
                series.push({
                    label: `${def.prefix} uMPC`,
                    color: def.u,
                    dash: [5, 4],
                    step: true,
                    points: history.map((p) => ({ t: p.t, y: p.diag?.mpcU?.[axis] })).filter(validPoint)
                });
            });
            const primary = simState.states?.[simState.selectedControllers?.[0] || 'hybrid']?.history || [];
            series.push({
                label: '+B',
                color: '#f2a23a',
                dash: [6, 5],
                points: primary.map((p) => ({ t: p.t, y: p.diag?.componentBound })).filter(validPoint)
            });
            series.push({
                label: '-B',
                color: '#f2a23a',
                dash: [6, 5],
                points: primary.map((p) => ({ t: p.t, y: -(p.diag?.componentBound || 0) })).filter(validPoint)
            });
            return series;
        }

        const chartConfigs = [
            {
                title: '\\(\\|\\tilde p\\|\\)',
                unit: '\\(\\mathrm{m}\\)',
                column: 'error',
                value: (point) => point.diag?.posErr
            },
            {
                title: '\\(\\|\\tilde v\\|\\)',
                unit: '\\(\\mathrm{m/s}\\)',
                column: 'error',
                value: (point) => point.diag?.velErr
            },
            {
                title: '\\(\\|\\tilde R\\|_I\\)',
                unit: '',
                column: 'error',
                value: (point) => point.diag?.attitudeTrace
            },
            {
                title: 'X-axis \\(\\mu_d\\) / \\(u_{MPC}\\)',
                unit: '',
                column: 'axis',
                className: 'axis-chart',
                makeSeries: (simState, selected) => makeAxisSeries(0, selected, simState)
            },
            {
                title: 'Y-axis \\(\\mu_d\\) / \\(u_{MPC}\\)',
                unit: '',
                column: 'axis',
                className: 'axis-chart',
                makeSeries: (simState, selected) => makeAxisSeries(1, selected, simState)
            },
            {
                title: 'Z-axis \\(\\mu_d\\) / \\(u_{MPC}\\)',
                unit: '',
                column: 'axis',
                className: 'axis-chart',
                makeSeries: (simState, selected) => makeAxisSeries(2, selected, simState)
            }
        ];

        const errorColumn = el('div', 'chart-column chart-column-errors');
        const axisColumn = el('div', 'chart-column chart-column-axis');
        chartGrid.appendChild(errorColumn);
        chartGrid.appendChild(axisColumn);

        const chartItems = chartConfigs.map((config) => {
            const card = makeAnalysisPanel(config.title, config.unit);
            if (config.className) card.classList.add(config.className);
            const canvas = document.createElement('canvas');
            canvas.className = 'telemetry-chart';
            card.appendChild(canvas);
            (config.column === 'axis' ? axisColumn : errorColumn).appendChild(card);
            return { config, canvas };
        });
        container.appendChild(chartGrid);

        function makeMetric(label) {
            const node = el('div', 'metric');
            const value = el('div', 'metric-value', '--');
            const title = el('div', 'metric-label', label);
            node.appendChild(value);
            node.appendChild(title);
            return { node, value };
        }

        function validPoint(point) {
            return Number.isFinite(point.t) && Number.isFinite(point.y);
        }

        function updateCards(simState) {
            const selected = new Set(simState.selectedControllers || []);
            CONTROLLERS.forEach((def) => {
                const branch = simState.states?.[def.type];
                const card = cards[def.type];
                const diag = branch?.diag;
                card.card.classList.toggle('is-disabled', !selected.has(def.type));
                setCardMetric(card.pos, `${formatNumber(diag?.posErr, 3)} m`);
                setCardMetric(card.att, `${formatNumber(diag?.attitudeErrorDeg, 1)} deg`);
                setCardMetric(card.margin, `${formatNumber(diag?.muMargin, 2)}`);
                setCardMetric(card.jumps, def.type === 'hybrid' ? `${branch?.jumpCount || 0} jumps` : 'continuous');
            });
        }

        function drawEmpty(ctx, width, height) {
            ctx.fillStyle = 'rgba(151, 164, 174, 0.72)';
            ctx.font = '13px Segoe UI, Microsoft YaHei, sans-serif';
            ctx.textAlign = 'center';
            ctx.fillText('等待仿真数据', width / 2, height / 2);
        }

        function drawLineChart(canvas, config, simState) {
            const rect = canvas.getBoundingClientRect();
            const width = Math.max(280, Math.floor(rect.width));
            const height = Math.max(104, Math.floor(rect.height));
            const dpr = Math.min(window.devicePixelRatio || 1, 2);
            if (canvas.width !== Math.floor(width * dpr) || canvas.height !== Math.floor(height * dpr)) {
                canvas.width = Math.floor(width * dpr);
                canvas.height = Math.floor(height * dpr);
            }
            const ctx = canvas.getContext('2d');
            ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            ctx.clearRect(0, 0, width, height);

            const selected = new Set(simState.selectedControllers || []);
            const series = (config.makeSeries
                ? config.makeSeries(simState, selected)
                : CONTROLLERS.filter((def) => selected.has(def.type)).map((def) => {
                    const history = simState.states?.[def.type]?.history || [];
                    return {
                        label: def.shortLabel,
                        color: def.color,
                        points: history.map((p) => ({ t: p.t, y: config.value(p) })).filter(validPoint)
                    };
                }))
                .filter((item) => item.points.length > 1);

            if (!series.length) {
                drawEmpty(ctx, width, height);
                return;
            }

            const allPoints = series.flatMap((item) => item.points);
            const latestT = Math.max(...allPoints.map((p) => p.t), 0.01);
            const tMax = latestT <= 10 ? 10 : latestT;
            const tMin = Math.max(0, tMax - 10);
            const visibleSeries = series.map((item) => ({
                ...item,
                points: item.points.filter((point) => point.t >= tMin && point.t <= tMax)
            })).filter((item) => item.points.length > 1);
            const visiblePoints = visibleSeries.flatMap((item) => item.points);
            const yValues = visiblePoints.map((p) => p.y);
            const yMinRaw = Math.min(...yValues);
            const yMaxRaw = Math.max(...yValues);
            const crossesZero = yMinRaw < 0 && yMaxRaw > 0;
            const yAbs = Math.max(Math.abs(yMinRaw), Math.abs(yMaxRaw), 1);
            const yMin = crossesZero ? -1.12 * yAbs : Math.min(0, yMinRaw);
            const yMax = crossesZero ? 1.12 * yAbs : (yMaxRaw <= yMin ? yMin + 1 : yMaxRaw * 1.12);
            const plot = { left: 46, right: 14, top: 16, bottom: 30 };
            const plotW = width - plot.left - plot.right;
            const plotH = height - plot.top - plot.bottom;
            const tSpan = 10;
            const ySpan = Math.max(0.001, yMax - yMin);

            ctx.strokeStyle = 'rgba(255, 255, 255, 0.09)';
            ctx.lineWidth = 1;
            ctx.fillStyle = 'rgba(151, 164, 174, 0.8)';
            ctx.font = '11px Segoe UI, Microsoft YaHei, sans-serif';
            ctx.textAlign = 'right';
            ctx.textBaseline = 'middle';
            for (let i = 0; i <= 4; i++) {
                const y = plot.top + plotH * i / 4;
                const val = yMax - ySpan * i / 4;
                ctx.beginPath();
                ctx.moveTo(plot.left, y);
                ctx.lineTo(width - plot.right, y);
                ctx.stroke();
                ctx.fillText(formatNumber(val, val >= 10 ? 0 : 2), plot.left - 8, y);
            }

            ctx.textAlign = 'center';
            ctx.textBaseline = 'top';
            for (let i = 0; i <= 3; i++) {
                const x = plot.left + plotW * i / 3;
                const val = tMin + tSpan * i / 3;
                ctx.fillText(`${formatNumber(val, 1)}s`, x, height - plot.bottom + 9);
            }

            ctx.strokeStyle = 'rgba(255, 255, 255, 0.24)';
            ctx.beginPath();
            ctx.moveTo(plot.left, plot.top);
            ctx.lineTo(plot.left, plot.top + plotH);
            ctx.lineTo(plot.left + plotW, plot.top + plotH);
            ctx.stroke();

            visibleSeries.forEach((item) => {
                ctx.strokeStyle = item.color;
                ctx.lineWidth = item.dash ? 1.6 : 2.2;
                ctx.setLineDash(item.dash || []);
                ctx.beginPath();
                item.points.forEach((point, index) => {
                    const x = plot.left + ((point.t - tMin) / tSpan) * plotW;
                    const y = plot.top + (1 - (point.y - yMin) / ySpan) * plotH;
                    if (index === 0) ctx.moveTo(x, y);
                    else if (item.step) {
                        const prev = item.points[index - 1];
                        const px = plot.left + ((prev.t - tMin) / tSpan) * plotW;
                        const py = plot.top + (1 - (prev.y - yMin) / ySpan) * plotH;
                        ctx.lineTo(x, py);
                        ctx.lineTo(x, y);
                    } else ctx.lineTo(x, y);
                });
                ctx.stroke();
                ctx.setLineDash([]);
            });
        }

        function update(simState) {
            updateCards(simState);
            const diag = simState.diag || {};
            alphaMetric.textContent = `α: ${formatNumber(diag.alpha, 3)}`;
            gammaMetric.textContent = `γ: ${formatNumber(diag.gamma, 4)}`;
            chartItems.forEach((item) => drawLineChart(item.canvas, item.config, simState));
        }

        return { update };
    }

    const dashboard = makeDashboard(dashboardContainer);

    function updateStatus() {
        dashboard.update(sim.getState());
        setTimeout(updateStatus, 180);
    }

    updateStatus();
    setTimeout(typesetMath, 0);
    setTimeout(typesetMath, 800);

    return {
        refresh: () => dashboard.update(sim.getState())
    };
}
