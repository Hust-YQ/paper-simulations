// UI control panel and telemetry dashboard for the UAV tracking demo
export function createUI(sim, controlsContainer, dashboardContainer, sceneControlsContainer = null, initialContainer = null) {
    const CONTROLLERS = [
        { type: 'nonhybrid', label: 'Non-hybrid', shortLabel: 'Non', color: '#70a7ff' },
        { type: 'hybrid', label: 'Hybrid', shortLabel: 'Hybrid', color: '#12b8a6' },
        { type: 'smooth', label: 'Smooth-hybrid', shortLabel: 'Smooth', color: '#ff6b6b' }
    ];

    controlsContainer.innerHTML = '';
    if (dashboardContainer) dashboardContainer.innerHTML = '';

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
        const wrap = el('div', 'controller-toggle-grid');
        const selected = new Set(sim.getState().selectedControllers || ['hybrid']);
        const buttons = {};

        function currentSelection() {
            return CONTROLLERS
                .map((def) => def.type)
                .filter((type) => selected.has(type));
        }

        function refreshButtons() {
            CONTROLLERS.forEach((def) => {
                const active = selected.has(def.type);
                buttons[def.type].classList.toggle('is-active', active);
                buttons[def.type].setAttribute('aria-pressed', active ? 'true' : 'false');
            });
        }

        CONTROLLERS.forEach((def) => {
            const button = el('button', 'controller-toggle');
            button.type = 'button';
            button.dataset.value = def.type;
            button.style.setProperty('--series', def.color);
            button.setAttribute('aria-pressed', selected.has(def.type) ? 'true' : 'false');
            button.appendChild(el('span', 'toggle-dot'));
            button.appendChild(el('span', 'toggle-label', def.label));
            button.addEventListener('click', () => {
                if (selected.has(def.type)) {
                    if (selected.size === 1) return;
                    selected.delete(def.type);
                } else {
                    selected.add(def.type);
                }
                refreshButtons();
                sim.setEnabledControllers(currentSelection());
            });
            buttons[def.type] = button;
            wrap.appendChild(button);
        });

        refreshButtons();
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
        value.title = '可直接输入数值';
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

        const clampValue = (raw) => {
            const n = Number(raw);
            if (!Number.isFinite(n)) return null;
            return Math.min(Number(def.max), Math.max(Number(def.min), n));
        };

        const applyValue = (raw) => {
            const v = clampValue(raw);
            if (v === null) {
                value.value = trimNumber(input.value, 4);
                return;
            }
            input.value = v;
            value.value = trimNumber(v, 4);
            onChange(v);
        };

        input.addEventListener('input', () => {
            applyValue(input.value);
        });

        value.addEventListener('change', () => {
            applyValue(value.value);
        });

        value.addEventListener('keydown', (event) => {
            if (event.key === 'Enter') {
                applyValue(value.value);
                value.blur();
            }
        });

        row.appendChild(head);
        row.appendChild(input);
        row.appendChild(scale);

        return {
            row,
            setValue: (v) => {
                input.value = v;
                value.value = trimNumber(v, 4);
            }
        };
    }

    const paperInitialState = {
        p: [0, 0, 0],
        v: [0, 0, 0],
        Q: [-Math.SQRT1_2, 0, 0, Math.SQRT1_2],
        Omega: [0, 0, 0],
        h: 1,
        h_hat: 1
    };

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

    function setInitialField(key, value, isVector = false) {
        if (!initialFields[key]) return;
        initialFields[key].value = isVector ? vectorText(value) : trimNumber(value, key.startsWith('q') ? 4 : 2);
    }

    function normalizeInitialQ(q) {
        if (!q.every((v) => Number.isFinite(v))) return [1, 0, 0, 0];
        const n = Math.hypot(q[0], q[1], q[2], q[3]);
        if (n < 1e-9) return [1, 0, 0, 0];
        return q.map((v) => v / n);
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

    function loadInitialForm(nextState) {
        const x0 = nextState || sim.getInitialState();
        setInitialField('p', x0.p, true);
        setInitialField('v', x0.v, true);
        setInitialField('omega', x0.Omega, true);
        setInitialField('q0', x0.Q[0]);
        setInitialField('q', [x0.Q[1], x0.Q[2], x0.Q[3]], true);
        initialFields.h.value = x0.h < 0 ? '-1' : '1';
        setInitialField('h_hat', x0.h_hat);
    }

    function readInitialForm() {
        const value = (key, fallback = 0) => {
            const n = Number(initialFields[key].value);
            return Number.isFinite(n) ? n : fallback;
        };
        const q = parseVector('q', [0, 0, 0]);
        return {
            p: parseVector('p', [0, 0, 0]),
            v: parseVector('v', [0, 0, 0]),
            Omega: parseVector('omega', [0, 0, 0]),
            Q: normalizeInitialQ([value('q0'), q[0], q[1], q[2]]),
            h: initialFields.h.value === '-1' ? -1 : 1,
            h_hat: value('h_hat')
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

    function makeHybridInitialControls() {
        const hybridGrid = el('div', 'field-grid field-grid-hybrid');
        const hField = el('label', 'field');
        hField.appendChild(el('span', '', '\\(h\\)'));
        const hSelect = document.createElement('select');
        ['1', '-1'].forEach((v) => {
            const option = document.createElement('option');
            option.value = v;
            option.textContent = v;
            hSelect.appendChild(option);
        });
        initialFields.h = hSelect;
        hField.appendChild(hSelect);
        hybridGrid.appendChild(hField);
        hybridGrid.appendChild(makeField('\\(\\hat h\\)', 'h_hat', 'number', 0.1, -1, 1));
        return hybridGrid;
    }

    function saveInitialStateFromPanel() {
        const nextInitialState = readInitialForm();
        loadInitialForm(nextInitialState);
        sim.setInitialState(nextInitialState);
    }

    function applyParam(key, val) {
        const current = sim.getState().params;
        const params = {};
        if (key.startsWith('Kp')) {
            const axis = key === 'Kp_x' ? 0 : key === 'Kp_y' ? 1 : 2;
            const Kp = [...current.Kp];
            Kp[axis] = val;
            params.Kp = Kp;
        } else if (key === 'Komega') {
            params.K_Omega = [val, val, val];
        } else if (key === 'delta') {
            params.delta = val;
        } else {
            params[key] = val;
        }
        sim.setParams(params);
    }

    function attitudeDeg(q0) {
        const n = Math.abs(Number(q0));
        if (!Number.isFinite(n)) return null;
        return 2 * Math.acos(Math.min(1, n)) * 180 / Math.PI;
    }

    function pointDistance(a, b) {
        if (!a || !b) return null;
        return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    }

    function makeDashboard(container) {
        if (!container) {
            return { update: () => {} };
        }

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
            const pos = el('span', '', '-- m');
            const att = el('span', '', '-- deg');
            const jumps = el('span', '', '0 jumps');
            const hybrid = el('span', '', '--');
            values.appendChild(pos);
            values.appendChild(att);
            values.appendChild(jumps);
            values.appendChild(hybrid);
            card.appendChild(values);

            cards[def.type] = { card, pos, att, jumps, hybrid };
            cardsWrap.appendChild(card);
        });

        summaryPanel.appendChild(cardsWrap);
        container.appendChild(summaryPanel);

        const chartGrid = el('div', 'chart-grid');
        const chartConfigs = [
            {
                title: '\\(\\|\\tilde p\\|\\)',
                unit: '\\(\\mathrm{m}\\)',
                value: (point) => point.diag?.posErr ?? pointDistance(point.p, point.ref)
            },
            {
                title: '\\(\\tilde q_0\\)',
                unit: '',
                value: (point) => point.diag?.q_tilde0,
                yRange: [-1.05, 1.05]
            },
            {
                title: '\\(\\|\\tilde v\\|\\)',
                unit: '\\(\\mathrm{m/s}\\)',
                value: (point) => point.diag?.velErr
            },
            {
                title: '\\(h\\) 与 \\(\\hat h\\)',
                unit: '',
                yRange: [-1.15, 1.15],
                makeSeries: (simState, selected) => {
                    const mk = (type, label, color, dash, value) => {
                        if (!selected.has(type)) return null;
                        const history = simState.states?.[type]?.history || [];
                        const points = history
                            .map((point) => ({ t: point.t, y: value(point) }))
                            .filter((point) => Number.isFinite(point.t) && Number.isFinite(point.y));
                        return { label, color, dash, points };
                    };
                    return [
                        mk('hybrid', 'Hybrid h', '#12b8a6', [], (point) => point.diag?.h),
                        mk('smooth', 'Smooth h', '#ff6b6b', [], (point) => point.diag?.h),
                        mk('smooth', 'Smooth h_hat', '#ff6b6b', [6, 5], (point) => point.diag?.h_hat),
                    ].filter(Boolean);
                }
            }
        ];

        const chartItems = chartConfigs.map((config) => {
            const card = makeAnalysisPanel(config.title, config.unit);
            const canvas = document.createElement('canvas');
            canvas.className = 'telemetry-chart';
            card.appendChild(canvas);
            chartGrid.appendChild(card);
            return { config, canvas };
        });
        container.appendChild(chartGrid);

        function latestDiag(branch) {
            if (branch?.diag) return branch.diag;
            const history = branch?.history || [];
            for (let i = history.length - 1; i >= 0; i--) {
                if (history[i].diag) return history[i].diag;
            }
            return null;
        }

        function fallbackPosErr(branch) {
            const x = branch?.state;
            if (!x || typeof window.refPos !== 'function') return null;
            return pointDistance(x.p, window.refPos(branch.t || 0));
        }

        function updateCards(simState) {
            const selected = new Set(simState.selectedControllers || []);
            CONTROLLERS.forEach((def) => {
                const branch = simState.states?.[def.type];
                const card = cards[def.type];
                const diag = latestDiag(branch);
                const isActive = selected.has(def.type);
                const posErr = diag?.posErr ?? fallbackPosErr(branch);
                const attErr = attitudeDeg(diag?.q_tilde0);
                const x = branch?.state;

                card.card.classList.toggle('is-disabled', !isActive);
                card.pos.textContent = `${formatNumber(posErr, 3)} m`;
                card.att.textContent = `${formatNumber(attErr, 1)} deg`;
                card.jumps.textContent = `${branch?.jumpCount || 0} jumps`;
                if (def.type === 'nonhybrid') {
                    card.hybrid.textContent = 'continuous';
                } else if (def.type === 'smooth') {
                    card.hybrid.textContent = x ? `h=${x.h} / ĥ=${formatNumber(x.h_hat, 2)}` : '--';
                } else {
                    card.hybrid.textContent = x ? `h=${x.h}` : '--';
                }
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
            const height = Math.max(96, Math.floor(rect.height));
            const dpr = Math.min(window.devicePixelRatio || 1, 2);
            const targetW = Math.floor(width * dpr);
            const targetH = Math.floor(height * dpr);
            if (canvas.width !== targetW || canvas.height !== targetH) {
                canvas.width = targetW;
                canvas.height = targetH;
            }

            const ctx = canvas.getContext('2d');
            ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            ctx.clearRect(0, 0, width, height);

            const selected = new Set(simState.selectedControllers || []);
            const series = (config.makeSeries
                ? config.makeSeries(simState, selected)
                : CONTROLLERS
                    .filter((def) => selected.has(def.type))
                    .map((def) => {
                        const history = simState.states?.[def.type]?.history || [];
                        const points = history
                            .map((point) => ({ t: point.t, y: config.value(point) }))
                            .filter((point) => Number.isFinite(point.t) && Number.isFinite(point.y));
                        return { label: def.label, color: def.color, dash: [], points };
                    }))
                .filter((item) => item.points.length > 1);

            if (!series.length) {
                drawEmpty(ctx, width, height);
                return;
            }

            const allPoints = series.flatMap((item) => item.points);
            const tMax = Math.max(...allPoints.map((point) => point.t));
            const tMin = Math.max(0, tMax - 24);
            const visibleSeries = series.map((item) => ({
                ...item,
                points: item.points.filter((point) => point.t >= tMin)
            })).filter((item) => item.points.length > 1);
            const visiblePoints = visibleSeries.flatMap((item) => item.points);
            if (!visiblePoints.length) {
                drawEmpty(ctx, width, height);
                return;
            }

            const yValues = visiblePoints.map((point) => point.y);
            const yMinRaw = Math.min(...yValues);
            const yMaxRaw = Math.max(...yValues);
            const yMin = config.yRange ? config.yRange[0] : Math.min(0, yMinRaw);
            const yMax = config.yRange ? config.yRange[1] : (yMaxRaw <= 0 ? 1 : yMaxRaw * 1.12);
            const plot = { left: 46, right: 14, top: 16, bottom: 30 };
            const plotW = width - plot.left - plot.right;
            const plotH = height - plot.top - plot.bottom;
            const tSpan = Math.max(0.001, tMax - tMin);
            const ySpan = Math.max(0.001, yMax - yMin);

            ctx.strokeStyle = 'rgba(255, 255, 255, 0.09)';
            ctx.lineWidth = 1;
            ctx.fillStyle = 'rgba(151, 164, 174, 0.8)';
            ctx.font = '11px Segoe UI, Microsoft YaHei, sans-serif';
            ctx.textAlign = 'right';
            ctx.textBaseline = 'middle';

            for (let i = 0; i <= 4; i++) {
                const y = plot.top + (plotH * i / 4);
                const val = yMax - (ySpan * i / 4);
                ctx.beginPath();
                ctx.moveTo(plot.left, y);
                ctx.lineTo(width - plot.right, y);
                ctx.stroke();
                ctx.fillText(formatNumber(val, val >= 10 ? 0 : 2), plot.left - 8, y);
            }

            ctx.textAlign = 'center';
            ctx.textBaseline = 'top';
            for (let i = 0; i <= 3; i++) {
                const x = plot.left + (plotW * i / 3);
                const val = tMin + (tSpan * i / 3);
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
                ctx.lineWidth = 2.2;
                ctx.setLineDash(item.dash || []);
                ctx.beginPath();
                item.points.forEach((point, index) => {
                    const x = plot.left + ((point.t - tMin) / tSpan) * plotW;
                    const y = plot.top + (1 - (point.y - yMin) / ySpan) * plotH;
                    if (index === 0) ctx.moveTo(x, y);
                    else ctx.lineTo(x, y);
                });
                ctx.stroke();
                ctx.setLineDash([]);
            });

            if (config.makeSeries) {
                ctx.font = '10px Segoe UI, Microsoft YaHei, sans-serif';
                ctx.textAlign = 'left';
                ctx.textBaseline = 'top';
                let lx = plot.left + 4;
                visibleSeries.forEach((item) => {
                    ctx.strokeStyle = item.color;
                    ctx.setLineDash(item.dash || []);
                    ctx.beginPath();
                    ctx.moveTo(lx, plot.top + 4);
                    ctx.lineTo(lx + 18, plot.top + 4);
                    ctx.stroke();
                    ctx.setLineDash([]);
                    ctx.fillStyle = 'rgba(237, 242, 244, 0.76)';
                    ctx.fillText(item.label, lx + 23, plot.top - 2);
                    lx += item.label.length * 6 + 48;
                });
            }
        }

        function update(simState) {
            updateCards(simState);
            chartItems.forEach((item) => drawLineChart(item.canvas, item.config, simState));
        }

        return { update };
    }

    const speedSlider = makeSlider(
        { key: 'speed', label: 'speed', min: 0.1, max: 10, step: 0.1, initial: sim.getState().speed || 1 },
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
    } else {
        const modePanel = makePanel('控制算法', '点击切换', { compact: true });
        modePanel.appendChild(makeControllerToggles());
        controlsContainer.appendChild(modePanel);

        const runPanel = makePanel('仿真控制', 'Run', { compact: true });
        const runRow = el('div', 'btn-row');
        runRow.appendChild(makeButton('播放', 'btn-primary', () => sim.play()));
        runRow.appendChild(makeButton('暂停', 'btn-secondary', () => sim.pause()));
        runRow.appendChild(makeButton('重置', 'btn-secondary', () => sim.reset()));
        runPanel.appendChild(runRow);
        controlsContainer.appendChild(runPanel);

        const speedPanel = makePanel('播放速度', 'Timeline', { compact: true });
        speedPanel.appendChild(speedSlider.row);
        controlsContainer.appendChild(speedPanel);
    }

    const currentParams = sim.getState().params;
    const positionPanel = makePanel('位置环参数', 'Outer Loop', { details: true, open: true });
    const positionGrid = el('div', 'slider-grid');
    [
        { key: 'Kp_x', label: '\\(K_{p,x}\\)', min: 1, max: 20, step: 0.5, initial: currentParams.Kp[0] },
        { key: 'Kp_y', label: '\\(K_{p,y}\\)', min: 1, max: 20, step: 0.5, initial: currentParams.Kp[1] },
        { key: 'Kp_z', label: '\\(K_{p,z}\\)', min: 1, max: 20, step: 0.5, initial: currentParams.Kp[2] },
        { key: 'kv', label: '\\(k_v\\)', min: 0.5, max: 20, step: 0.5, initial: currentParams.kv },
    ].forEach((def) => {
        const slider = makeSlider(def, (val) => applyParam(def.key, val));
        positionGrid.appendChild(slider.row);
    });
    positionPanel.appendChild(positionGrid);
    controlsContainer.appendChild(positionPanel);

    const attitudePanel = makePanel('姿态环与混杂参数', 'Inner Loop', { details: true, open: true });
    const attitudeGrid = el('div', 'slider-grid');
    [
        { key: 'kq', label: '\\(k_q\\)', min: 5, max: 100, step: 1, initial: currentParams.kq },
        { key: 'Komega', label: '\\(K_\\Omega\\)', min: 1, max: 30, step: 0.5, initial: currentParams.K_Omega[0] },
        { key: 'kh', label: '\\(k_h\\)', min: 1, max: 2000, step: 1, initial: currentParams.kh },
        { key: 'delta', label: '\\(\\delta\\)', min: 0.05, max: 0.5, step: 0.01, initial: currentParams.delta },
    ].forEach((def) => {
        const slider = makeSlider(def, (val) => applyParam(def.key, val));
        attitudeGrid.appendChild(slider.row);
    });
    attitudePanel.appendChild(attitudeGrid);
    controlsContainer.appendChild(attitudePanel);

    const initialPanel = makePanel('初始状态', 'Initial State', { details: true, open: true });
    const initialBody = el('div', 'initial-panel-body');
    initialBody.appendChild(makeFieldset('平移状态 \\(p,v\\)', [
        makeField('\\(p(0)\\)', 'p'),
        makeField('\\(v(0)\\)', 'v')
    ], 'field-grid-compact'));
    initialBody.appendChild(makeFieldset('姿态四元数 \\(Q(0)\\)', [
        makeField('\\(q_0\\)', 'q0', 'number', 0.01),
        makeField('\\(q\\)', 'q')
    ], 'field-grid-quat compact'));
    initialBody.appendChild(makeFieldset('角速度 \\(\\Omega\\)', [
        makeField('\\(\\Omega(0)\\)', 'omega')
    ], 'field-grid-compact'));
    const hybridBox = el('div', 'field-group');
    hybridBox.appendChild(el('h4', '', '混杂初值 \\(h,\\hat h\\)'));
    hybridBox.appendChild(makeHybridInitialControls());
    initialBody.appendChild(hybridBox);
    const initialActions = el('div', 'initial-actions');
    initialActions.appendChild(makeButton('恢复论文初值', 'btn-secondary', () => loadInitialForm(paperInitialState)));
    initialActions.appendChild(makeButton('保存并重置', 'btn-primary', saveInitialStateFromPanel));
    initialBody.appendChild(initialActions);
    initialPanel.appendChild(initialBody);
    (initialContainer || controlsContainer).appendChild(initialPanel);
    loadInitialForm(sim.getInitialState());

    const dashboard = makeDashboard(dashboardContainer);

    function updateStatus() {
        dashboard.update(sim.getState());
        setTimeout(updateStatus, 180);
    }

    updateStatus();
    setTimeout(typesetMath, 0);
    setTimeout(typesetMath, 800);

    return {
        resetJumpCount: () => dashboard.update(sim.getState())
    };
}
