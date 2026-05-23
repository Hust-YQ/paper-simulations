(() => {
    const canvas = document.getElementById('landingCanvas');
    if (!canvas) return;

    const ctx = canvas.getContext('2d');
    const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    let width = 0;
    let height = 0;
    let dpr = 1;
    let particles = [];

    function resize() {
        dpr = Math.min(window.devicePixelRatio || 1, 2);
        width = window.innerWidth;
        height = window.innerHeight;
        canvas.width = Math.max(1, Math.floor(width * dpr));
        canvas.height = Math.max(1, Math.floor(height * dpr));
        canvas.style.width = `${width}px`;
        canvas.style.height = `${height}px`;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        seedParticles();
    }

    function seedParticles() {
        const count = Math.min(90, Math.max(36, Math.round((width * height) / 19000)));
        particles = Array.from({ length: count }, (_, i) => {
            const band = i % 3;
            return {
                x: Math.random() * width,
                y: Math.random() * height,
                vx: (Math.random() - 0.5) * (0.14 + band * 0.04),
                vy: (Math.random() - 0.5) * (0.10 + band * 0.03),
                r: 0.7 + Math.random() * 1.4,
                a: 0.16 + Math.random() * 0.18,
            };
        });
    }

    function strokeTrajectory(cx, cy, sx, sy, phase, color, alpha) {
        ctx.beginPath();
        for (let i = 0; i <= 220; i++) {
            const p = i / 220;
            const t = p * Math.PI * 2;
            const x = cx + Math.sin(t + phase) * sx + Math.sin(2 * t - phase) * sx * 0.18;
            const y = cy + Math.cos(t * 1.35 - phase) * sy + Math.sin(t + phase) * sy * 0.16;
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
        }
        ctx.strokeStyle = color;
        ctx.globalAlpha = alpha;
        ctx.lineWidth = 1.25;
        ctx.stroke();
    }

    function drawParticles() {
        for (const p of particles) {
            if (!reduceMotion) {
                p.x += p.vx;
                p.y += p.vy;
                if (p.x < -10) p.x = width + 10;
                if (p.x > width + 10) p.x = -10;
                if (p.y < -10) p.y = height + 10;
                if (p.y > height + 10) p.y = -10;
            }

            ctx.beginPath();
            ctx.arc(p.x, p.y, p.r, 0, Math.PI * 2);
            ctx.fillStyle = `rgba(155, 191, 202, ${p.a})`;
            ctx.fill();
        }
    }

    function drawConnections() {
        const maxDistance = Math.min(170, Math.max(110, width * 0.11));
        ctx.lineWidth = 1;
        for (let i = 0; i < particles.length; i++) {
            for (let j = i + 1; j < particles.length; j++) {
                const a = particles[i];
                const b = particles[j];
                const dx = a.x - b.x;
                const dy = a.y - b.y;
                const dist = Math.hypot(dx, dy);
                if (dist > maxDistance) continue;
                const opacity = (1 - dist / maxDistance) * 0.08;
                ctx.beginPath();
                ctx.moveTo(a.x, a.y);
                ctx.lineTo(b.x, b.y);
                ctx.strokeStyle = `rgba(114, 227, 216, ${opacity})`;
                ctx.stroke();
            }
        }
    }

    function draw(time = 0) {
        const t = time * 0.001;
        ctx.clearRect(0, 0, width, height);

        ctx.globalCompositeOperation = 'source-over';
        drawParticles();
        drawConnections();

        ctx.globalCompositeOperation = 'lighter';
        const cx = width * 0.68;
        const cy = Math.max(250, height * 0.35);
        const base = Math.min(width, height) * 0.22;
        strokeTrajectory(cx, cy, base * 1.28, base * 0.58, t * 0.16, 'rgba(114, 227, 216, 0.72)', 1);
        strokeTrajectory(cx - base * 0.22, cy + base * 0.1, base * 0.95, base * 0.38, -t * 0.19, 'rgba(246, 180, 92, 0.54)', 1);
        strokeTrajectory(width * 0.19, height * 0.28, base * 0.58, base * 0.25, t * 0.12, 'rgba(112, 167, 255, 0.28)', 1);

        ctx.globalAlpha = 1;
        ctx.globalCompositeOperation = 'source-over';
        if (!reduceMotion) requestAnimationFrame(draw);
    }

    resize();
    window.addEventListener('resize', resize, { passive: true });
    requestAnimationFrame(draw);
})();
