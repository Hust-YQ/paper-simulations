// Reusable 3D scene components for control theory demos
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

export function createScene3D(containerEl, refPosFn, options = {}) {
    const defaultCameraPosition = options.cameraPosition || [5.8, 6.4, 4.8];
    const defaultCameraTarget = options.cameraTarget || [0, 0, 0.75];
    const floorSize = options.floorSize || 12;
    const axisLen = options.axisLen || 3;
    const trajectoryDuration = options.trajectoryDuration || 50;
    const referenceSamples = options.referenceSamples || 500;
    const cameraFov = options.cameraFov || 46;
    const axisRadius = options.axisRadius || 0.02;
    const floorOpacity = options.floorOpacity == null ? 1 : options.floorOpacity;
    const vehicleScale = options.vehicleScale || 1;

    // ---- Scene setup ----
    const scene = new THREE.Scene();
    if (options.fog !== false) {
        scene.fog = new THREE.Fog(0x0f1113, 10, 28);
    }

    // Renderer
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setClearColor(0x0f1113, 1);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.08;
    containerEl.appendChild(renderer.domElement);

    // Camera
    const camera = new THREE.PerspectiveCamera(cameraFov, 2, 0.1, 100);
    camera.up.set(0, 0, 1);
    camera.position.set(...defaultCameraPosition);
    camera.lookAt(...defaultCameraTarget);

    // Orbit controls
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(...defaultCameraTarget);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = options.minDistance || 2;
    controls.maxDistance = options.maxDistance || 20;
    controls.update();

    // ---- Lighting ----
    scene.add(new THREE.HemisphereLight(0xf0f7ff, 0x171b1f, 1.9));
    const sun = new THREE.DirectionalLight(0xfff2df, 2.6);
    sun.position.set(9, -8, 12);
    sun.castShadow = true;
    sun.shadow.mapSize.set(1536, 1536);
    scene.add(sun);
    const fill = new THREE.DirectionalLight(0x38d5c7, 0.7);
    fill.position.set(-6, 5, 3);
    scene.add(fill);

    // ---- Grid ----
    const floorGeo = new THREE.PlaneGeometry(floorSize, floorSize);
    const floorMat = new THREE.MeshStandardMaterial({
        color: 0x14181b,
        roughness: 0.95,
        metalness: 0.05,
        transparent: floorOpacity < 1,
        opacity: floorOpacity,
        depthWrite: floorOpacity >= 1,
    });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.receiveShadow = true;
    scene.add(floor);

    const gridHelper = new THREE.GridHelper(Math.max(10, floorSize - 2), Math.max(20, Math.round(floorSize * 1.8)), 0x55616a, 0x283039);
    gridHelper.rotation.x = Math.PI / 2;
    gridHelper.material.opacity = 0.36;
    gridHelper.material.transparent = true;
    scene.add(gridHelper);

    // Axes
    const axisColors = [0xff4444, 0x44ff44, 0x4444ff];
    const axisDirs = [[1,0,0], [0,1,0], [0,0,1]];
    axisDirs.forEach((dir, i) => {
        const geo = new THREE.CylinderGeometry(axisRadius, axisRadius, axisLen, 8);
        const mat = new THREE.MeshStandardMaterial({ color: axisColors[i], emissive: axisColors[i], emissiveIntensity: 0.25 });
        const mesh = new THREE.Mesh(geo, mat);
        mesh.position.set(dir[0]*axisLen/2, dir[1]*axisLen/2, dir[2]*axisLen/2);
        if (i === 0) mesh.rotation.z = -Math.PI/2;
        if (i === 2) mesh.rotation.x = Math.PI/2;
        scene.add(mesh);
    });

    // ---- Reference trajectory (precomputed line) ----
    const refPoints = [];
    const N_REF = referenceSamples;
    for (let i = 0; i <= N_REF; i++) {
        const t = (i / N_REF) * trajectoryDuration;
        refPoints.push(new THREE.Vector3(...refPosFn(t)));
    }
    const refGeo = new THREE.BufferGeometry().setFromPoints(refPoints);
    const refMat = new THREE.LineBasicMaterial({ color: 0xf2a23a, linewidth: 1, transparent: true, opacity: 0.9 });
    const refLine = new THREE.Line(refGeo, refMat);
    scene.add(refLine);

    // Reference trajectory dots
    const refDotsGeo = new THREE.BufferGeometry();
    const refDotsPositions = [];
    for (let i = 0; i <= N_REF; i += 10) {
        const p = refPoints[i];
        refDotsPositions.push(p.x, p.y, p.z);
    }
    refDotsGeo.setAttribute('position', new THREE.Float32BufferAttribute(refDotsPositions, 3));
    const refDotsMat = new THREE.PointsMaterial({ color: 0xf2a23a, size: 0.045, transparent: true, opacity: 0.78 });
    const refDots = new THREE.Points(refDotsGeo, refDotsMat);
    scene.add(refDots);

    // Target sphere moving along reference
    const targetGeo = new THREE.SphereGeometry(0.13, 24, 24);
    const targetMat = new THREE.MeshStandardMaterial({ color: 0x5cc985, emissive: 0x2c9460, emissiveIntensity: 0.7 });
    const targetSphere = new THREE.Mesh(targetGeo, targetMat);
    scene.add(targetSphere);

    function makeCylinder(color, len, radius) {
        const geo = new THREE.CylinderGeometry(radius, radius, len, 8);
        const mat = new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.16, roughness: 0.42, metalness: 0.25 });
        const mesh = new THREE.Mesh(geo, mat);
        mesh.castShadow = true;
        return mesh;
    }

    // ---- Controller-specific UAV models and trails ----
    const controllerVisuals = {
        nonhybrid: { primary: 0x70a7ff, secondary: 0xb9ccff, trail: 0x70a7ff },
        hybrid: { primary: 0x12b8a6, secondary: 0xf2a23a, trail: 0x12b8a6 },
        smooth: { primary: 0xff6b6b, secondary: 0xffd166, trail: 0xff6b6b }
    };
    const vehicleMap = new Map();
    const trailMaxPoints = 2200;

    function createUavGroup(visual) {
        const group = new THREE.Group();

        const bodyGeo = new THREE.CylinderGeometry(0.13, 0.13, 0.08, 24);
        const bodyMat = new THREE.MeshStandardMaterial({ color: 0xe8edf0, roughness: 0.34, metalness: 0.44 });
        const bodyMesh = new THREE.Mesh(bodyGeo, bodyMat);
        bodyMesh.rotation.x = Math.PI / 2;
        bodyMesh.castShadow = true;
        group.add(bodyMesh);

        const armX = makeCylinder(visual.primary, 0.82, 0.025);
        armX.rotation.z = -Math.PI / 2;
        group.add(armX);

        const armY = makeCylinder(visual.secondary, 0.82, 0.025);
        group.add(armY);

        const rotorMat = new THREE.MeshStandardMaterial({
            color: 0x111315,
            emissive: visual.primary,
            emissiveIntensity: 0.25,
            roughness: 0.55,
            metalness: 0.18,
        });
        const propMat = new THREE.MeshStandardMaterial({
            color: 0xd9e4e7,
            transparent: true,
            opacity: 0.62,
            roughness: 0.4,
            metalness: 0.1,
        });

        [[0.46, 0], [-0.46, 0], [0, 0.46], [0, -0.46]].forEach(([x, y], idx) => {
            const rotor = new THREE.Mesh(new THREE.TorusGeometry(0.105, 0.012, 8, 28), rotorMat);
            rotor.position.set(x, y, 0);
            rotor.castShadow = true;
            group.add(rotor);

            const prop = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.026, 0.006), propMat);
            prop.position.set(x, y, 0.014);
            prop.rotation.z = idx % 2 === 0 ? Math.PI / 4 : -Math.PI / 4;
            group.add(prop);
        });

        const thrustAxis = makeCylinder(0x70a7ff, 0.42, 0.012);
        thrustAxis.rotation.x = Math.PI / 2;
        thrustAxis.position.set(0, 0, -0.24);
        group.add(thrustAxis);

        return group;
    }

    function createTrail(visual) {
        const positions = new Float32Array(trailMaxPoints * 3);
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        geometry.setDrawRange(0, 0);
        const material = new THREE.LineBasicMaterial({
            color: visual.trail,
            linewidth: 1,
            transparent: true,
            opacity: 0.92
        });
        const line = new THREE.Line(geometry, material);
        scene.add(line);
        return { positions, geometry, line, count: 0 };
    }

    function ensureVehicle(type = 'hybrid') {
        if (vehicleMap.has(type)) return vehicleMap.get(type);
        const visual = controllerVisuals[type] || controllerVisuals.hybrid;
        const group = createUavGroup(visual);
        group.scale.setScalar(vehicleScale);
        const trail = createTrail(visual);
        scene.add(group);
        const vehicle = { group, trail };
        vehicleMap.set(type, vehicle);
        return vehicle;
    }

    Object.keys(controllerVisuals).forEach((type) => ensureVehicle(type));

    function updateUAV(position, quaternion, type = 'hybrid') {
        const vehicle = ensureVehicle(type);
        vehicle.group.position.set(position[0], position[1], position[2]);
        vehicle.group.quaternion.set(quaternion[1], quaternion[2], quaternion[3], quaternion[0]);
    }

    function updateTarget(t) {
        const rp = refPosFn(t);
        targetSphere.position.set(rp[0], rp[1], rp[2]);
    }

    function addTrailPoint(p, type = 'hybrid') {
        const trail = ensureVehicle(type).trail;
        if (trail.count < trailMaxPoints) {
            const i = trail.count * 3;
            trail.positions[i] = p[0];
            trail.positions[i + 1] = p[1];
            trail.positions[i + 2] = p[2];
            trail.count++;
        } else {
            for (let j = 0; j < (trailMaxPoints - 1) * 3; j++) {
                trail.positions[j] = trail.positions[j + 3];
            }
            const last = (trailMaxPoints - 1) * 3;
            trail.positions[last] = p[0];
            trail.positions[last + 1] = p[1];
            trail.positions[last + 2] = p[2];
        }
        trail.geometry.setDrawRange(0, trail.count);
        trail.geometry.attributes.position.needsUpdate = true;
    }

    function clearTrail(type) {
        const vehicles = type ? [ensureVehicle(type)] : Array.from(vehicleMap.values());
        vehicles.forEach((vehicle) => {
            vehicle.trail.count = 0;
            vehicle.trail.geometry.setDrawRange(0, 0);
        });
    }

    function setActiveControllers(types) {
        const active = new Set(types && types.length ? types : ['hybrid']);
        Object.keys(controllerVisuals).forEach((type) => ensureVehicle(type));
        vehicleMap.forEach((vehicle, type) => {
            const isActive = active.has(type);
            vehicle.group.visible = isActive;
            vehicle.trail.line.visible = isActive;
        });
    }

    function resize() {
        const rect = containerEl.getBoundingClientRect();
        const w = rect.width;
        const h = rect.height;
        if (w <= 0 || h <= 0) return;
        renderer.setSize(w, h, false);
        camera.aspect = w / Math.max(h, 1);
        camera.updateProjectionMatrix();
    }

    function render() {
        controls.update();
        renderer.render(scene, camera);
    }

    function resetView() {
        camera.up.set(0, 0, 1);
        camera.position.set(...defaultCameraPosition);
        controls.target.set(...defaultCameraTarget);
        controls.update();
    }

    function dispose() {
        renderer.dispose();
        scene.traverse(obj => {
            if (obj.geometry) obj.geometry.dispose();
            if (obj.material) {
                if (Array.isArray(obj.material)) obj.material.forEach(m => m.dispose());
                else obj.material.dispose();
            }
        });
    }

    resize();

    setActiveControllers(['nonhybrid', 'hybrid', 'smooth']);

    return { updateUAV, updateTarget, addTrailPoint, clearTrail, setActiveControllers, resetView, resize, render, dispose };
}
