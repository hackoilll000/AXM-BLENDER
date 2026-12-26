import React, { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { StudioObject } from '../types/studio';
import { createSculptableGeometry } from '../utils/sculptEngine';

interface PlaytestViewportProps {
  objects: StudioObject[];
}

export function PlaytestViewport({ objects }: PlaytestViewportProps) {
  const mountRef = useRef<HTMLDivElement>(null);
  const [coords, setCoords] = useState({ x: 0, y: 1.7, z: 10 });

  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;

    const w = Math.max(200, mount.clientWidth);
    const h = Math.max(200, mount.clientHeight);

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    renderer.setSize(w, h);
    renderer.domElement.style.display = 'block';
    renderer.domElement.style.width = '100%';
    renderer.domElement.style.height = '100%';
    mount.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0f1115);
    scene.fog = new THREE.FogExp2(0x0f1115, 0.015);

    const pmrem = new THREE.PMREMGenerator(renderer);
    const env = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environment = env;
    pmrem.dispose();

    const camera = new THREE.PerspectiveCamera(65, w / h, 0.1, 300);
    camera.position.set(0, 1.7, 10);

    scene.add(new THREE.HemisphereLight(0xc2d8ff, 0x1d2028, 0.85));
    const dir = new THREE.DirectionalLight(0xfff0d6, 2.0);
    dir.position.set(14, 22, 12);
    scene.add(dir);

    const grid = new THREE.GridHelper(80, 60, 0x4b5563, 0x1f2430);
    scene.add(grid);

    const spawned: Array<{ geo: THREE.BufferGeometry; mat: THREE.Material }> = [];
    objects.forEach((o) => {
      const geo = createSculptableGeometry(o.type, Math.min(2, o.subdivisions));
      const mat = new THREE.MeshStandardMaterial({
        color: o.color,
        metalness: o.metallic,
        roughness: o.roughness,
      });
      const m = new THREE.Mesh(geo, mat);
      m.position.set(...o.position);
      m.rotation.set(
        THREE.MathUtils.degToRad(o.rotation[0]),
        THREE.MathUtils.degToRad(o.rotation[1]),
        THREE.MathUtils.degToRad(o.rotation[2]),
      );
      m.scale.set(...o.scale);
      scene.add(m);
      spawned.push({ geo, mat });
    });

    const keys: Record<string, boolean> = {};
    let yaw = 0;
    let pitch = -0.05;
    let dragging = false;
    let lastX = 0;
    let lastY = 0;

    const onKeyDown = (e: KeyboardEvent) => { keys[e.code] = true; };
    const onKeyUp = (e: KeyboardEvent) => { keys[e.code] = false; };
    const onDown = (e: PointerEvent) => { dragging = true; lastX = e.clientX; lastY = e.clientY; };
    const onMove = (e: PointerEvent) => {
      if (!dragging) return;
      yaw -= (e.clientX - lastX) * 0.0045;
      pitch = THREE.MathUtils.clamp(pitch - (e.clientY - lastY) * 0.0045, -1.2, 1.2);
      lastX = e.clientX;
      lastY = e.clientY;
    };
    const onUp = () => { dragging = false; };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    renderer.domElement.addEventListener('pointerdown', onDown);
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);

    const forward = new THREE.Vector3();
    const right = new THREE.Vector3();
    const clock = new THREE.Clock();
    let frameId = 0;
    let uiTick = 0;

    const loop = () => {
      frameId = requestAnimationFrame(loop);
      const dt = Math.min(0.05, clock.getDelta());
      const speed = (keys['ShiftLeft'] ? 12 : 6) * dt;

      forward.set(-Math.sin(yaw), 0, -Math.cos(yaw)).normalize();
      right.set(Math.cos(yaw), 0, -Math.sin(yaw)).normalize();

      if (keys['KeyW'] || keys['ArrowUp']) camera.position.addScaledVector(forward, speed);
      if (keys['KeyS'] || keys['ArrowDown']) camera.position.addScaledVector(forward, -speed);
      if (keys['KeyA'] || keys['ArrowLeft']) camera.position.addScaledVector(right, -speed);
      if (keys['KeyD'] || keys['ArrowRight']) camera.position.addScaledVector(right, speed);
      camera.position.y = 1.7;

      const euler = new THREE.Euler(pitch, yaw, 0, 'YXZ');
      camera.quaternion.setFromEuler(euler);

      renderer.render(scene, camera);

      uiTick += 1;
      if (uiTick % 12 === 0) {
        setCoords({
          x: Number(camera.position.x.toFixed(1)),
          y: Number(camera.position.y.toFixed(1)),
          z: Number(camera.position.z.toFixed(1)),
        });
      }
    };
    loop();

    const ro = new ResizeObserver(() => {
      if (!mount) return;
      const nw = Math.max(200, mount.clientWidth);
      const nh = Math.max(200, mount.clientHeight);
      camera.aspect = nw / nh;
      camera.updateProjectionMatrix();
      renderer.setSize(nw, nh);
    });
    ro.observe(mount);

    return () => {
      cancelAnimationFrame(frameId);
      ro.disconnect();
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      renderer.domElement.removeEventListener('pointerdown', onDown);
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
      spawned.forEach(({ geo, mat }) => { geo.dispose(); mat.dispose(); });
      env.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === mount) mount.removeChild(renderer.domElement);
    };
  }, [objects]);

  return (
    <div className="relative w-full h-full bg-[#0f1115]">
      <div ref={mountRef} className="w-full h-full cursor-grab active:cursor-grabbing" />
      <div className="absolute bottom-4 left-4 bg-[#161920]/90 border border-[#262b36] px-4 py-2 rounded-lg text-xs text-slate-300 flex items-center gap-4 pointer-events-none">
        <span>Walk: WASD or Arrow Keys · Look: Drag Mouse · Sprint: Shift</span>
        <span className="font-mono tabular-nums text-orange-400">
          {coords.x}, {coords.y}, {coords.z}
        </span>
      </div>
    </div>
  );
}
