import React, { useEffect, useImperativeHandle, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RectAreaLightUniformsLib } from 'three/addons/lights/RectAreaLightUniformsLib.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import {
  CinemaCameraConfig,
  InteractionMode,
  SculptBrushKind,
  StudioObject,
  VolumetricFogConfig,
} from '../types/studio';
import {
  applySculptBrush,
  buildVertexAdjacency,
  createSculptableGeometry,
  exportMeshToObjText,
  VertexAdjacency,
} from '../utils/sculptEngine';
import { applyWebGPUDisplacement } from '../utils/webgpuCompute';

export interface StudioViewportHandle {
  undoSculpt: () => boolean;
  redoSculpt: () => boolean;
  displaceSelected: (amplitude?: number, frequency?: number) => Promise<'webgpu' | 'cpu' | null>;
  exportSelectedObj: () => { filename: string; text: string } | null;
  getCameraSnapshot: () => { eye: [number, number, number]; target: [number, number, number] };
  setCameraPreset: (preset: 'front' | 'side' | 'top' | 'iso') => void;
  setCameraExact: (eye: [number, number, number], target: [number, number, number]) => void;
  clearActiveGlb: () => void;
}

interface StudioViewportProps {
  objects: StudioObject[];
  selectedId: string | null;
  onSelectObject: (id: string | null) => void;
  mode: InteractionMode;
  wireframe: boolean;
  showGrid?: boolean;
  brush: SculptBrushKind;
  brushRadius: number;
  brushStrength: number;
  fog: VolumetricFogConfig;
  cameraConfig: CinemaCameraConfig;
  activeGlbUrl: string | null;
  timelineSec: number;
  onSculptHistoryChange?: (canUndo: boolean, canRedo: boolean, vertCount: number) => void;
}

interface UndoEntry {
  objectId: string;
  positions: Float32Array;
}

const _hitVec = new THREE.Vector3();
const _hitNorm = new THREE.Vector3();
const _grabPlane = new THREE.Plane();
const _grabCurr = new THREE.Vector3();
const _grabPrev = new THREE.Vector3();
const _grabDelta = new THREE.Vector3();
const _camDir = new THREE.Vector3();
const _zAxis = new THREE.Vector3(0, 0, 1);
const _quatAlign = new THREE.Quaternion();

function detectSoftwareWebGL(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2') || canvas.getContext('webgl');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param) || '');
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return true;
  }
}

export const StudioViewport = React.forwardRef<StudioViewportHandle, StudioViewportProps>(function StudioViewport(
  {
    objects,
    selectedId,
    onSelectObject,
    mode,
    wireframe,
    showGrid = true,
    brush,
    brushRadius,
    brushStrength,
    fog,
    activeGlbUrl,
    timelineSec,
    onSculptHistoryChange,
  },
  ref,
) {
  const mountRef = useRef<HTMLDivElement>(null);
  const [contextLost, setContextLost] = useState(false);

  // Refs synced to latest props so Three.js mounts once
  const propsRef = useRef({
    objects,
    selectedId,
    onSelectObject,
    mode,
    wireframe,
    brush,
    brushRadius,
    brushStrength,
    fog,
    timelineSec,
    onSculptHistoryChange,
  });
  propsRef.current = {
    objects,
    selectedId,
    onSelectObject,
    mode,
    wireframe,
    brush,
    brushRadius,
    brushStrength,
    fog,
    timelineSec,
    onSculptHistoryChange,
  };

  const sceneRef = useRef<THREE.Scene | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const requestRenderRef = useRef<() => void>(() => {});

  const meshMapRef = useRef<Map<string, THREE.Mesh>>(new Map());
  const meshMetaRef = useRef<Map<string, { type: string; subdivisions: number; adj: VertexAdjacency }>>(new Map());
  const glbGroupRef = useRef<THREE.Group | null>(null);
  const mixerRef = useRef<THREE.AnimationMixer | null>(null);
  const animClipsRef = useRef<THREE.AnimationClip[]>([]);
  const brushRingRef = useRef<THREE.Mesh | null>(null);
  const gridRef = useRef<THREE.GridHelper | null>(null);

  const undoStackRef = useRef<UndoEntry[]>([]);
  const redoStackRef = useRef<UndoEntry[]>([]);

  const notifyHistory = () => {
    const selMesh = propsRef.current.selectedId ? meshMapRef.current.get(propsRef.current.selectedId) : null;
    const verts = selMesh ? selMesh.geometry.getAttribute('position').count : 0;
    propsRef.current.onSculptHistoryChange?.(
      undoStackRef.current.length > 0,
      redoStackRef.current.length > 0,
      verts,
    );
  };

  useImperativeHandle(ref, () => ({
    undoSculpt() {
      const entry = undoStackRef.current.pop();
      if (!entry) return false;
      const mesh = meshMapRef.current.get(entry.objectId);
      if (!mesh) return false;
      const posAttr = mesh.geometry.getAttribute('position') as THREE.BufferAttribute;
      redoStackRef.current.push({
        objectId: entry.objectId,
        positions: new Float32Array(posAttr.array as Float32Array),
      });
      (posAttr.array as Float32Array).set(entry.positions);
      posAttr.needsUpdate = true;
      mesh.geometry.computeVertexNormals();
      mesh.geometry.computeBoundingSphere();
      notifyHistory();
      requestRenderRef.current();
      return true;
    },
    redoSculpt() {
      const entry = redoStackRef.current.pop();
      if (!entry) return false;
      const mesh = meshMapRef.current.get(entry.objectId);
      if (!mesh) return false;
      const posAttr = mesh.geometry.getAttribute('position') as THREE.BufferAttribute;
      undoStackRef.current.push({
        objectId: entry.objectId,
        positions: new Float32Array(posAttr.array as Float32Array),
      });
      (posAttr.array as Float32Array).set(entry.positions);
      posAttr.needsUpdate = true;
      mesh.geometry.computeVertexNormals();
      mesh.geometry.computeBoundingSphere();
      notifyHistory();
      requestRenderRef.current();
      return true;
    },
    async displaceSelected(amplitude = 0.08, frequency = 2.4) {
      const selId = propsRef.current.selectedId;
      if (!selId) return null;
      const mesh = meshMapRef.current.get(selId);
      if (!mesh) return null;
      const posAttr = mesh.geometry.getAttribute('position') as THREE.BufferAttribute;
      undoStackRef.current.push({
        objectId: selId,
        positions: new Float32Array(posAttr.array as Float32Array),
      });
      if (undoStackRef.current.length > 20) undoStackRef.current.shift();
      redoStackRef.current = [];
      const backend = await applyWebGPUDisplacement(mesh.geometry, amplitude, frequency, Date.now() % 100);
      notifyHistory();
      requestRenderRef.current();
      return backend;
    },
    exportSelectedObj() {
      const selId = propsRef.current.selectedId;
      if (!selId) return null;
      const mesh = meshMapRef.current.get(selId);
      const obj = propsRef.current.objects.find((o) => o.id === selId);
      if (!mesh || !obj) return null;
      return {
        filename: `${obj.name.toLowerCase().replace(/[^a-z0-9_-]/g, '_')}.obj`,
        text: exportMeshToObjText(mesh.geometry, obj.name),
      };
    },
    getCameraSnapshot() {
      const cam = cameraRef.current;
      const ctrl = controlsRef.current;
      if (!cam || !ctrl) return { eye: [6, 4, 8], target: [0, 0, 0] };
      return {
        eye: [
          Number(cam.position.x.toFixed(2)),
          Number(cam.position.y.toFixed(2)),
          Number(cam.position.z.toFixed(2)),
        ],
        target: [
          Number(ctrl.target.x.toFixed(2)),
          Number(ctrl.target.y.toFixed(2)),
          Number(ctrl.target.z.toFixed(2)),
        ],
      };
    },
    setCameraPreset(preset) {
      const cam = cameraRef.current;
      const ctrl = controlsRef.current;
      if (!cam || !ctrl) return;
      ctrl.target.set(0, 1, 0);
      if (preset === 'front') cam.position.set(0, 2, 10);
      else if (preset === 'side') cam.position.set(10, 2, 0);
      else if (preset === 'top') cam.position.set(0, 12, 0.01);
      else cam.position.set(7.5, 5.2, 8.5);
      ctrl.update();
      requestRenderRef.current();
    },
    setCameraExact(eye: [number, number, number], target: [number, number, number]) {
      const cam = cameraRef.current;
      const ctrl = controlsRef.current;
      if (!cam || !ctrl) return;
      cam.position.set(eye[0], eye[1], eye[2]);
      ctrl.target.set(target[0], target[1], target[2]);
      ctrl.update();
      requestRenderRef.current();
    },
    clearActiveGlb() {
      const scene = sceneRef.current;
      if (scene && glbGroupRef.current) {
        scene.remove(glbGroupRef.current);
        glbGroupRef.current.traverse((child) => {
          if ((child as THREE.Mesh).isMesh) {
            const m = child as THREE.Mesh;
            m.geometry?.dispose();
            if (Array.isArray(m.material)) m.material.forEach((mm) => mm.dispose());
            else m.material?.dispose();
          }
        });
        glbGroupRef.current = null;
        mixerRef.current = null;
        animClipsRef.current = [];
        requestRenderRef.current();
      }
    },
  }));

  // Initialize Three.js WebGL context once
  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;

    const isSoftwareGl = detectSoftwareWebGL();
    const width = Math.max(200, mount.clientWidth);
    const height = Math.max(200, mount.clientHeight);

    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.1;
    renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    renderer.setSize(width, height);
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    rendererRef.current = renderer;

    renderer.domElement.style.display = 'block';
    renderer.domElement.style.width = '100%';
    renderer.domElement.style.height = '100%';
    mount.appendChild(renderer.domElement);

    const onContextLost = (e: Event) => {
      e.preventDefault();
      setContextLost(true);
    };
    const onContextRestored = () => {
      setContextLost(false);
      requestRenderRef.current();
    };
    renderer.domElement.addEventListener('webglcontextlost', onContextLost);
    renderer.domElement.addEventListener('webglcontextrestored', onContextRestored);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0f1115);
    sceneRef.current = scene;

    // RoomEnvironment reflections for realistic metallic & glass shading
    const pmrem = new THREE.PMREMGenerator(renderer);
    const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environment = envTex;
    pmrem.dispose();

    const camera = new THREE.PerspectiveCamera(48, width / height, 0.1, 1000);
    camera.position.set(7.5, 5.2, 8.5);
    cameraRef.current = camera;

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = !isSoftwareGl;
    controls.dampingFactor = 0.07;
    controls.target.set(0, 0.8, 0);
    controls.minDistance = 2;
    controls.maxDistance = 280;
    controls.update();
    controlsRef.current = controls;

    // 3-point warm/cool studio lighting rig
    const hemi = new THREE.HemisphereLight(0xbcd2f5, 0x1e222c, 0.75);
    scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xfff1dc, 2.2);
    keyLight.position.set(14, 22, 16);
    keyLight.castShadow = !isSoftwareGl;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.bias = -0.0005;
    keyLight.shadow.normalBias = 0.02;
    keyLight.shadow.camera.left = -25;
    keyLight.shadow.camera.right = 25;
    keyLight.shadow.camera.top = 25;
    keyLight.shadow.camera.bottom = -25;
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x6da8ff, 1.15);
    rimLight.position.set(-14, 10, -16);
    scene.add(rimLight);

    let softbox: THREE.RectAreaLight | null = null;
    if (!isSoftwareGl) {
      RectAreaLightUniformsLib.init();
      softbox = new THREE.RectAreaLight(0xffe6cc, 2.5, 10, 6);
      softbox.position.set(-10, 8, 10);
      softbox.lookAt(0, 0, 0);
      scene.add(softbox);
    }

    // Subtle ground grid + contact floor plane
    const grid = new THREE.GridHelper(60, 40, 0x3b4252, 0x222733);
    grid.position.y = -0.01;
    const gridMat = grid.material as THREE.Material;
    gridMat.polygonOffset = true;
    gridMat.polygonOffsetFactor = -1;
    gridMat.polygonOffsetUnits = -1;
    grid.visible = showGrid;
    gridRef.current = grid;
    scene.add(grid);

    const floorGeo = new THREE.CircleGeometry(35, 48);
    floorGeo.rotateX(-Math.PI / 2);
    const floorMat = new THREE.MeshStandardMaterial({
      color: 0x13161c,
      roughness: 0.85,
      metalness: 0.1,
    });
    const floorMesh = new THREE.Mesh(floorGeo, floorMat);
    floorMesh.position.y = -0.02;
    floorMesh.receiveShadow = !isSoftwareGl;
    scene.add(floorMesh);

    // 3D Sculpt cursor ring
    const ringGeo = new THREE.RingGeometry(0.92, 1.0, 40);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0xe87d0d,
      side: THREE.DoubleSide,
      depthTest: false,
      transparent: true,
      opacity: 0.9,
    });
    const brushRing = new THREE.Mesh(ringGeo, ringMat);
    brushRing.visible = false;
    brushRing.renderOrder = 999;
    scene.add(brushRing);
    brushRingRef.current = brushRing;

    // On-demand coalesced rendering paced cleanly on software WebGL
    let frameId = 0;
    let renderBusy = false;
    let renderDirty = false;
    let disposed = false;

    const afterDraw = (cb: () => void) => {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      if (!gl || typeof gl.fenceSync !== 'function') {
        frameId = window.setTimeout(cb, 80);
        return;
      }
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (disposed) {
          if (sync) gl.deleteSync(sync);
          return;
        }
        const state = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
        if (state === gl.UNSIGNALED) {
          frameId = window.setTimeout(poll, 5);
        } else {
          if (sync) gl.deleteSync(sync);
          frameId = window.setTimeout(cb, 80);
        }
      };
      frameId = window.setTimeout(poll, 5);
    };

    const requestRender = () => {
      if (disposed) return;
      if (renderBusy) {
        renderDirty = true;
        return;
      }
      renderBusy = true;
      frameId = requestAnimationFrame(() => {
        if (disposed) return;
        renderDirty = false;
        controls.update();
        renderer.render(scene, camera);
        const done = () => {
          renderBusy = false;
          if (renderDirty && !disposed) requestRender();
        };
        if (isSoftwareGl) afterDraw(done);
        else done();
      });
    };
    requestRenderRef.current = requestRender;

    controls.addEventListener('change', requestRender);

    // Sculpting & click-selection pointer interaction
    const raycaster = new THREE.Raycaster();
    const pointer = new THREE.Vector2();
    let isSculpting = false;
    let sculptTargetId: string | null = null;
    let snapshotBeforeStroke: Float32Array | null = null;
    let strokeModified = false;

    const getCanvasNdc = (e: PointerEvent) => {
      const rect = renderer.domElement.getBoundingClientRect();
      pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
    };

    const getRaycastableMeshes = (): THREE.Mesh[] => {
      if (glbGroupRef.current && glbGroupRef.current.visible) return [];
      return Array.from(meshMapRef.current.values());
    };

    const updateBrushRing = (e: PointerEvent) => {
      if (propsRef.current.mode !== 'sculpt' || glbGroupRef.current?.visible) {
        if (brushRing.visible) {
          brushRing.visible = false;
          requestRender();
        }
        return null;
      }
      getCanvasNdc(e);
      raycaster.setFromCamera(pointer, camera);
      const selId = propsRef.current.selectedId;
      const selMesh = selId ? meshMapRef.current.get(selId) : null;
      const targets = selMesh ? [selMesh] : getRaycastableMeshes();
      const hits = raycaster.intersectObjects(targets, false);
      const hit = hits[0];
      if (hit && hit.face) {
        _hitVec.copy(hit.point);
        _hitNorm.copy(hit.face.normal).transformDirection(hit.object.matrixWorld).normalize();
        brushRing.position.copy(_hitVec).addScaledVector(_hitNorm, 0.015);
        _quatAlign.setFromUnitVectors(_zAxis, _hitNorm);
        brushRing.quaternion.copy(_quatAlign);
        brushRing.scale.setScalar(propsRef.current.brushRadius);
        brushRing.visible = true;
        requestRender();
        return { hit, mesh: hit.object as THREE.Mesh };
      }
      if (brushRing.visible) {
        brushRing.visible = false;
        requestRender();
      }
      return null;
    };

    const onPointerDown = (e: PointerEvent) => {
      if (e.button !== 0) return;
      getCanvasNdc(e);
      raycaster.setFromCamera(pointer, camera);

      if (propsRef.current.mode === 'sculpt' && !glbGroupRef.current?.visible) {
        const res = updateBrushRing(e);
        if (res && res.hit.face) {
          const objId = res.mesh.userData.studioId as string;
          if (objId !== propsRef.current.selectedId) {
            propsRef.current.onSelectObject(objId);
          }
          const posAttr = res.mesh.geometry.getAttribute('position') as THREE.BufferAttribute;
          snapshotBeforeStroke = new Float32Array(posAttr.array as Float32Array);
          sculptTargetId = objId;
          strokeModified = false;
          isSculpting = true;
          controls.enabled = false;
          renderer.domElement.setPointerCapture(e.pointerId);

          _hitVec.copy(res.hit.point);
          _hitNorm.copy(res.hit.face.normal).transformDirection(res.mesh.matrixWorld).normalize();
          camera.getWorldDirection(_camDir).negate();
          _grabPlane.setFromNormalAndCoplanarPoint(_camDir, _hitVec);
          _grabPrev.copy(_hitVec);

          if (propsRef.current.brush !== 'grab') {
            const meta = meshMetaRef.current.get(objId);
            if (meta) {
              strokeModified = applySculptBrush({
                geometry: res.mesh.geometry,
                adjacency: meta.adj,
                hitPointWorld: _hitVec,
                hitNormalWorld: _hitNorm,
                matrixWorld: res.mesh.matrixWorld,
                brush: propsRef.current.brush,
                radius: propsRef.current.brushRadius,
                strength: propsRef.current.brushStrength,
                invert: e.shiftKey,
              });
              requestRender();
            }
          }
        }
        return;
      }

      // Select mode object picking
      const hits = raycaster.intersectObjects(getRaycastableMeshes(), false);
      if (hits.length > 0) {
        const sid = hits[0].object.userData.studioId as string | undefined;
        if (sid) propsRef.current.onSelectObject(sid);
      }
    };

    const onPointerMove = (e: PointerEvent) => {
      if (!isSculpting || !sculptTargetId) {
        updateBrushRing(e);
        return;
      }
      const mesh = meshMapRef.current.get(sculptTargetId);
      const meta = meshMetaRef.current.get(sculptTargetId);
      if (!mesh || !meta) return;

      getCanvasNdc(e);
      raycaster.setFromCamera(pointer, camera);

      if (propsRef.current.brush === 'grab') {
        if (raycaster.ray.intersectPlane(_grabPlane, _grabCurr)) {
          _grabDelta.copy(_grabCurr).sub(_grabPrev);
          if (_grabDelta.lengthSq() > 1e-6) {
            const did = applySculptBrush({
              geometry: mesh.geometry,
              adjacency: meta.adj,
              hitPointWorld: _grabPrev,
              hitNormalWorld: _hitNorm,
              grabDeltaWorld: _grabDelta,
              matrixWorld: mesh.matrixWorld,
              brush: 'grab',
              radius: propsRef.current.brushRadius,
              strength: propsRef.current.brushStrength,
            });
            if (did) strokeModified = true;
            _grabPrev.copy(_grabCurr);
            brushRing.position.copy(_grabCurr);
            requestRender();
          }
        }
        return;
      }

      const hits = raycaster.intersectObject(mesh, false);
      if (hits.length > 0 && hits[0].face) {
        _hitVec.copy(hits[0].point);
        _hitNorm.copy(hits[0].face.normal).transformDirection(mesh.matrixWorld).normalize();
        brushRing.position.copy(_hitVec).addScaledVector(_hitNorm, 0.015);
        _quatAlign.setFromUnitVectors(_zAxis, _hitNorm);
        brushRing.quaternion.copy(_quatAlign);
        brushRing.scale.setScalar(propsRef.current.brushRadius);
        brushRing.visible = true;

        const did = applySculptBrush({
          geometry: mesh.geometry,
          adjacency: meta.adj,
          hitPointWorld: _hitVec,
          hitNormalWorld: _hitNorm,
          matrixWorld: mesh.matrixWorld,
          brush: propsRef.current.brush,
          radius: propsRef.current.brushRadius,
          strength: propsRef.current.brushStrength,
          invert: e.shiftKey,
        });
        if (did) strokeModified = true;
        requestRender();
      }
    };

    const endSculptStroke = (e: PointerEvent) => {
      if (!isSculpting) return;
      isSculpting = false;
      controls.enabled = true;
      try {
        renderer.domElement.releasePointerCapture(e.pointerId);
      } catch {
        /* ignore if not captured */
      }
      if (strokeModified && sculptTargetId && snapshotBeforeStroke) {
        const mesh = meshMapRef.current.get(sculptTargetId);
        mesh?.geometry.computeBoundingSphere();
        undoStackRef.current.push({ objectId: sculptTargetId, positions: snapshotBeforeStroke });
        if (undoStackRef.current.length > 20) undoStackRef.current.shift();
        redoStackRef.current = [];
        notifyHistory();
      }
      sculptTargetId = null;
      snapshotBeforeStroke = null;
      strokeModified = false;
    };

    renderer.domElement.addEventListener('pointerdown', onPointerDown);
    renderer.domElement.addEventListener('pointermove', onPointerMove);
    renderer.domElement.addEventListener('pointerup', endSculptStroke);
    renderer.domElement.addEventListener('pointercancel', endSculptStroke);

    const onResize = () => {
      if (!mount || disposed) return;
      const w = Math.max(200, mount.clientWidth);
      const h = Math.max(200, mount.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
      requestRender();
    };
    const resizeObserver = new ResizeObserver(onResize);
    resizeObserver.observe(mount);

    requestRender();

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      clearTimeout(frameId);
      resizeObserver.disconnect();
      controls.removeEventListener('change', requestRender);
      controls.dispose();
      renderer.domElement.removeEventListener('pointerdown', onPointerDown);
      renderer.domElement.removeEventListener('pointermove', onPointerMove);
      renderer.domElement.removeEventListener('pointerup', endSculptStroke);
      renderer.domElement.removeEventListener('pointercancel', endSculptStroke);
      renderer.domElement.removeEventListener('webglcontextlost', onContextLost);
      renderer.domElement.removeEventListener('webglcontextrestored', onContextRestored);

      meshMapRef.current.forEach((m) => {
        m.geometry.dispose();
        if (Array.isArray(m.material)) m.material.forEach((mm) => mm.dispose());
        else m.material.dispose();
      });
      meshMapRef.current.clear();
      meshMetaRef.current.clear();
      floorGeo.dispose();
      floorMat.dispose();
      ringGeo.dispose();
      ringMat.dispose();
      envTex.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === mount) {
        mount.removeChild(renderer.domElement);
      }
    };
  }, []);

  // Sync procedural studio objects (preserving sculpted geometry when type/subdivisions stay unchanged)
  useEffect(() => {
    const scene = sceneRef.current;
    if (!scene) return;
    const isSoftwareGl = detectSoftwareWebGL();
    const showingGlb = Boolean(activeGlbUrl);

    const activeIds = new Set(objects.map((o) => o.id));
    meshMapRef.current.forEach((mesh, id) => {
      if (!activeIds.has(id)) {
        scene.remove(mesh);
        mesh.geometry.dispose();
        if (Array.isArray(mesh.material)) mesh.material.forEach((m) => m.dispose());
        else mesh.material.dispose();
        meshMapRef.current.delete(id);
        meshMetaRef.current.delete(id);
      }
    });

    objects.forEach((obj) => {
      let mesh = meshMapRef.current.get(obj.id);
      const existingMeta = meshMetaRef.current.get(obj.id);

      if (!mesh || !existingMeta || existingMeta.type !== obj.type || existingMeta.subdivisions !== obj.subdivisions) {
        if (mesh) {
          scene.remove(mesh);
          mesh.geometry.dispose();
          if (Array.isArray(mesh.material)) mesh.material.forEach((m) => m.dispose());
          else mesh.material.dispose();
        }
        const geom = createSculptableGeometry(obj.type, obj.subdivisions);
        const adj = buildVertexAdjacency(geom);
        const mat = new THREE.MeshPhysicalMaterial({ color: obj.color });
        mesh = new THREE.Mesh(geom, mat);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        mesh.userData.studioId = obj.id;
        scene.add(mesh);
        meshMapRef.current.set(obj.id, mesh);
        meshMetaRef.current.set(obj.id, { type: obj.type, subdivisions: obj.subdivisions, adj });
      }

      mesh.visible = !showingGlb && obj.visible !== false;
      mesh.position.set(...obj.position);
      mesh.rotation.set(
        THREE.MathUtils.degToRad(obj.rotation[0]),
        THREE.MathUtils.degToRad(obj.rotation[1]),
        THREE.MathUtils.degToRad(obj.rotation[2]),
      );
      mesh.scale.set(...obj.scale);

      const mat = mesh.material as THREE.MeshPhysicalMaterial;
      mat.color.set(obj.color);
      mat.metalness = obj.metallic;
      mat.roughness = obj.roughness;
      mat.clearcoat = obj.clearcoat;
      mat.ior = obj.ior;
      if (obj.transmission > 0.02) {
        mat.transmission = isSoftwareGl ? 0 : obj.transmission;
        mat.transparent = true;
        mat.opacity = isSoftwareGl ? Math.max(0.28, 1 - obj.transmission * 0.65) : 1.0;
        mat.thickness = 1.2;
      } else {
        mat.transmission = 0;
        mat.transparent = false;
        mat.opacity = 1.0;
      }
      // Subtle SSS sheen visual approximation in Three.js viewport
      if (obj.subsurface > 0.02) {
        mat.sheen = obj.subsurface;
        mat.sheenRoughness = 0.45;
        mat.sheenColor.set(obj.subsurfaceColor);
      } else {
        mat.sheen = 0;
      }
      if (obj.emissionStrength > 0.01) {
        mat.emissive.set(obj.color);
        mat.emissiveIntensity = Math.min(2.5, obj.emissionStrength * 0.35);
      } else {
        mat.emissive.setHex(selectedId === obj.id && mode === 'select' ? 0x1e1308 : 0x000000);
        mat.emissiveIntensity = selectedId === obj.id && mode === 'select' ? 0.35 : 0;
      }
      mat.wireframe = wireframe;
      mat.needsUpdate = true;
    });

    notifyHistory();
    requestRenderRef.current();
  }, [objects, selectedId, wireframe, mode, activeGlbUrl]);

  // Sync exponential fog
  useEffect(() => {
    const scene = sceneRef.current;
    if (!scene) return;
    if (fog.enabled) {
      scene.fog = new THREE.FogExp2(fog.color, Math.min(0.05, fog.density * 2.5));
    } else {
      scene.fog = null;
    }
    requestRenderRef.current();
  }, [fog]);

  // Sync ground grid visibility
  useEffect(() => {
    if (gridRef.current) {
      gridRef.current.visible = showGrid;
      requestRenderRef.current();
    }
  }, [showGrid]);

  // Load real baked GLB from native engine when activeGlbUrl changes
  useEffect(() => {
    const scene = sceneRef.current;
    const cam = cameraRef.current;
    const ctrl = controlsRef.current;
    if (!scene || !cam || !ctrl) return;

    if (glbGroupRef.current) {
      scene.remove(glbGroupRef.current);
      glbGroupRef.current.traverse((child) => {
        if ((child as THREE.Mesh).isMesh) {
          const m = child as THREE.Mesh;
          m.geometry?.dispose();
          if (Array.isArray(m.material)) m.material.forEach((mm) => mm.dispose());
          else m.material?.dispose();
        }
      });
      glbGroupRef.current = null;
      mixerRef.current = null;
      animClipsRef.current = [];
    }

    if (!activeGlbUrl) {
      requestRenderRef.current();
      return;
    }

    let cancelled = false;
    const loader = new GLTFLoader();
    loader.load(
      activeGlbUrl,
      (gltf) => {
        if (cancelled || !sceneRef.current) return;
        const root = gltf.scene;
        root.traverse((c) => {
          if ((c as THREE.Mesh).isMesh) {
            const m = c as THREE.Mesh;
            m.castShadow = true;
            m.receiveShadow = true;
          }
        });
        sceneRef.current.add(root);
        glbGroupRef.current = root;

        if (gltf.animations && gltf.animations.length > 0) {
          const mixer = new THREE.AnimationMixer(root);
          gltf.animations.forEach((clip) => mixer.clipAction(clip).play());
          mixer.setTime(propsRef.current.timelineSec);
          mixerRef.current = mixer;
          animClipsRef.current = gltf.animations;
        }

        // Frame camera nicely onto imported/baked GLB bounds
        const box = new THREE.Box3().setFromObject(root);
        if (!box.isEmpty()) {
          const center = box.getCenter(new THREE.Vector3());
          const size = box.getSize(new THREE.Vector3());
          const diag = Math.max(4, size.length());
          ctrl.target.copy(center);
          cam.position.set(center.x + diag * 0.72, center.y + diag * 0.42, center.z + diag * 0.85);
          ctrl.update();
        }
        requestRenderRef.current();
      },
      undefined,
      () => {
        /* ignore transient load cancel */
      },
    );

    return () => {
      cancelled = true;
    };
  }, [activeGlbUrl]);

  // Scrub baked physics/IK GLB animation when timelineSec changes
  useEffect(() => {
    if (mixerRef.current && glbGroupRef.current) {
      mixerRef.current.setTime(timelineSec);
      requestRenderRef.current();
    } else if (!activeGlbUrl) {
      requestRenderRef.current();
    }
  }, [timelineSec, activeGlbUrl]);

  return (
    <div className="relative w-full h-full bg-[#0f1115] overflow-hidden">
      <div ref={mountRef} className="w-full h-full" />
      {contextLost && (
        <div className="absolute inset-0 flex items-center justify-center bg-[#0f1115]/95 z-20">
          <div className="text-center space-y-2 border border-[#262b36] bg-[#161920] px-6 py-4 rounded-lg">
            <p className="text-sm font-semibold text-slate-100">WebGL Context Paused</p>
            <p className="text-xs text-slate-400">Restoring graphics pipeline or switch to Native CPU Render (F12).</p>
          </div>
        </div>
      )}
    </div>
  );
});
