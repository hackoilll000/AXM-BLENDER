import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  Box,
  Camera,
  ChevronDown,
  ChevronUp,
  Code2,
  Download,
  Eye,
  Film,
  Flame,
  FolderInput,
  Gamepad2,
  Grid,
  Image as ImageIcon,
  Layers,
  MousePointer,
  Paintbrush,
  Pause,
  Play,
  Plus,
  Redo2,
  RotateCcw,
  ShieldCheck,
  Sparkles,
  Trash2,
  Undo2,
  X,
} from 'lucide-react';
import { ModifierStackPanel } from './components/ModifierStackPanel';
import { OutlinerPanel } from './components/OutlinerPanel';
import { PlaytestViewport } from './components/PlaytestViewport';
import { serializeShaderGraphJson, ShaderGraphPanel } from './components/ShaderGraphPanel';
import { StudioViewport, StudioViewportHandle } from './components/StudioViewport';
import {
  CinemaCameraConfig,
  InteractionMode,
  PhysicsImpactEvent,
  PrimitiveKind,
  RenderEngineMode,
  RenderModalState,
  SculptBrushKind,
  ShaderGraphConfig,
  StudioObject,
  TopologyReport,
  VisionPassMode,
  VolumetricFogConfig,
  WorkspaceTab,
} from './types/studio';

function hexToRgbArray(hex: string): [number, number, number] {
  const clean = hex.replace('#', '');
  const n = Number.parseInt(clean.length === 3 ? clean.replace(/(.)/g, '$1$1') : clean, 16);
  if (!Number.isFinite(n)) return [0.8, 0.5, 0.2];
  return [
    Number((((n >> 16) & 255) / 255).toFixed(3)),
    Number((((n >> 8) & 255) / 255).toFixed(3)),
    Number(((n & 255) / 255).toFixed(3)),
  ];
}

function defaultDslForKind(kind: PrimitiveKind): string {
  if (kind === 'sphere') return 'sphere(1.35, 32, 20)';
  if (kind === 'torus') return 'torus(1.25, 0.42, 36, 18)';
  if (kind === 'cylinder') return 'cylinder(1.0, 2.3, 32)';
  if (kind === 'cone') return 'cone(1.25, 0.0, 2.3, 32)';
  if (kind === 'screw') return 'screw(1.15, 0.24, 1.05, 2.5, 48, 10)';
  if (kind === 'bezier_tube') return 'bezier_tube(-1.5,-0.5,0,-0.6,1.8,0.6,0.6,-1.6,-0.6,1.5,0.7,0,0.26,24,12)';
  return 'box(2.2, 2.2, 2.2) |> bevel(0.16, 2, edges(all))';
}

const INITIAL_OBJECTS: StudioObject[] = [
  {
    id: 'obj_hero_sculpt',
    name: 'Sculpt_Clay_Sphere',
    type: 'sphere',
    dsl: 'sphere(1.35, 32, 20)',
    position: [0, 1.4, 0],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    color: '#e87d0d',
    metallic: 0.12,
    roughness: 0.28,
    clearcoat: 0.35,
    transmission: 0.0,
    ior: 1.5,
    subsurface: 0.65,
    subsurfaceColor: '#ffb36b',
    emissionStrength: 0,
    subdivisions: 2,
  },
  {
    id: 'obj_chrome_torus',
    name: 'Alloy_Gyro_Torus',
    type: 'torus',
    dsl: 'torus(1.25, 0.42, 36, 18)',
    position: [3.2, 1.3, -0.6],
    rotation: [22, 18, 0],
    scale: [0.9, 0.9, 0.9],
    color: '#cbd5e1',
    metallic: 0.94,
    roughness: 0.14,
    clearcoat: 0.6,
    transmission: 0.0,
    ior: 1.5,
    subsurface: 0,
    subsurfaceColor: '#ffffff',
    emissionStrength: 0,
    subdivisions: 2,
  },
  {
    id: 'obj_jade_prism',
    name: 'Jade_Crystal_Cone',
    type: 'cone',
    dsl: 'cone(1.25, 0.0, 2.3, 32)',
    position: [-3.0, 1.15, 0.4],
    rotation: [0, 0, 0],
    scale: [1, 1, 1],
    color: '#10b981',
    metallic: 0.0,
    roughness: 0.18,
    clearcoat: 0.5,
    transmission: 0.35,
    ior: 1.54,
    subsurface: 0.78,
    subsurfaceColor: '#6ee7b7',
    emissionStrength: 0,
    subdivisions: 2,
  },
];

export default function App() {
  const viewportRef = useRef<StudioViewportHandle>(null);

  // Primary navigation & workbench state
  const [activeTab, setActiveTab] = useState<WorkspaceTab>('viewport');
  const [interactionMode, setInteractionMode] = useState<InteractionMode>('sculpt');
  const [wireframe, setWireframe] = useState(false);
  const [showGrid, setShowGrid] = useState(true);
  const [shadowCatcher, setShadowCatcher] = useState(false);
  const [dockCollapsed, setDockCollapsed] = useState(false);

  // Objects & selection
  const [objects, setObjects] = useState<StudioObject[]>(INITIAL_OBJECTS);
  const [selectedId, setSelectedId] = useState<string | null>(INITIAL_OBJECTS[0].id);

  // Sculpting controls
  const [brush, setBrush] = useState<SculptBrushKind>('clay');
  const [brushRadius, setBrushRadius] = useState(0.55);
  const [brushStrength, setBrushStrength] = useState(0.45);
  const [canUndo, setCanUndo] = useState(false);
  const [canRedo, setCanRedo] = useState(false);
  const [sculptVertCount, setSculptVertCount] = useState(0);

  // Camera DoF & Volumetric Fog
  const [cameraConfig, setCameraConfig] = useState<CinemaCameraConfig>({
    eye: [7.5, 5.2, 8.5],
    target: [0, 1.0, 0],
    fov: 42,
    aperture: 0.25,
    focusDistance: 11.5,
    shutter: 0.012,
  });
  const [fog, setFog] = useState<VolumetricFogConfig>({
    enabled: true,
    density: 0.004,
    anisotropy: 0.68,
    color: '#0f131c',
  });

  // Pipe DSL, Importer & Scene preset state
  const [pipeDsl, setPipeDsl] = useState('box(14, 10, 14) |> bevel(1.2, 2, edges(all)) |> fracture(6, 42)');
  const [importPath, setImportPath] = useState('');
  const [activeSceneFile, setActiveSceneFile] = useState<string | null>(null);
  const [activeGlbUrl, setActiveGlbUrl] = useState<string | null>(null);

  // Physics & Timeline state
  const [fps, setFps] = useState(30);
  const [durationSec, setDurationSec] = useState(2.0);
  const [currentFrame, setCurrentFrame] = useState(1);
  const [isPlaying, setIsPlaying] = useState(false);
  const [physicsImpacts, setPhysicsImpacts] = useState<PhysicsImpactEvent[]>([]);

  // Topology audit
  const [topology, setTopology] = useState<TopologyReport | null>(null);

  // Thumbnail Studio state
  const [thumbPreset, setThumbPreset] = useState<'youtube' | 'shorts' | 'square' | 'hd'>('youtube');
  const [thumbTitle, setThumbTitle] = useState('AXM-BLENDER V4');
  const [thumbSubtitle, setThumbSubtitle] = useState('PHYSICS + VORONOI SHATTER + CPU PATH TRACING');
  const [thumbBadge, setThumbBadge] = useState('ZERO-GPU');
  const [thumbSamples, setThumbSamples] = useState(6);
  const [thumbResultUrl, setThumbResultUrl] = useState<string | null>(null);

  // Custom Scene Code editor
  const [sceneCodeText, setSceneCodeText] = useState('');

  // v6.0 Engine & Compositor options
  const [renderEngine, setRenderEngine] = useState<RenderEngineMode>('hybrid');
  const [upscale2x, setUpscale2x] = useState(true);
  const [moviePreset, setMoviePreset] = useState(false);
  const [cinemaBars, setCinemaBars] = useState(false);

  // v8.0 AI Vision Overlay & Live SSE Sync state
  const [visionPass, setVisionPass] = useState<VisionPassMode>('beauty');
  const [visionOverlayUrl, setVisionOverlayUrl] = useState<string | null>(null);
  const [visionLegend, setVisionLegend] = useState<Array<{ hex: string; name: string }>>([]);
  const [visionBusy, setVisionBusy] = useState(false);
  const [liveSyncConnected, setLiveSyncConnected] = useState(false);
  const suppressSyncRef = useRef(false);

  // Async busy status & modal output
  const [busyLabel, setBusyLabel] = useState<string | null>(null);
  const [statusNotice, setStatusNotice] = useState<{ kind: 'ok' | 'error'; text: string } | null>(null);
  const [renderModal, setRenderModal] = useState<RenderModalState | null>(null);

  const selectedObj = useMemo(
    () => objects.find((o) => o.id === selectedId) || null,
    [objects, selectedId],
  );

  const totalFrames = Math.max(2, Math.round(durationSec * fps));
  const timelineSec = ((currentFrame - 1) / Math.max(1, fps));

  // Animation playback loop
  useEffect(() => {
    if (!isPlaying) return;
    const interval = window.setInterval(() => {
      setCurrentFrame((prev) => (prev >= totalFrames ? 1 : prev + 1));
    }, 1000 / Math.max(10, fps));
    return () => window.clearInterval(interval);
  }, [isPlaying, fps, totalFrames]);

  // Build valid .axmscene JSON object from live Workbench state
  const buildInlineSceneJson = useCallback(() => {
    const snap = viewportRef.current?.getCameraSnapshot() || { eye: cameraConfig.eye, target: cameraConfig.target };
    return {
      name: 'AXM_Studio_Live_Scene',
      fps,
      duration: durationSec,
      floor_y: 0.0,
      show_floor: true,
      show_grid: showGrid,
      shadow_catcher: shadowCatcher,
      floor_color: [0.09, 0.1, 0.13],
      fog: {
        enabled: fog.enabled,
        density: fog.density,
        color: hexToRgbArray(fog.color),
        anisotropy: fog.anisotropy,
        height_falloff: 0.025,
        scatter_albedo: [0.95, 0.88, 0.78],
        volumetric_steps: 10,
      },
      camera: {
        eye: snap.eye,
        target: snap.target,
        up: [0, 1, 0],
        fov: cameraConfig.fov,
        aperture: cameraConfig.aperture,
        focus_distance: cameraConfig.focusDistance,
        shutter_open: -cameraConfig.shutter * 0.5,
        shutter_close: cameraConfig.shutter * 0.5,
      },
      lights: [
        {
          name: 'StudioKeySpot',
          type: 'spot',
          pos: [12, 20, 14],
          dir: [-0.45, -0.78, -0.45],
          color: [1.0, 0.9, 0.76],
          intensity: 18.0,
          spot_angle: 48.0,
        },
        {
          name: 'CoolRimRect',
          type: 'area_rect',
          pos: [-14, 12, -14],
          dir: [0.58, -0.35, 0.7],
          color: [0.48, 0.76, 1.0],
          intensity: 7.5,
          width: 12,
          height: 8,
        },
        {
          name: 'StudioAmbient',
          type: 'studio_hdri',
          color: [0.88, 0.92, 1.0],
          intensity: 0.55,
        },
      ],
      objects: objects.map((o) => ({
        name: o.name,
        dsl: o.dsl || defaultDslForKind(o.type),
        pos: o.position,
        rot: o.rotation,
        scale: o.scale,
        material: {
          albedo: hexToRgbArray(o.color),
          metallic: o.metallic,
          roughness: o.roughness,
          clearcoat: o.clearcoat,
          clearcoat_roughness: o.clearcoatRoughness ?? 0.08,
          sheen: o.sheen ?? 0,
          anisotropy: o.anisotropy ?? 0,
          transmission: o.transmission,
          ior: o.ior,
          subsurface: o.subsurface,
          subsurface_color: hexToRgbArray(o.subsurfaceColor),
          emission: hexToRgbArray(o.color),
          emission_strength: o.emissionStrength,
          ...(serializeShaderGraphJson(o.shaderGraph) ? { shader_graph: serializeShaderGraphJson(o.shaderGraph) } : {}),
        },
      })),
    };
  }, [objects, cameraConfig, fog, fps, durationSec, showGrid, shadowCatcher]);

  // Connect to live SSE stream so MCP/AI agent edits update Studio immediately
  useEffect(() => {
    let es: EventSource | null = null;
    try {
      es = new EventSource('/api/live/events');
      es.onopen = () => setLiveSyncConnected(true);
      es.onerror = () => setLiveSyncConnected(false);
      es.addEventListener('scene_update', (evt) => {
        try {
          const payload = JSON.parse((evt as MessageEvent).data);
          if (!payload || payload.source === 'studio') return;
          const scene = payload.scene;
          if (!scene || typeof scene !== 'object') return;
          suppressSyncRef.current = true;
          if (typeof scene.show_grid === 'boolean') setShowGrid(scene.show_grid);
          if (scene.camera && Array.isArray(scene.camera.eye) && Array.isArray(scene.camera.target)) {
            const eye = scene.camera.eye.slice(0, 3).map(Number) as [number, number, number];
            const target = scene.camera.target.slice(0, 3).map(Number) as [number, number, number];
            setCameraConfig((prev) => ({
              ...prev,
              eye,
              target,
              ...(typeof scene.camera.fov === 'number' ? { fov: scene.camera.fov } : {}),
            }));
            viewportRef.current?.setCameraExact(eye, target);
          }
          if (Array.isArray(scene.objects) && scene.objects.length > 0 && !activeSceneFile) {
            const rgbToHex = (arr: unknown, fallback: string) => {
              if (!Array.isArray(arr) || arr.length < 3) return fallback;
              const c = (v: unknown) => Math.max(0, Math.min(255, Math.round(Number(v) * 255))).toString(16).padStart(2, '0');
              return `#${c(arr[0])}${c(arr[1])}${c(arr[2])}`;
            };
            const inferKind = (dsl: string): PrimitiveKind => {
              const l = dsl.toLowerCase();
              if (l.includes('sphere')) return 'sphere';
              if (l.includes('torus')) return 'torus';
              if (l.includes('cylinder')) return 'cylinder';
              if (l.includes('cone')) return 'cone';
              return 'box';
            };
            const mapped: StudioObject[] = scene.objects.map((so: any, i: number) => ({
              id: `live_${String(so.name || i).replace(/[^a-zA-Z0-9_-]/g, '_')}`,
              name: String(so.name || `Object_${i + 1}`),
              type: inferKind(String(so.dsl || 'box')),
              dsl: String(so.dsl || 'box(2,2,2)'),
              position: Array.isArray(so.pos) ? (so.pos.slice(0, 3).map(Number) as [number, number, number]) : [0, 1, 0],
              rotation: Array.isArray(so.rot) ? (so.rot.slice(0, 3).map(Number) as [number, number, number]) : [0, 0, 0],
              scale: Array.isArray(so.scale) ? (so.scale.slice(0, 3).map(Number) as [number, number, number]) : [1, 1, 1],
              color: rgbToHex(so.material?.albedo, '#cbd5e1'),
              metallic: Number(so.material?.metallic ?? 0.1),
              roughness: Number(so.material?.roughness ?? 0.35),
              clearcoat: Number(so.material?.clearcoat ?? 0),
              transmission: Number(so.material?.transmission ?? 0),
              ior: Number(so.material?.ior ?? 1.5),
              subsurface: Number(so.material?.subsurface ?? 0),
              subsurfaceColor: rgbToHex(so.material?.subsurface_color, '#ffb36b'),
              emissionStrength: Number(so.material?.emission_strength ?? 0),
              subdivisions: 2,
              visible: so.visible !== false,
            }));
            setObjects(mapped);
          }
          window.setTimeout(() => { suppressSyncRef.current = false; }, 120);
        } catch {
          suppressSyncRef.current = false;
        }
      });
    } catch {
      setLiveSyncConnected(false);
    }
    return () => {
      es?.close();
    };
  }, [activeSceneFile]);

  // Push human Studio edits back to the live MCP session (debounced)
  const syncTimerRef = useRef<number | null>(null);
  useEffect(() => {
    if (suppressSyncRef.current || activeSceneFile) return;
    if (syncTimerRef.current) window.clearTimeout(syncTimerRef.current);
    syncTimerRef.current = window.setTimeout(() => {
      void fetch('/api/live/sync', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ source: 'studio', scene: buildInlineSceneJson() }),
      }).catch(() => {});
    }, 350);
    return () => {
      if (syncTimerRef.current) window.clearTimeout(syncTimerRef.current);
    };
  }, [objects, cameraConfig, fog, showGrid, activeSceneFile, buildInlineSceneJson]);

  useEffect(() => {
    if (!activeSceneFile && activeTab === 'code') {
      setSceneCodeText(JSON.stringify(buildInlineSceneJson(), null, 2));
    }
  }, [activeTab, activeSceneFile, buildInlineSceneJson]);

  const callMcp = useCallback(async (tool: string, args: Record<string, unknown>, label: string) => {
    setBusyLabel(label);
    setStatusNotice(null);
    try {
      const res = await fetch('/api/mcp/tool', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ tool, arguments: args }),
      });
      const data = await res.json();
      if (!res.ok || data.success !== true) {
        throw new Error(data.error || `Native tool ${tool} failed`);
      }
      return data as Record<string, any>;
    } catch (err) {
      const msg = err instanceof Error ? err.message : 'Execution failed';
      setStatusNotice({ kind: 'error', text: msg });
      return null;
    } finally {
      setBusyLabel(null);
    }
  }, []);

  const runVisionPass = useCallback(async (pass: VisionPassMode) => {
    setVisionPass(pass);
    if (pass === 'beauty') {
      setVisionOverlayUrl(null);
      setVisionLegend([]);
      return;
    }
    setVisionBusy(true);
    try {
      const payload: Record<string, unknown> = {
        pass,
        width: 960,
        height: 540,
        no_grid: !showGrid,
      };
      if (activeSceneFile) {
        payload.scene_file = activeSceneFile;
      } else {
        payload.scene = buildInlineSceneJson();
      }
      const res = await fetch('/api/mcp/tool', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ tool: 'axm_look', arguments: payload }),
      });
      const data = await res.json();
      if (!res.ok || data.success !== true) {
        throw new Error(data.error || `Vision pass '${pass}' failed`);
      }
      if (data.image_url) {
        setVisionOverlayUrl(`${data.image_url}?t=${Date.now()}`);
      }
      const legendObj = data.legend;
      if (legendObj && typeof legendObj === 'object') {
        const entries = Object.entries(legendObj).map(([hex, name]) => ({
          hex,
          name: String(name),
        }));
        setVisionLegend(entries);
      } else {
        setVisionLegend([]);
      }
      setStatusNotice({
        kind: 'ok',
        text: `AI Vision '${pass}' pass rendered in ${Math.round(data.render?.render_ms || data.elapsed_ms || 0)} ms.`,
      });
    } catch (err) {
      setStatusNotice({ kind: 'error', text: err instanceof Error ? err.message : 'Vision pass failed' });
    } finally {
      setVisionBusy(false);
    }
  }, [activeSceneFile, buildInlineSceneJson, showGrid]);

  const triggerF12Render = useCallback(async () => {
    const args: Record<string, unknown> = {
      width: moviePreset ? 1920 : 960,
      height: moviePreset ? 1080 : 540,
      samples: renderEngine === 'pathtrace' ? 12 : 8,
      bounces: 4,
      engine: renderEngine,
      upscale: upscale2x,
      cinema_bars: cinemaBars,
      ...(moviePreset ? { preset: 'movie' } : {}),
      aperture: cameraConfig.aperture,
      focus_dist: cameraConfig.focusDistance,
      shutter: cameraConfig.shutter,
      time: timelineSec,
      export_glb: false,
      output: 'studio_f12_render.png',
    };
    if (activeSceneFile) {
      args.scene_file = activeSceneFile;
      args.simulate_physics = physicsImpacts.length > 0;
    } else {
      args.scene = buildInlineSceneJson();
    }

    const res = await callMcp('axm_render_scene', args, `Rendering (${renderEngine.toUpperCase()})...`);
    if (res?.render_url) {
      const url = `${res.render_url}?t=${Date.now()}`;
      setRenderModal({
        title: `Native ${String(res.engine || renderEngine).toUpperCase()} Render (${res.render?.width}x${res.render?.height})`,
        kind: 'image',
        url,
        stats: [
          { label: 'Render Time', value: `${Math.round(res.render?.render_ms || res.elapsed_ms || 0)} ms` },
          { label: 'Engine', value: `${String(res.engine || renderEngine)}${res.upscale_2x ? ' + 2x CAS' : ''}` },
          { label: 'Triangles', value: `${res.total_tri_count || 0}` },
          { label: 'Peak Memory', value: `${Number(res.peak_rss_mb || 0).toFixed(1)} MB` },
        ],
      });
    }
  }, [activeSceneFile, buildInlineSceneJson, callMcp, cameraConfig, cinemaBars, moviePreset, physicsImpacts.length, renderEngine, timelineSec, upscale2x]);

  // Global keyboard shortcuts (F12 render, Ctrl+Z undo, Ctrl+Y redo)
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement)?.tagName;
      const isEditingText = tag === 'INPUT' || tag === 'TEXTAREA';
      if (e.key === 'F12') {
        e.preventDefault();
        void triggerF12Render();
        return;
      }
      if (!isEditingText && (e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') {
        e.preventDefault();
        if (e.shiftKey) viewportRef.current?.redoSculpt();
        else viewportRef.current?.undoSculpt();
      } else if (!isEditingText && (e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'y') {
        e.preventDefault();
        viewportRef.current?.redoSculpt();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [triggerF12Render]);

  const loadPresetScene = async (preset: 'clay' | 'cinema_v4' | 'turbine') => {
    if (preset === 'clay') {
      setActiveSceneFile(null);
      setActiveGlbUrl(null);
      setPhysicsImpacts([]);
      setObjects(INITIAL_OBJECTS);
      setSelectedId(INITIAL_OBJECTS[0].id);
      setDurationSec(2.0);
      setFps(30);
      setCurrentFrame(1);
      setInteractionMode('sculpt');
      setStatusNotice({ kind: 'ok', text: 'Loaded editable Sculpt Clay studio scene.' });
      return;
    }

    const sceneFile = preset === 'cinema_v4' ? 'scenes/cinema_vfx_v4.axmscene' : 'scenes/turbine_studio.axmscene';
    setActiveSceneFile(sceneFile);
    try {
      const rawText = await fetch(`/api/scenes/${sceneFile.replace('scenes/', '')}`).then((r) => r.text());
      setSceneCodeText(rawText);
    } catch {
      /* ignore preview code failure */
    }

    const data = await callMcp(
      'axm_simulate_physics',
      {
        scene_file: sceneFile,
        fps: preset === 'cinema_v4' ? 30 : 24,
        frames: preset === 'cinema_v4' ? 60 : 48,
        export_glb: true,
        glb_output: preset === 'cinema_v4' ? 'cinema_v4_preview.glb' : 'turbine_preview.glb',
      },
      `Building & Simulating ${preset}...`,
    );
    if (data) {
      setDurationSec(2.0);
      setFps(preset === 'cinema_v4' ? 30 : 24);
      setCurrentFrame(1);
      setPhysicsImpacts(Array.isArray(data.physics_impacts) ? data.physics_impacts : []);
      if (data.glb_url) setActiveGlbUrl(`${data.glb_url}?t=${Date.now()}`);
      setStatusNotice({
        kind: 'ok',
        text: `Loaded ${data.scene_name} (${data.total_tri_count} tris, ${data.physics_impact_count || 0} physics impacts baked in ${Math.round(data.physics_sim_ms || 0)} ms).`,
      });
    }
  };

  const runPhysicsBake = async () => {
    const args: Record<string, unknown> = {
      fps,
      frames: totalFrames,
      export_glb: true,
      glb_output: 'baked_physics_scene.glb',
      events_output: 'baked_physics_events.json',
    };
    if (activeSceneFile) args.scene_file = activeSceneFile;
    else args.scene = buildInlineSceneJson();

    const data = await callMcp('axm_simulate_physics', args, 'Simulating Rigid-Body, Shatter, Cloth & IK...');
    if (data) {
      setPhysicsImpacts(Array.isArray(data.physics_impacts) ? data.physics_impacts : []);
      if (data.glb_url) setActiveGlbUrl(`${data.glb_url}?t=${Date.now()}`);
      setCurrentFrame(1);
      setStatusNotice({
        kind: 'ok',
        text: `Physics baked in ${Math.round(data.physics_sim_ms || 0)} ms · ${data.physics_impact_count || 0} impacts recorded.`,
      });
    }
  };

  const runPipeBuild = async () => {
    const trimmed = pipeDsl.trim();
    if (!trimmed) return;
    const data = await callMcp(
      'axm_export_model',
      { dsl: trimmed, format: 'glb', output: 'pipe_built.glb' },
      'Evaluating Pipe DSL in Native Engine...',
    );
    if (data?.download_url) {
      setActiveGlbUrl(`${data.download_url}?t=${Date.now()}`);
      if (data.topology) setTopology(data.topology);
      setStatusNotice({
        kind: 'ok',
        text: `Built Pipe DSL mesh (${data.topology?.tri_count || 0} tris, watertight: ${data.topology?.is_watertight ? 'YES' : 'NO'}) in ${Number(data.build_ms || 0).toFixed(2)} ms.`,
      });
    }
  };

  const runModelImport = async () => {
    const p = importPath.trim();
    if (!p) {
      setStatusNotice({ kind: 'error', text: 'Enter a relative path inside scenes/, outputs/, or assets/ (e.g. outputs/pipe_built.glb).' });
      return;
    }
    const data = await callMcp(
      'axm_import_model',
      { path: p, export_format: 'glb', output: 'imported_preview.glb' },
      'Importing 3D Mesh...',
    );
    if (data?.download_url) {
      setActiveGlbUrl(`${data.download_url}?t=${Date.now()}`);
      if (data.topology) setTopology(data.topology);
      setStatusNotice({
        kind: 'ok',
        text: `Imported ${data.imported_path} (${data.topology?.tri_count || 0} tris, watertight: ${data.topology?.is_watertight ? 'YES' : 'NO'}).`,
      });
    }
  };

  const runTopologyAudit = async () => {
    const dsl = selectedObj?.dsl || pipeDsl;
    const data = await callMcp('axm_check_topology', { dsl }, 'Running Half-Edge Manifold Audit...');
    if (data?.topology) {
      setTopology(data.topology as TopologyReport);
      setStatusNotice({
        kind: 'ok',
        text: `Topology audit: ${data.topology.tri_count} tris, ${data.topology.open_edges} open edges, Euler χ=${data.topology.euler_characteristic}.`,
      });
    }
  };

  const runExportFormat = async (format: 'glb' | 'stl' | 'obj' | 'kineta') => {
    const ext = format === 'kineta' ? '.kineta.json' : `.${format}`;
    const outName = `axm_export_${Date.now()}${ext}`;
    const exportArgs: Record<string, unknown> = activeSceneFile
      ? { scene_file: activeSceneFile, format, output: outName }
      : { dsl: selectedObj?.dsl || pipeDsl, format, output: outName };

    const data = await callMcp(
      'axm_export_model',
      exportArgs,
      `Exporting verified ${format.toUpperCase()}...`,
    );
    if (data?.download_url) {
      if (data.topology) setTopology(data.topology);
      const vertCount = data.topology?.vert_count ?? data.total_vert_count ?? 0;
      const triCount = data.topology?.tri_count ?? data.total_tri_count ?? 0;
      const isWatertight = data.topology ? data.topology.is_watertight : Boolean(data.all_watertight);
      setRenderModal({
        title: `Verified ${format.toUpperCase()} Export Ready`,
        kind: 'export',
        url: data.download_url,
        stats: [
          { label: 'Format', value: format.toUpperCase() },
          { label: 'Vertices', value: `${vertCount}` },
          { label: 'Triangles', value: `${triCount}` },
          { label: 'Watertight', value: isWatertight ? 'Yes (0 open edges)' : 'Open' },
        ],
      });
    }
  };

  const runPreviewGrid = async () => {
    const dsl = selectedObj?.dsl || pipeDsl;
    const data = await callMcp(
      'axm_render_preview',
      { dsl, width: 360, height: 240, samples: 6, bounces: 4, output: 'studio_preview_2x2.png' },
      'Rendering 2x2 Path-Traced Sheet...',
    );
    if (data?.preview_url) {
      setRenderModal({
        title: '2x2 Multi-Angle CPU Path-Trace Sheet',
        kind: 'image',
        url: `${data.preview_url}?t=${Date.now()}`,
        stats: [
          { label: 'Resolution', value: `${data.preview_grid?.width || 720}x${data.preview_grid?.height || 480}` },
          { label: 'Render Time', value: `${Math.round(data.preview_grid?.render_ms || 0)} ms` },
          { label: 'Peak RSS', value: `${Number(data.peak_rss_mb || 0).toFixed(1)} MB` },
        ],
      });
    }
  };

  const runCinemaVideo = async () => {
    const args: Record<string, unknown> = {
      width: moviePreset ? 1920 : 640,
      height: moviePreset ? 1080 : 360,
      frames: Math.min(moviePreset ? 36 : 60, totalFrames),
      fps: moviePreset ? 60 : fps,
      samples: renderEngine === 'raster' ? 1 : 3,
      bounces: 3,
      engine: renderEngine,
      upscale: upscale2x,
      cinema_bars: cinemaBars,
      ...(moviePreset ? { preset: 'movie' } : {}),
      aperture: cameraConfig.aperture,
      focus_dist: cameraConfig.focusDistance,
      shutter: cameraConfig.shutter,
      output: 'studio_cinema_v6.mp4',
      export_glb: false,
    };
    if (activeSceneFile) args.scene_file = activeSceneFile;
    else args.scene = buildInlineSceneJson();

    const data = await callMcp('axm_render_cinema_video', args, `Encoding H.264 Video (${renderEngine.toUpperCase()})...`);
    if (data?.video_url) {
      setRenderModal({
        title: 'H.264 yuv420p Cinema Video Render',
        kind: 'video',
        url: `${data.video_url}?t=${Date.now()}`,
        stats: [
          { label: 'Resolution', value: `${data.video?.width}x${data.video?.height}` },
          { label: 'Frames', value: `${data.video?.frames} @ ${data.video?.fps} fps` },
          { label: 'Render Time', value: `${Math.round(data.video?.render_ms || 0)} ms` },
          { label: 'Impacts', value: `${data.physics_impact_count || 0}` },
        ],
      });
    }
  };

  const runThumbnailRender = async () => {
    const dsl = selectedObj?.dsl || pipeDsl;
    const data = await callMcp(
      'axm_render_thumbnail',
      {
        dsl,
        preset: thumbPreset,
        title: thumbTitle,
        subtitle: thumbSubtitle,
        badge: thumbBadge,
        samples: thumbSamples,
        output: `thumb_${thumbPreset}.png`,
      },
      'Rendering 2D + 3D Studio Thumbnail...',
    );
    if (data?.thumbnail_url) {
      setThumbResultUrl(`${data.thumbnail_url}?t=${Date.now()}`);
      setStatusNotice({ kind: 'ok', text: `Thumbnail rendered in ${Math.round(data.thumbnail?.render_ms || 0)} ms.` });
    }
  };

  const downloadSculptedObj = () => {
    const exported = viewportRef.current?.exportSelectedObj();
    if (!exported) {
      setStatusNotice({ kind: 'error', text: 'Select a sculpted object in editable mode first.' });
      return;
    }
    const blob = new Blob([exported.text], { type: 'text/plain;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = exported.filename;
    a.click();
    URL.revokeObjectURL(url);
    setStatusNotice({ kind: 'ok', text: `Downloaded sculpted mesh as ${exported.filename}.` });
  };

  const addObject = (kind: PrimitiveKind) => {
    setActiveSceneFile(null);
    setActiveGlbUrl(null);
    const id = `obj_${Date.now()}`;
    const palette = ['#e87d0d', '#3b82f6', '#10b981', '#f59e0b', '#cbd5e1'];
    const idx = objects.length;
    const newObj: StudioObject = {
      id,
      name: `${kind[0].toUpperCase()}${kind.slice(1)}_${idx + 1}`,
      type: kind,
      dsl: defaultDslForKind(kind),
      position: [Number(((idx % 3) * 2.6 - 2.6).toFixed(1)), 1.3, Number((Math.floor(idx / 3) * 2.2).toFixed(1))],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      color: palette[idx % palette.length],
      metallic: kind === 'torus' ? 0.85 : 0.1,
      roughness: 0.25,
      clearcoat: 0.3,
      transmission: 0,
      ior: 1.5,
      subsurface: kind === 'sphere' ? 0.45 : 0,
      subsurfaceColor: '#ffb36b',
      emissionStrength: 0,
      subdivisions: 2,
    };
    setObjects((prev) => [...prev, newObj]);
    setSelectedId(id);
  };

  const updateSelected = (patch: Partial<StudioObject>) => {
    if (!selectedId) return;
    setObjects((prev) => prev.map((o) => (o.id === selectedId ? { ...o, ...patch } : o)));
  };

  const deleteObject = (id: string) => {
    setObjects((prev) => {
      const next = prev.filter((o) => o.id !== id);
      if (selectedId === id) setSelectedId(next[0]?.id || null);
      return next;
    });
  };

  const renderCustomSceneCode = async () => {
    try {
      const parsed = JSON.parse(sceneCodeText);
      const data = await callMcp(
        'axm_render_scene',
        {
          scene: parsed,
          width: moviePreset ? 1920 : 960,
          height: moviePreset ? 1080 : 540,
          samples: renderEngine === 'pathtrace' ? 10 : 6,
          bounces: 4,
          engine: renderEngine,
          upscale: upscale2x,
          cinema_bars: cinemaBars,
          ...(moviePreset ? { preset: 'movie' } : {}),
          output: 'custom_scene_render.png',
          export_glb: true,
          glb_output: 'custom_scene.glb',
        },
        `Rendering Custom Scene JSON (${renderEngine.toUpperCase()})...`,
      );
      if (data?.glb_url) setActiveGlbUrl(`${data.glb_url}?t=${Date.now()}`);
      if (data?.render_url) {
        setRenderModal({
          title: `Custom Scene Render (${data.scene_name})`,
          kind: 'image',
          url: `${data.render_url}?t=${Date.now()}`,
          stats: [
            { label: 'Objects', value: `${data.object_count}` },
            { label: 'Triangles', value: `${data.total_tri_count}` },
            { label: 'Render Time', value: `${Math.round(data.render?.render_ms || 0)} ms` },
          ],
        });
      }
    } catch {
      setStatusNotice({ kind: 'error', text: 'Scene JSON contains a syntax error.' });
    }
  };

  return (
    <div className="flex flex-col h-screen bg-[#0f1115] text-slate-100 overflow-hidden">
      {/* Three-Zone Top Bar */}
      <header className="h-12 px-5 bg-[#161920] border-b border-[#262b36] flex items-center justify-between gap-8 shrink-0">
        <a href="#viewport" onClick={(e) => { e.preventDefault(); setActiveTab('viewport'); }} className="text-sm font-bold tracking-tight text-slate-100 whitespace-nowrap shrink-0">
          AXM-BLENDER
        </a>

        <nav className="flex items-center gap-6 text-xs font-medium">
          {(
            [
              ['viewport', 'Viewport'],
              ['thumbnails', 'Thumbnails'],
              ['playtest', 'Playtest'],
              ['code', 'Scene Code'],
            ] as const
          ).map(([tabKey, label]) => (
            <button
              key={tabKey}
              onClick={() => setActiveTab(tabKey)}
              className={`py-1.5 border-b-2 transition-colors whitespace-nowrap shrink-0 cursor-pointer ${
                activeTab === tabKey
                  ? 'border-[#e87d0d] text-white'
                  : 'border-transparent text-slate-400 hover:text-slate-200'
              }`}
            >
              {label}
            </button>
          ))}
        </nav>

        <div className="shrink-0">
          <button
            onClick={() => void triggerF12Render()}
            disabled={Boolean(busyLabel)}
            className="flex items-center gap-2 px-4 py-1.5 bg-[#e87d0d] hover:bg-[#d16c06] disabled:opacity-50 text-white text-xs font-semibold rounded-md transition-colors whitespace-nowrap shrink-0 cursor-pointer"
          >
            <Camera className="w-3.5 h-3.5" />
            <span>{busyLabel ? busyLabel : 'Render (F12)'}</span>
          </button>
        </div>
      </header>

      {/* Non-blocking status banner */}
      {statusNotice && (
        <div
          className={`px-5 py-1.5 text-xs flex items-center justify-between border-b shrink-0 ${
            statusNotice.kind === 'error'
              ? 'bg-red-950/60 border-red-800/70 text-red-200'
              : 'bg-[#1a1f29] border-[#262b36] text-slate-200'
          }`}
        >
          <span>{statusNotice.text}</span>
          <button onClick={() => setStatusNotice(null)} className="text-slate-400 hover:text-white cursor-pointer" aria-label="Dismiss notification">
            <X className="w-3.5 h-3.5" />
          </button>
        </div>
      )}

      {/* Main Studio Body */}
      <div className="flex flex-1 min-h-0 overflow-hidden">
        {/* Left Workbench Panel */}
        <aside className="w-72 bg-[#161920] border-r border-[#262b36] flex flex-col shrink-0 overflow-y-auto">
          {/* Scene Presets */}
          <div className="p-4 border-b border-[#262b36] space-y-2.5">
            <div className="text-xs font-semibold text-slate-300">Studio Presets</div>
            <div className="grid grid-cols-3 gap-1.5">
              <button
                onClick={() => void loadPresetScene('clay')}
                className={`px-2 py-1.5 text-[11px] font-medium rounded border transition-colors whitespace-nowrap cursor-pointer ${
                  !activeSceneFile && !activeGlbUrl
                    ? 'bg-[#e87d0d]/20 border-[#e87d0d] text-orange-300'
                    : 'bg-[#0f1115] border-[#262b36] text-slate-300 hover:border-slate-500'
                }`}
              >
                Clay Sculpt
              </button>
              <button
                onClick={() => void loadPresetScene('cinema_v4')}
                className={`px-2 py-1.5 text-[11px] font-medium rounded border transition-colors whitespace-nowrap cursor-pointer ${
                  activeSceneFile === 'scenes/cinema_vfx_v4.axmscene'
                    ? 'bg-[#e87d0d]/20 border-[#e87d0d] text-orange-300'
                    : 'bg-[#0f1115] border-[#262b36] text-slate-300 hover:border-slate-500'
                }`}
              >
                Cinema VFX
              </button>
              <button
                onClick={() => void loadPresetScene('turbine')}
                className={`px-2 py-1.5 text-[11px] font-medium rounded border transition-colors whitespace-nowrap cursor-pointer ${
                  activeSceneFile === 'scenes/turbine_studio.axmscene'
                    ? 'bg-[#e87d0d]/20 border-[#e87d0d] text-orange-300'
                    : 'bg-[#0f1115] border-[#262b36] text-slate-300 hover:border-slate-500'
                }`}
              >
                Turbine
              </button>
            </div>
          </div>

          {/* Sculpting Toolbar */}
          <div className="p-4 border-b border-[#262b36] space-y-3">
            <div className="flex items-center justify-between">
              <span className="text-xs font-semibold text-slate-300">Tool Mode</span>
              <div className="flex items-center bg-[#0f1115] border border-[#262b36] rounded p-0.5 text-[11px]">
                <button
                  onClick={() => setInteractionMode('select')}
                  className={`flex items-center gap-1 px-2.5 py-1 rounded transition-colors cursor-pointer ${
                    interactionMode === 'select' ? 'bg-[#262b36] text-white' : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  <MousePointer className="w-3 h-3" /> Select
                </button>
                <button
                  onClick={() => { setInteractionMode('sculpt'); if (activeGlbUrl) setActiveGlbUrl(null); }}
                  className={`flex items-center gap-1 px-2.5 py-1 rounded transition-colors cursor-pointer ${
                    interactionMode === 'sculpt' ? 'bg-[#e87d0d] text-white' : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  <Paintbrush className="w-3 h-3" /> Sculpt
                </button>
              </div>
            </div>

            {interactionMode === 'sculpt' && (
              <div className="space-y-3 pt-1">
                <div className="grid grid-cols-5 gap-1">
                  {(['clay', 'smooth', 'grab', 'inflate', 'flatten'] as SculptBrushKind[]).map((b) => (
                    <button
                      key={b}
                      onClick={() => setBrush(b)}
                      className={`py-1.5 text-[11px] font-medium capitalize rounded border transition-colors cursor-pointer ${
                        brush === b
                          ? 'bg-[#e87d0d]/25 border-[#e87d0d] text-orange-200'
                          : 'bg-[#0f1115] border-[#262b36] text-slate-400 hover:text-slate-200'
                      }`}
                    >
                      {b}
                    </button>
                  ))}
                </div>

                <div className="space-y-1.5 text-[11px]">
                  <div className="flex justify-between text-slate-400">
                    <span>Brush Radius</span>
                    <span className="font-mono tabular-nums text-slate-200">{brushRadius.toFixed(2)}</span>
                  </div>
                  <input
                    type="range"
                    min="0.15"
                    max="2.2"
                    step="0.05"
                    value={brushRadius}
                    onChange={(e) => setBrushRadius(Number.parseFloat(e.target.value))}
                    className="w-full accent-[#e87d0d] cursor-pointer"
                  />
                </div>

                <div className="space-y-1.5 text-[11px]">
                  <div className="flex justify-between text-slate-400">
                    <span>Brush Strength</span>
                    <span className="font-mono tabular-nums text-slate-200">{brushStrength.toFixed(2)}</span>
                  </div>
                  <input
                    type="range"
                    min="0.05"
                    max="1.0"
                    step="0.05"
                    value={brushStrength}
                    onChange={(e) => setBrushStrength(Number.parseFloat(e.target.value))}
                    className="w-full accent-[#e87d0d] cursor-pointer"
                  />
                </div>

                <div className="flex items-center gap-1.5">
                  <button
                    onClick={() => viewportRef.current?.undoSculpt()}
                    disabled={!canUndo}
                    className="flex-1 flex items-center justify-center gap-1 py-1.5 bg-[#0f1115] border border-[#262b36] disabled:opacity-40 rounded text-[11px] hover:border-slate-500 cursor-pointer"
                    title="Undo Stroke (Ctrl+Z)"
                  >
                    <Undo2 className="w-3 h-3" /> Undo
                  </button>
                  <button
                    onClick={() => viewportRef.current?.redoSculpt()}
                    disabled={!canRedo}
                    className="flex-1 flex items-center justify-center gap-1 py-1.5 bg-[#0f1115] border border-[#262b36] disabled:opacity-40 rounded text-[11px] hover:border-slate-500 cursor-pointer"
                    title="Redo Stroke (Ctrl+Y)"
                  >
                    <Redo2 className="w-3 h-3" /> Redo
                  </button>
                  <button
                    onClick={() => selectedObj && updateSelected({ subdivisions: Math.min(4, selectedObj.subdivisions + 1) })}
                    disabled={!selectedObj || selectedObj.subdivisions >= 4}
                    className="px-2 py-1.5 bg-[#0f1115] border border-[#262b36] disabled:opacity-40 rounded text-[11px] hover:border-slate-500 cursor-pointer whitespace-nowrap"
                  >
                    +Detail
                  </button>
                  <button
                    onClick={() => void viewportRef.current?.displaceSelected(0.08, 2.4)}
                    disabled={!selectedObj}
                    className="px-2 py-1.5 bg-[#0f1115] border border-[#262b36] disabled:opacity-40 rounded text-[11px] hover:border-slate-500 cursor-pointer whitespace-nowrap"
                    title="Apply Procedural 3D Noise Displacement"
                  >
                    Noise
                  </button>
                </div>

                <div className="flex items-center justify-between text-[11px] text-slate-400">
                  <span className="font-mono tabular-nums">Verts: {sculptVertCount} · Hold Shift to invert</span>
                  <button onClick={downloadSculptedObj} className="text-orange-400 hover:text-orange-300 font-medium cursor-pointer">
                    Save OBJ
                  </button>
                </div>
              </div>
            )}
          </div>

          {/* v9.0 Outliner & Collections */}
          <OutlinerPanel
            objects={objects}
            selectedId={selectedId}
            activeGlbUrl={activeGlbUrl}
            onSelect={(id) => { setSelectedId(id); if (activeGlbUrl) setActiveGlbUrl(null); }}
            onAdd={addObject}
            onDelete={deleteObject}
            onToggleVisible={(id) => setObjects((prev) => prev.map((o) => o.id === id ? { ...o, visible: o.visible === false ? true : false } : o))}
            onToggleLocked={(id) => setObjects((prev) => prev.map((o) => o.id === id ? { ...o, locked: !o.locked } : o))}
          />

          {/* Native Pipe DSL & Importer */}
          <div className="p-4 space-y-3">
            <div className="space-y-1.5">
              <label className="block text-xs font-semibold text-slate-300">Pipe DSL Builder</label>
              <textarea
                rows={2}
                value={pipeDsl}
                onChange={(e) => setPipeDsl(e.target.value)}
                className="w-full bg-[#0f1115] border border-[#262b36] focus:border-[#e87d0d] outline-none rounded p-2 text-[11px] font-mono text-slate-200 resize-none"
              />
              <button
                onClick={() => void runPipeBuild()}
                disabled={Boolean(busyLabel)}
                className="w-full py-1.5 bg-[#232834] hover:bg-[#2d3342] border border-[#343b4d] text-xs font-medium text-slate-100 rounded transition-colors cursor-pointer"
              >
                Build & Preview Native GLB
              </button>
            </div>

            <div className="space-y-1.5 pt-2 border-t border-[#262b36]">
              <label className="block text-xs font-semibold text-slate-300">Import OBJ / STL / GLB</label>
              <div className="flex gap-1.5">
                <input
                  type="text"
                  placeholder="outputs/pipe_built.glb"
                  value={importPath}
                  onChange={(e) => setImportPath(e.target.value)}
                  className="flex-1 min-w-0 bg-[#0f1115] border border-[#262b36] focus:border-[#e87d0d] outline-none rounded px-2 py-1 text-[11px] font-mono text-slate-200"
                />
                <button
                  onClick={() => void runModelImport()}
                  disabled={Boolean(busyLabel)}
                  className="px-2.5 py-1 bg-[#232834] hover:bg-[#2d3342] border border-[#343b4d] rounded text-[11px] font-medium text-slate-100 flex items-center gap-1 cursor-pointer shrink-0"
                >
                  <FolderInput className="w-3 h-3" /> Load
                </button>
              </div>
            </div>
          </div>
        </aside>

        {/* Center Interactive Canvas Area */}
        <main className="flex-1 flex flex-col min-w-0 min-h-0 bg-[#0f1115] relative">
          {activeTab === 'viewport' && (
            <>
              {/* Subtle top-left viewport camera/wireframe/grid/AI-vision bar */}
              <div className="absolute top-3 left-3 z-20 flex flex-wrap items-center gap-1.5 bg-[#161920]/95 border border-[#262b36] rounded-md px-2 py-1 text-[11px]">
                {(['iso', 'front', 'side', 'top'] as const).map((camView) => (
                  <button
                    key={camView}
                    onClick={() => {
                      if (visionOverlayUrl) {
                        setVisionPass('beauty');
                        setVisionOverlayUrl(null);
                        setVisionLegend([]);
                      }
                      viewportRef.current?.setCameraPreset(camView);
                    }}
                    className="px-2 py-0.5 text-slate-300 hover:text-white hover:bg-[#262b36] rounded capitalize cursor-pointer"
                  >
                    {camView}
                  </button>
                ))}
                <span className="text-slate-600">|</span>
                <button
                  onClick={() => setWireframe((w) => !w)}
                  className={`px-2 py-0.5 rounded flex items-center gap-1 cursor-pointer ${
                    wireframe ? 'bg-[#e87d0d] text-white' : 'text-slate-300 hover:bg-[#262b36]'
                  }`}
                >
                  <Grid className="w-3 h-3" /> Wireframe
                </button>
                <button
                  onClick={() => setShowGrid((g) => !g)}
                  className={`px-2 py-0.5 rounded cursor-pointer ${
                    showGrid ? 'bg-[#262b36] text-slate-100' : 'text-slate-500 hover:bg-[#262b36] hover:text-slate-200'
                  }`}
                  title="Toggle viewport & native render floor grid (--no-grid)"
                >
                  Grid
                </button>
                <span className="text-slate-600">|</span>
                <span className="flex items-center gap-1 text-slate-400 pl-0.5" title={liveSyncConnected ? 'Live SSE sync active' : 'Live sync offline'}>
                  <Eye className="w-3 h-3 text-cyan-400" />
                  <select
                    aria-label="AI Vision Overlay Pass"
                    value={visionPass}
                    disabled={visionBusy}
                    onChange={(e) => void runVisionPass(e.target.value as VisionPassMode)}
                    className="bg-[#0f1115] border border-[#262b36] focus:border-cyan-400 outline-none rounded px-1.5 py-0.5 text-[11px] text-slate-100 cursor-pointer"
                  >
                    <option value="beauty">Live WebGL</option>
                    <option value="annotated">AI Annotated</option>
                    <option value="object_id">Object ID</option>
                    <option value="depth">Depth Map</option>
                    <option value="normal">World Normal</option>
                    <option value="wireframe">Tech Wireframe</option>
                  </select>
                </span>
                {activeGlbUrl && (
                  <>
                    <span className="text-slate-600">|</span>
                    <button
                      onClick={() => { setActiveGlbUrl(null); setActiveSceneFile(null); }}
                      className="px-2 py-0.5 rounded text-orange-300 hover:bg-[#262b36] flex items-center gap-1 cursor-pointer"
                    >
                      <RotateCcw className="w-3 h-3" /> Edit Meshes
                    </button>
                  </>
                )}
              </div>

              <div className="flex-1 min-h-0 relative">
                <StudioViewport
                  ref={viewportRef}
                  objects={objects}
                  selectedId={selectedId}
                  onSelectObject={setSelectedId}
                  mode={interactionMode}
                  wireframe={wireframe}
                  showGrid={showGrid}
                  brush={brush}
                  brushRadius={brushRadius}
                  brushStrength={brushStrength}
                  fog={fog}
                  cameraConfig={cameraConfig}
                  activeGlbUrl={activeGlbUrl}
                  timelineSec={timelineSec}
                  onSculptHistoryChange={(u, r, v) => {
                    setCanUndo(u);
                    setCanRedo(r);
                    setSculptVertCount(v);
                  }}
                />
                {visionOverlayUrl && visionPass !== 'beauty' && (
                  <div className="absolute inset-0 z-10 bg-[#0b0d12] flex flex-col items-center justify-center">
                    <img
                      src={visionOverlayUrl}
                      alt={`AI Vision ${visionPass} pass`}
                      className="w-full h-full object-contain"
                    />
                    <div className="absolute top-3 right-3 flex items-center gap-2 bg-[#161920]/95 border border-[#262b36] rounded px-2.5 py-1 text-[11px]">
                      <span className="font-mono uppercase text-cyan-300">{visionPass.replace('_', ' ')}</span>
                      <button
                        onClick={() => void runVisionPass(visionPass)}
                        disabled={visionBusy}
                        className="text-slate-300 hover:text-white cursor-pointer"
                      >
                        Refresh
                      </button>
                      <button
                        onClick={() => void runVisionPass('beauty')}
                        className="text-slate-400 hover:text-white cursor-pointer"
                        aria-label="Close vision overlay"
                      >
                        <X className="w-3.5 h-3.5" />
                      </button>
                    </div>
                    {visionPass === 'object_id' && visionLegend.length > 0 && (
                      <div className="absolute bottom-3 left-3 max-w-md flex flex-wrap gap-1.5 bg-[#161920]/95 border border-[#262b36] rounded px-2.5 py-2 text-[11px]">
                        {visionLegend.map((item) => (
                          <span key={item.hex} className="inline-flex items-center gap-1.5 px-1.5 py-0.5 bg-[#0f1115] border border-[#262b36] rounded font-mono text-slate-200">
                            <span className="w-2.5 h-2.5 rounded-sm shrink-0" style={{ backgroundColor: item.hex }} />
                            <span>{item.name}</span>
                          </span>
                        ))}
                      </div>
                    )}
                  </div>
                )}
              </div>

              {/* Collapsible Bottom Physics, Timeline & Export Dock */}
              <div className="bg-[#161920] border-t border-[#262b36] shrink-0">
                <div className="px-4 py-1.5 flex items-center justify-between border-b border-[#222733]">
                  <div className="flex items-center gap-3">
                    <button
                      onClick={() => setIsPlaying((p) => !p)}
                      className="p-1.5 bg-[#232834] hover:bg-[#2d3342] text-white rounded cursor-pointer"
                      aria-label={isPlaying ? 'Pause Timeline' : 'Play Timeline'}
                    >
                      {isPlaying ? <Pause className="w-3.5 h-3.5" /> : <Play className="w-3.5 h-3.5" />}
                    </button>
                    <span className="text-xs font-mono tabular-nums text-slate-300">
                      {timelineSec.toFixed(2)}s / {durationSec.toFixed(2)}s · f{currentFrame}/{totalFrames}
                    </span>
                    <button
                      onClick={() => void runPhysicsBake()}
                      disabled={Boolean(busyLabel)}
                      className="flex items-center gap-1.5 px-3 py-1 bg-[#e87d0d] hover:bg-[#d16c06] disabled:opacity-50 text-white text-[11px] font-semibold rounded cursor-pointer whitespace-nowrap"
                    >
                      <Flame className="w-3 h-3" /> Bake Physics & VFX
                    </button>
                  </div>

                  <div className="flex-1 mx-5 relative flex items-center">
                    <input
                      type="range"
                      min={1}
                      max={totalFrames}
                      value={currentFrame}
                      onChange={(e) => { setIsPlaying(false); setCurrentFrame(Number.parseInt(e.target.value, 10)); }}
                      className="w-full accent-[#e87d0d] cursor-pointer"
                    />
                  </div>

                  <button
                    onClick={() => setDockCollapsed((c) => !c)}
                    className="flex items-center gap-1 text-[11px] text-slate-400 hover:text-white cursor-pointer whitespace-nowrap"
                  >
                    {dockCollapsed ? <ChevronUp className="w-3.5 h-3.5" /> : <ChevronDown className="w-3.5 h-3.5" />}
                    <span>{dockCollapsed ? 'Show Actions' : 'Hide Actions'}</span>
                  </button>
                </div>

                {!dockCollapsed && (
                  <div className="px-4 py-2.5 space-y-2">
                    <div className="flex flex-wrap items-center justify-between gap-2">
                      <div className="flex flex-wrap items-center gap-2">
                        <div className="flex items-center bg-[#0f1115] border border-[#262b36] rounded p-0.5 text-[11px]">
                          {(['hybrid', 'raster', 'pathtrace'] as RenderEngineMode[]).map((eng) => (
                            <button
                              key={eng}
                              onClick={() => setRenderEngine(eng)}
                              className={`px-2 py-1 rounded capitalize cursor-pointer transition-colors ${
                                renderEngine === eng
                                  ? 'bg-[#e87d0d] text-white font-medium'
                                  : 'text-slate-400 hover:text-slate-200'
                              }`}
                            >
                              {eng}
                            </button>
                          ))}
                        </div>

                        <button
                          onClick={() => setUpscale2x((u) => !u)}
                          className={`px-2.5 py-1 rounded border text-[11px] font-medium cursor-pointer whitespace-nowrap ${
                            upscale2x
                              ? 'bg-[#e87d0d]/20 border-[#e87d0d] text-orange-300'
                              : 'bg-[#0f1115] border-[#262b36] text-slate-400 hover:text-slate-200'
                          }`}
                        >
                          2x Upscale
                        </button>
                        <button
                          onClick={() => setMoviePreset((m) => !m)}
                          className={`px-2.5 py-1 rounded border text-[11px] font-medium cursor-pointer whitespace-nowrap ${
                            moviePreset
                              ? 'bg-[#e87d0d]/20 border-[#e87d0d] text-orange-300'
                              : 'bg-[#0f1115] border-[#262b36] text-slate-400 hover:text-slate-200'
                          }`}
                        >
                          1080p60 Movie
                        </button>
                        <button
                          onClick={() => setCinemaBars((b) => !b)}
                          className={`px-2.5 py-1 rounded border text-[11px] font-medium cursor-pointer whitespace-nowrap ${
                            cinemaBars
                              ? 'bg-[#e87d0d]/20 border-[#e87d0d] text-orange-300'
                              : 'bg-[#0f1115] border-[#262b36] text-slate-400 hover:text-slate-200'
                          }`}
                        >
                          2.39:1
                        </button>

                        <button
                          onClick={() => void runPreviewGrid()}
                          disabled={Boolean(busyLabel)}
                          className="px-3 py-1.5 bg-[#0f1115] hover:bg-[#1d222c] border border-[#262b36] rounded text-xs font-medium text-slate-200 cursor-pointer whitespace-nowrap"
                        >
                          2x2 Preview PNG
                        </button>
                        <button
                          onClick={() => void runCinemaVideo()}
                          disabled={Boolean(busyLabel)}
                          className="px-3 py-1.5 bg-[#0f1115] hover:bg-[#1d222c] border border-[#262b36] rounded text-xs font-medium text-slate-200 flex items-center gap-1.5 cursor-pointer whitespace-nowrap"
                        >
                          <Film className="w-3.5 h-3.5 text-[#e87d0d]" /> Render Cinema MP4
                        </button>
                      </div>

                      <div className="flex items-center gap-1.5">
                        <span className="text-[11px] text-slate-400 mr-1">Export Verified:</span>
                        {(['glb', 'stl', 'obj', 'kineta'] as const).map((fmt) => (
                          <button
                            key={fmt}
                            onClick={() => void runExportFormat(fmt)}
                            disabled={Boolean(busyLabel)}
                            className="px-2.5 py-1 bg-[#232834] hover:bg-[#2e3545] border border-[#343b4d] rounded text-[11px] font-mono uppercase text-slate-200 flex items-center gap-1 cursor-pointer"
                          >
                            <Download className="w-3 h-3" /> {fmt}
                          </button>
                        ))}
                      </div>
                    </div>

                    {physicsImpacts.length > 0 && (
                      <div className="flex items-center gap-2 overflow-x-auto pt-1 border-t border-[#222733] text-[11px]">
                        <span className="text-slate-400 shrink-0">Impacts:</span>
                        {physicsImpacts.slice(0, 8).map((ev, i) => (
                          <button
                            key={`${ev.frame}_${i}`}
                            onClick={() => { setIsPlaying(false); setCurrentFrame(Math.max(1, Math.min(totalFrames, ev.frame))); }}
                            className="px-2 py-0.5 bg-[#0f1115] hover:border-[#e87d0d] border border-[#262b36] rounded font-mono tabular-nums text-slate-300 whitespace-nowrap shrink-0 cursor-pointer"
                          >
                            f{ev.frame} · {ev.body_a} → {ev.body_b} ({ev.impact_speed.toFixed(1)} u/s{ev.shatter ? ' · Shatter' : ''})
                          </button>
                        ))}
                      </div>
                    )}
                  </div>
                )}
              </div>
            </>
          )}

          {activeTab === 'thumbnails' && (
            <div className="flex-1 overflow-y-auto p-8">
              <div className="max-w-4xl mx-auto space-y-6">
                <div className="flex items-center justify-between border-b border-[#262b36] pb-4">
                  <div>
                    <h2 className="text-lg font-semibold text-white">2D + 3D Studio Thumbnail Renderer</h2>
                    <p className="text-xs text-slate-400 mt-0.5">
                      Renders real CPU path-traced hero geometry composited with studio lighting and crisp bitmap typography.
                    </p>
                  </div>
                  <button
                    onClick={() => void runThumbnailRender()}
                    disabled={Boolean(busyLabel)}
                    className="px-4 py-2 bg-[#e87d0d] hover:bg-[#d16c06] disabled:opacity-50 text-white text-xs font-semibold rounded-md flex items-center gap-2 cursor-pointer whitespace-nowrap"
                  >
                    <ImageIcon className="w-4 h-4" /> Generate Real PNG
                  </button>
                </div>

                <div className="grid grid-cols-1 md:grid-cols-2 gap-4 bg-[#161920] border border-[#262b36] p-5 rounded-lg text-xs">
                  <div className="space-y-1.5">
                    <label className="text-slate-400">Aspect Preset</label>
                    <div className="grid grid-cols-4 gap-1.5">
                      {(['youtube', 'shorts', 'square', 'hd'] as const).map((p) => (
                        <button
                          key={p}
                          onClick={() => setThumbPreset(p)}
                          className={`py-1.5 rounded border uppercase font-medium cursor-pointer ${
                            thumbPreset === p ? 'bg-[#e87d0d] border-[#e87d0d] text-white' : 'bg-[#0f1115] border-[#262b36] text-slate-300'
                          }`}
                        >
                          {p}
                        </button>
                      ))}
                    </div>
                  </div>
                  <div className="space-y-1.5">
                    <label className="text-slate-400">Path Trace Samples ({thumbSamples} SPP)</label>
                    <input
                      type="range"
                      min="2"
                      max="16"
                      value={thumbSamples}
                      onChange={(e) => setThumbSamples(Number.parseInt(e.target.value, 10))}
                      className="w-full accent-[#e87d0d]"
                    />
                  </div>
                  <div className="space-y-1.5">
                    <label className="text-slate-400">Headline Text</label>
                    <input
                      type="text"
                      value={thumbTitle}
                      onChange={(e) => setThumbTitle(e.target.value)}
                      className="w-full bg-[#0f1115] border border-[#262b36] rounded px-3 py-1.5 text-slate-100"
                    />
                  </div>
                  <div className="space-y-1.5">
                    <label className="text-slate-400">Subtitle Text</label>
                    <input
                      type="text"
                      value={thumbSubtitle}
                      onChange={(e) => setThumbSubtitle(e.target.value)}
                      className="w-full bg-[#0f1115] border border-[#262b36] rounded px-3 py-1.5 text-slate-100"
                    />
                  </div>
                  <div className="space-y-1.5">
                    <label className="text-slate-400">Corner Tag</label>
                    <input
                      type="text"
                      value={thumbBadge}
                      onChange={(e) => setThumbBadge(e.target.value)}
                      className="w-full bg-[#0f1115] border border-[#262b36] rounded px-3 py-1.5 text-slate-100"
                    />
                  </div>
                </div>

                {thumbResultUrl ? (
                  <div className="bg-[#161920] border border-[#262b36] rounded-lg p-4 space-y-3">
                    <img
                      src={thumbResultUrl}
                      alt="Rendered 2D and 3D Thumbnail"
                      referrerPolicy="no-referrer"
                      className="w-full max-h-[440px] object-contain rounded bg-[#0f1115]"
                    />
                    <div className="flex justify-end">
                      <a
                        href={thumbResultUrl}
                        download={`thumbnail_${thumbPreset}.png`}
                        className="px-3 py-1.5 bg-[#232834] hover:bg-[#2e3545] border border-[#343b4d] rounded text-xs font-medium text-white flex items-center gap-1.5"
                      >
                        <Download className="w-3.5 h-3.5" /> Download PNG
                      </a>
                    </div>
                  </div>
                ) : (
                  <div className="bg-[#161920] border border-[#262b36] rounded-lg p-12 text-center text-xs text-slate-400">
                    Click Generate Real PNG to path-trace the active mesh ({selectedObj?.name || 'Pipe DSL'}) into a ready-to-publish thumbnail.
                  </div>
                )}
              </div>
            </div>
          )}

          {activeTab === 'playtest' && (
            <div className="flex-1 flex flex-col min-h-0">
              <div className="px-5 py-2 bg-[#161920] border-b border-[#262b36] flex items-center justify-between text-xs">
                <span className="flex items-center gap-2 font-medium text-slate-200">
                  <Gamepad2 className="w-4 h-4 text-[#e87d0d]" /> Live Grounded Level Walkthrough
                </span>
                <span className="text-slate-400">Interactive Three.js collision camera over current studio geometry</span>
              </div>
              <div className="flex-1 min-h-0">
                <PlaytestViewport objects={objects} />
              </div>
            </div>
          )}

          {activeTab === 'code' && (
            <div className="flex-1 flex flex-col p-6 space-y-4 overflow-hidden">
              <div className="flex items-center justify-between">
                <div className="flex items-center gap-2 text-sm font-semibold text-white">
                  <Code2 className="w-4 h-4 text-[#e87d0d]" /> `.axmscene` Scene Graph JSON
                </div>
                <button
                  onClick={() => void renderCustomSceneCode()}
                  disabled={Boolean(busyLabel)}
                  className="px-4 py-1.5 bg-[#e87d0d] hover:bg-[#d16c06] disabled:opacity-50 text-white text-xs font-semibold rounded cursor-pointer"
                >
                  Path-Trace Custom JSON
                </button>
              </div>
              <textarea
                value={sceneCodeText}
                onChange={(e) => setSceneCodeText(e.target.value)}
                spellCheck={false}
                className="flex-1 w-full bg-[#161920] border border-[#262b36] focus:border-[#e87d0d] outline-none rounded-lg p-4 text-xs font-mono text-slate-200 resize-none"
              />
            </div>
          )}
        </main>

        {/* Right Material, SSS, Camera DoF, Fog & Topology Inspector */}
        <aside className="w-80 bg-[#161920] border-l border-[#262b36] flex flex-col shrink-0 overflow-y-auto divide-y divide-[#262b36]">
          {/* Selected Object Transform */}
          <div className="p-4 space-y-3">
            <div className="flex items-center justify-between">
              <span className="text-xs font-semibold text-slate-300 flex items-center gap-1.5">
                <Box className="w-3.5 h-3.5 text-[#e87d0d]" /> {selectedObj ? selectedObj.name : 'No Mesh Selected'}
              </span>
            </div>

            {selectedObj ? (
              <div className="space-y-2.5 text-[11px]">
                <div>
                  <span className="text-slate-400 block mb-1">Position (X / Y / Z)</span>
                  <div className="grid grid-cols-3 gap-1.5">
                    {[0, 1, 2].map((ax) => (
                      <input
                        key={`p_${ax}`}
                        type="number"
                        step="0.2"
                        value={selectedObj.position[ax]}
                        onChange={(e) => {
                          const next = [...selectedObj.position] as [number, number, number];
                          next[ax] = Number.parseFloat(e.target.value) || 0;
                          updateSelected({ position: next });
                        }}
                        className="bg-[#0f1115] border border-[#262b36] rounded px-2 py-1 font-mono tabular-nums text-slate-200"
                      />
                    ))}
                  </div>
                </div>

                <div>
                  <span className="text-slate-400 block mb-1">Rotation Deg (X / Y / Z)</span>
                  <div className="grid grid-cols-3 gap-1.5">
                    {[0, 1, 2].map((ax) => (
                      <input
                        key={`r_${ax}`}
                        type="number"
                        step="5"
                        value={selectedObj.rotation[ax]}
                        onChange={(e) => {
                          const next = [...selectedObj.rotation] as [number, number, number];
                          next[ax] = Number.parseFloat(e.target.value) || 0;
                          updateSelected({ rotation: next });
                        }}
                        className="bg-[#0f1115] border border-[#262b36] rounded px-2 py-1 font-mono tabular-nums text-slate-200"
                      />
                    ))}
                  </div>
                </div>
              </div>
            ) : (
              <p className="text-xs text-slate-500">Select an object in the Outliner or Viewport to edit transforms.</p>
            )}
          </div>

          {/* PBR & Subsurface Scattering (SSS) Material Inspector */}
          {selectedObj && (
            <div className="p-4 space-y-2.5 text-[11px]">
              <div className="text-xs font-semibold text-slate-300 flex items-center gap-1.5">
                <Sparkles className="w-3.5 h-3.5 text-[#e87d0d]" /> PBR & Subsurface (SSS)
              </div>

              <div className="flex items-center justify-between">
                <span className="text-slate-400">Albedo Color</span>
                <input
                  type="color"
                  value={selectedObj.color}
                  onChange={(e) => updateSelected({ color: e.target.value })}
                  className="w-10 h-6 bg-transparent border border-[#262b36] rounded cursor-pointer"
                />
              </div>

              {[
                ['Metallic', 'metallic', 0, 1, 0.02],
                ['Roughness', 'roughness', 0.02, 1, 0.02],
                ['Clearcoat', 'clearcoat', 0, 1, 0.02],
                ['Coat Roughness', 'clearcoatRoughness', 0.02, 1, 0.02],
                ['Sheen (Fabric)', 'sheen', 0, 1, 0.02],
                ['Anisotropy', 'anisotropy', 0, 1, 0.02],
                ['Transmission (Glass)', 'transmission', 0, 1, 0.02],
                ['IOR', 'ior', 1.0, 2.4, 0.02],
                ['Subsurface (SSS)', 'subsurface', 0, 1, 0.02],
                ['Emission Strength', 'emissionStrength', 0, 10, 0.25],
              ].map(([label, key, min, max, step]) => {
                const k = key as keyof StudioObject;
                const val = Number(selectedObj[k] ?? (k === 'clearcoatRoughness' ? 0.08 : 0));
                return (
                  <div key={String(k)} className="space-y-0.5">
                    <div className="flex justify-between text-slate-400">
                      <span>{label}</span>
                      <span className="font-mono tabular-nums text-slate-200">{val.toFixed(2)}</span>
                    </div>
                    <input
                      type="range"
                      min={min}
                      max={max}
                      step={step}
                      value={val}
                      onChange={(e) => updateSelected({ [k]: Number.parseFloat(e.target.value) } as Partial<StudioObject>)}
                      className="w-full accent-[#e87d0d] cursor-pointer"
                    />
                  </div>
                );
              })}

              <div className="flex items-center justify-between pt-1">
                <span className="text-slate-400">SSS Scatter Color</span>
                <input
                  type="color"
                  value={selectedObj.subsurfaceColor}
                  onChange={(e) => updateSelected({ subsurfaceColor: e.target.value })}
                  className="w-10 h-6 bg-transparent border border-[#262b36] rounded cursor-pointer"
                />
              </div>

              <label className="flex items-center justify-between pt-1 text-slate-400 cursor-pointer">
                <span>Floor Shadow Catcher</span>
                <input
                  type="checkbox"
                  checked={shadowCatcher}
                  onChange={(e) => setShadowCatcher(e.target.checked)}
                  className="accent-[#e87d0d]"
                />
              </label>

              <ShaderGraphPanel
                config={
                  selectedObj.shaderGraph || {
                    enabled: false,
                    generator: 'voronoi',
                    scale: 2.0,
                    colorA: selectedObj.color,
                    colorB: '#1e3a8a',
                    roughnessFromFac: true,
                  }
                }
                onChange={(shaderGraph: ShaderGraphConfig) => updateSelected({ shaderGraph })}
              />

              <ModifierStackPanel
                object={selectedObj}
                busy={Boolean(busyLabel)}
                onUpdateModifiers={(modifiers, compiledDsl) =>
                  updateSelected({
                    baseDsl: selectedObj.baseDsl || selectedObj.dsl.split('|>')[0].trim(),
                    modifiers,
                    dsl: compiledDsl,
                  })
                }
                onPreviewDsl={(dsl) => {
                  setPipeDsl(dsl);
                  void (async () => {
                    const data = await callMcp(
                      'axm_export_model',
                      { dsl, format: 'glb', output: 'modified_preview.glb' },
                      'Building Modified Mesh in Native Engine...',
                    );
                    if (data?.download_url) {
                      setActiveGlbUrl(`${data.download_url}?t=${Date.now()}`);
                      if (data.topology) setTopology(data.topology);
                      setStatusNotice({ kind: 'ok', text: `Modifier stack built (${data.topology?.tri_count || 0} tris, watertight: ${data.topology?.is_watertight}).` });
                    }
                  })();
                }}
              />
            </div>
          )}

          {/* Cinema Lens (DoF / Motion Blur) & Volumetric Fog */}
          <div className="p-4 space-y-2.5 text-[11px]">
            <div className="text-xs font-semibold text-slate-300">Cinema Lens & Volumetric Fog</div>

            <div className="space-y-0.5">
              <div className="flex justify-between text-slate-400">
                <span>Aperture (DoF Blur)</span>
                <span className="font-mono tabular-nums text-slate-200">{cameraConfig.aperture.toFixed(2)}</span>
              </div>
              <input
                type="range"
                min="0"
                max="1.8"
                step="0.05"
                value={cameraConfig.aperture}
                onChange={(e) => setCameraConfig((c) => ({ ...c, aperture: Number.parseFloat(e.target.value) }))}
                className="w-full accent-[#e87d0d]"
              />
            </div>

            <div className="space-y-0.5">
              <div className="flex justify-between text-slate-400">
                <span>Focus Distance</span>
                <span className="font-mono tabular-nums text-slate-200">{cameraConfig.focusDistance.toFixed(1)}</span>
              </div>
              <input
                type="range"
                min="3"
                max="150"
                step="0.5"
                value={cameraConfig.focusDistance}
                onChange={(e) => setCameraConfig((c) => ({ ...c, focusDistance: Number.parseFloat(e.target.value) }))}
                className="w-full accent-[#e87d0d]"
              />
            </div>

            <div className="space-y-0.5">
              <div className="flex justify-between text-slate-400">
                <span>Shutter Motion Blur (s)</span>
                <span className="font-mono tabular-nums text-slate-200">{cameraConfig.shutter.toFixed(3)}s</span>
              </div>
              <input
                type="range"
                min="0"
                max="0.05"
                step="0.002"
                value={cameraConfig.shutter}
                onChange={(e) => setCameraConfig((c) => ({ ...c, shutter: Number.parseFloat(e.target.value) }))}
                className="w-full accent-[#e87d0d]"
              />
            </div>

            <div className="flex items-center justify-between pt-1.5 border-t border-[#222733]">
              <label className="text-slate-300 flex items-center gap-2 cursor-pointer">
                <input
                  type="checkbox"
                  checked={fog.enabled}
                  onChange={(e) => setFog((f) => ({ ...f, enabled: e.target.checked }))}
                  className="accent-[#e87d0d]"
                />
                <span>Volumetric God-Ray Fog</span>
              </label>
              <input
                type="color"
                value={fog.color}
                onChange={(e) => setFog((f) => ({ ...f, color: e.target.value }))}
                className="w-8 h-5 bg-transparent border border-[#262b36] rounded cursor-pointer"
              />
            </div>

            {fog.enabled && (
              <>
                <div className="space-y-0.5">
                  <div className="flex justify-between text-slate-400">
                    <span>Fog Density</span>
                    <span className="font-mono tabular-nums text-slate-200">{fog.density.toFixed(4)}</span>
                  </div>
                  <input
                    type="range"
                    min="0.0005"
                    max="0.02"
                    step="0.0005"
                    value={fog.density}
                    onChange={(e) => setFog((f) => ({ ...f, density: Number.parseFloat(e.target.value) }))}
                    className="w-full accent-[#e87d0d]"
                  />
                </div>
                <div className="space-y-0.5">
                  <div className="flex justify-between text-slate-400">
                    <span>Phase Anisotropy (g)</span>
                    <span className="font-mono tabular-nums text-slate-200">{fog.anisotropy.toFixed(2)}</span>
                  </div>
                  <input
                    type="range"
                    min="0"
                    max="0.9"
                    step="0.02"
                    value={fog.anisotropy}
                    onChange={(e) => setFog((f) => ({ ...f, anisotropy: Number.parseFloat(e.target.value) }))}
                    className="w-full accent-[#e87d0d]"
                  />
                </div>
              </>
            )}
          </div>

          {/* Real Half-Edge Topology Audit */}
          <div className="p-4 space-y-2.5 text-[11px]">
            <div className="flex items-center justify-between">
              <span className="text-xs font-semibold text-slate-300 flex items-center gap-1.5">
                <ShieldCheck className="w-3.5 h-3.5 text-emerald-400" /> Topology Validator
              </span>
              <button
                onClick={() => void runTopologyAudit()}
                disabled={Boolean(busyLabel)}
                className="px-2.5 py-1 bg-[#232834] hover:bg-[#2e3545] border border-[#343b4d] rounded text-[11px] text-slate-200 cursor-pointer"
              >
                Audit Native
              </button>
            </div>

            {topology ? (
              <div className="grid grid-cols-2 gap-y-1.5 gap-x-3 font-mono tabular-nums text-slate-300">
                <span className="text-slate-400">Vertices</span><span>{topology.vert_count}</span>
                <span className="text-slate-400">Triangles</span><span>{topology.tri_count}</span>
                <span className="text-slate-400">Open Edges</span><span>{topology.open_edges}</span>
                <span className="text-slate-400">Euler χ</span><span>{topology.euler_characteristic}</span>
                <span className="text-slate-400">Watertight</span>
                <span className={topology.is_watertight ? 'text-emerald-400 font-semibold' : 'text-amber-400 font-semibold'}>
                  {topology.is_watertight ? 'Watertight' : 'Open Mesh'}
                </span>
              </div>
            ) : (
              <p className="text-slate-500">Run Audit Native to verify manifold winding, open edges, and Euler characteristic.</p>
            )}
          </div>
        </aside>
      </div>

      {/* Native Output Viewer Modal */}
      {renderModal && (
        <div className="fixed inset-0 z-50 bg-black/75 flex items-center justify-center p-6">
          <div className="bg-[#161920] border border-[#262b36] rounded-xl max-w-4xl w-full overflow-hidden shadow-2xl">
            <div className="px-5 py-3 border-b border-[#262b36] flex items-center justify-between">
              <h3 className="text-sm font-semibold text-white">{renderModal.title}</h3>
              <button
                onClick={() => setRenderModal(null)}
                className="text-slate-400 hover:text-white cursor-pointer"
                aria-label="Close modal"
              >
                <X className="w-4 h-4" />
              </button>
            </div>

            <div className="p-5 space-y-4">
              {renderModal.kind === 'image' && (
                <img
                  src={renderModal.url}
                  alt={renderModal.title}
                  referrerPolicy="no-referrer"
                  className="w-full max-h-[60vh] object-contain rounded bg-[#0f1115]"
                />
              )}
              {renderModal.kind === 'video' && (
                <video
                  src={renderModal.url}
                  controls
                  autoPlay
                  loop
                  className="w-full max-h-[60vh] rounded bg-[#0f1115]"
                />
              )}
              {renderModal.kind === 'export' && (
                <div className="py-8 text-center space-y-2 bg-[#0f1115] rounded-lg border border-[#262b36]">
                  <p className="text-sm font-medium text-white">Verified binary file compiled by ./axm-blender-cli</p>
                  <p className="text-xs font-mono text-slate-400">{renderModal.url}</p>
                </div>
              )}

              <div className="flex flex-wrap items-center justify-between gap-4 pt-2 border-t border-[#262b36]">
                <div className="flex flex-wrap items-center gap-6 text-xs">
                  {renderModal.stats.map((s) => (
                    <div key={s.label} className="space-y-0.5">
                      <div className="text-slate-400 text-[11px]">{s.label}</div>
                      <div className="font-mono tabular-nums font-medium text-slate-100">{s.value}</div>
                    </div>
                  ))}
                </div>

                <a
                  href={renderModal.url}
                  download
                  className="px-4 py-2 bg-[#e87d0d] hover:bg-[#d16c06] text-white text-xs font-semibold rounded-md flex items-center gap-1.5"
                >
                  <Download className="w-3.5 h-3.5" /> Download File
                </a>
              </div>
            </div>
          </div>
        </div>
      )}
    </div>
  );
}
