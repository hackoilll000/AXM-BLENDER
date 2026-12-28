/**
 * AXM-BLENDER v9.0.0 Agentic Vision + Live Studio MCP Server (`mcp/axm_mcp.ts`)
 * Persistent live scene session, undo/redo history stack, SSE live sync (`/api/live/events` + `/api/live/sync`),
 * full `/api/scenes` endpoints, strict path/extension sanitization, and AI vision perception tools
 * backed by the real compiled native binary (`./axm-blender-cli`) via execFile (shell: false).
 */

import express from 'express';
import { execFile } from 'child_process';
import fs from 'fs';
import path from 'path';
import { promisify } from 'util';

const execFileAsync = promisify(execFile);

const ALLOWED_PRIMITIVES = new Set(['box', 'cube', 'cylinder', 'sphere', 'cone', 'torus']);
const ALLOWED_FORMATS = new Set(['glb', 'stl', 'obj', 'kineta']);
const ALLOWED_PRESETS = new Set(['youtube', 'shorts', 'square', 'hd', 'movie']);
const ALLOWED_ENGINES = new Set(['hybrid', 'raster', 'pathtrace']);
const ALLOWED_SKIES = new Set(['studio', 'sun', 'night']);
const ALLOWED_PASSES = new Set(['beauty', 'annotated', 'object_id', 'depth', 'normal', 'wireframe']);
const ALLOWED_OUTPUT_EXTS = new Set(['.png', '.glb', '.stl', '.obj', '.mtl', '.json', '.mp4']);
const ALLOWED_IMPORT_EXTS = new Set(['.obj', '.stl', '.glb']);
const ALLOWED_TEXTURE_EXTS = new Set(['.png', '.jpg', '.jpeg', '.bmp', '.tga', '.hdr']);
const ALLOWED_AUDIO_EXTS = new Set(['.wav', '.mp3', '.aac']);
const ALLOWED_SCRIPT_EXTS = new Set(['.axm']);
const ALLOWED_SCENE_EXTS = new Set(['.axmscene', '.json']);

const WORKSPACE_ROOT = process.cwd();
const ROOT_BINARY_PATH = path.resolve(WORKSPACE_ROOT, 'axm-blender-cli');
const BUILD_BINARY_PATH = path.resolve(WORKSPACE_ROOT, 'build', 'axm-blender-cli');
const OUTPUTS_DIR = path.resolve(WORKSPACE_ROOT, 'outputs');
const SCENES_DIR = path.resolve(WORKSPACE_ROOT, 'scenes');
const ASSETS_DIR = path.resolve(WORKSPACE_ROOT, 'assets');
const AXM_BINDINGS_DIR = path.resolve(WORKSPACE_ROOT, 'axm-bindings');
const AXM_LEGACY_DIR = path.resolve(WORKSPACE_ROOT, 'axm-blender');

function resolveBinaryPath(): string {
  if (fs.existsSync(ROOT_BINARY_PATH)) return ROOT_BINARY_PATH;
  if (fs.existsSync(BUILD_BINARY_PATH)) return BUILD_BINARY_PATH;
  return ROOT_BINARY_PATH;
}

function ensureOutputsDir() {
  if (!fs.existsSync(OUTPUTS_DIR)) {
    fs.mkdirSync(OUTPUTS_DIR, { recursive: true });
  }
}

function safeOutputPath(rawName: unknown, fallbackName: string, expectedExt: string): string {
  ensureOutputsDir();
  const extNorm = expectedExt.toLowerCase();
  if (!ALLOWED_OUTPUT_EXTS.has(extNorm)) {
    throw new Error(`Unsupported output extension "${extNorm}"`);
  }
  const baseInput = typeof rawName === 'string' && rawName.trim().length > 0 ? rawName.trim() : fallbackName;
  const baseOnly = path.basename(baseInput).replace(/[^a-zA-Z0-9._-]/g, '_');
  let filename = baseOnly.length > 0 && !baseOnly.startsWith('.') ? baseOnly : fallbackName;
  if (!filename.toLowerCase().endsWith(extNorm)) {
    filename = `${filename.replace(/\.[^.]+$/, '')}${extNorm}`;
  }
  const resolved = path.resolve(OUTPUTS_DIR, filename);
  if (!resolved.startsWith(OUTPUTS_DIR + path.sep)) {
    throw new Error('Invalid output path outside outputs directory');
  }
  return resolved;
}

function safeWorkspaceInputPath(rawPath: unknown, allowedExts: Set<string>, label: string): string {
  if (typeof rawPath !== 'string' || rawPath.trim().length === 0) {
    throw new Error(`Parameter "${label}" must be a non-empty workspace path`);
  }
  const trimmed = rawPath.trim();
  if (trimmed.includes('\0') || trimmed.startsWith('-') || path.isAbsolute(trimmed)) {
    throw new Error(`Invalid ${label} path "${trimmed}"`);
  }
  const resolved = path.resolve(WORKSPACE_ROOT, trimmed);
  const inAllowedDir =
    resolved.startsWith(OUTPUTS_DIR + path.sep) ||
    resolved.startsWith(SCENES_DIR + path.sep) ||
    resolved.startsWith(ASSETS_DIR + path.sep) ||
    resolved.startsWith(AXM_BINDINGS_DIR + path.sep) ||
    resolved.startsWith(AXM_LEGACY_DIR + path.sep);
  if (!inAllowedDir) {
    throw new Error(`Path "${trimmed}" must stay inside outputs/, scenes/, assets/, or axm-bindings/`);
  }
  const ext = path.extname(resolved).toLowerCase();
  if (!allowedExts.has(ext)) {
    throw new Error(`Unsupported ${label} extension "${ext}"`);
  }
  if (!fs.existsSync(resolved) || !fs.statSync(resolved).isFile()) {
    throw new Error(`${label} file not found: ${trimmed}`);
  }
  return path.relative(WORKSPACE_ROOT, resolved).replace(/\\/g, '/');
}

function sanitizeSceneExternalRefs(scene: Record<string, unknown>): Record<string, unknown> {
  const cloned = JSON.parse(JSON.stringify(scene)) as Record<string, unknown>;
  if (typeof cloned.hdri_env_map === 'string' && cloned.hdri_env_map.trim().length > 0) {
    cloned.hdri_env_map = safeWorkspaceInputPath(cloned.hdri_env_map, ALLOWED_TEXTURE_EXTS, 'hdri_env_map');
  }
  if (Array.isArray(cloned.objects)) {
    for (const rawObj of cloned.objects) {
      if (!rawObj || typeof rawObj !== 'object') continue;
      const obj = rawObj as Record<string, unknown>;
      if (typeof obj.import_path === 'string' && obj.import_path.trim().length > 0) {
        obj.import_path = safeWorkspaceInputPath(obj.import_path, ALLOWED_IMPORT_EXTS, 'import_path');
      }
      if (obj.material && typeof obj.material === 'object') {
        const mat = obj.material as Record<string, unknown>;
        for (const mapKey of ['albedo_map', 'normal_map', 'roughness_map']) {
          if (typeof mat[mapKey] === 'string' && (mat[mapKey] as string).trim().length > 0) {
            mat[mapKey] = safeWorkspaceInputPath(mat[mapKey], ALLOWED_TEXTURE_EXTS, mapKey);
          }
        }
      }
      if (typeof obj.dsl === 'string' && obj.dsl.includes('import(')) {
        obj.dsl = obj.dsl.replace(/import\s*\(\s*["']([^"']+)["']\s*\)/g, (_match: string, p1: string) => {
          const valid = safeWorkspaceInputPath(p1, ALLOWED_IMPORT_EXTS, 'DSL import path');
          return `import("${valid}")`;
        });
      }
    }
  }
  return cloned;
}

function clampInt(val: unknown, fallback: number, min: number, max: number): number {
  const n = typeof val === 'number' ? Math.round(val) : Number.parseInt(String(val ?? ''), 10);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(min, Math.min(max, n));
}

function clampFloat(val: unknown, fallback: number, min: number, max: number): number {
  const n = typeof val === 'number' ? val : Number.parseFloat(String(val ?? ''));
  if (!Number.isFinite(n)) return fallback;
  return Math.max(min, Math.min(max, n));
}

function sanitizeText(val: unknown, fallback: string, maxLen: number): string {
  if (typeof val !== 'string') return fallback;
  const cleaned = val.replace(/[\r\n\0]/g, ' ').trim();
  if (cleaned.length === 0) return fallback;
  return cleaned.slice(0, maxLen);
}

function validateDsl(raw: unknown): string {
  if (typeof raw !== 'string') {
    throw new Error('Parameter "dsl" must be a non-empty string');
  }
  const dsl = raw.trim();
  if (dsl.length === 0 || dsl.length > 4000) {
    throw new Error('Parameter "dsl" must be between 1 and 4000 characters');
  }
  if (dsl.startsWith('--') || dsl.includes('\0')) {
    throw new Error('Invalid DSL expression');
  }
  if (dsl.includes('import(')) {
    return dsl.replace(/import\s*\(\s*["']([^"']+)["']\s*\)/g, (_m, p1: string) => {
      const safe = safeWorkspaceInputPath(p1, ALLOWED_IMPORT_EXTS, 'DSL import path');
      return `import("${safe}")`;
    });
  }
  return dsl;
}

function buildSourceArgs(args: Record<string, unknown>): string[] {
  if (typeof args.scene === 'string' && args.scene.trim().length > 0) {
    const safeScene = safeWorkspaceInputPath(args.scene, ALLOWED_SCENE_EXTS, 'scene');
    return ['--scene', safeScene];
  }
  if (typeof args.dsl === 'string' && args.dsl.trim().length > 0) {
    return ['--pipe', validateDsl(args.dsl)];
  }
  const primRaw = typeof args.primitive === 'string' ? args.primitive.trim().toLowerCase() : 'box';
  const prim = ALLOWED_PRIMITIVES.has(primRaw) ? primRaw : 'box';
  const size = clampFloat(args.size, 20.0, 0.1, 1000.0);
  const segs = clampInt(args.segments ?? args.segs, 32, 3, 256);
  return ['--build', prim, '--size', String(size), '--segs', String(segs)];
}

async function runCli(cliArgs: string[], timeoutMs = 180_000): Promise<Record<string, unknown>> {
  const binaryPath = resolveBinaryPath();
  if (!fs.existsSync(binaryPath)) {
    throw new Error('Native binary axm-blender-cli not found in project root or build/');
  }
  const { stdout } = await execFileAsync(binaryPath, cliArgs, {
    cwd: WORKSPACE_ROOT,
    timeout: timeoutMs,
    maxBuffer: 16 * 1024 * 1024,
    shell: false,
  });
  const parsed = JSON.parse(stdout) as Record<string, unknown>;
  if (!parsed) {
    throw new Error('Native engine returned empty payload');
  }
  if (parsed.success !== true && typeof parsed.hit !== 'boolean') {
    throw new Error(typeof parsed?.error === 'string' ? parsed.error : 'Native engine returned failure');
  }
  return parsed.success === true ? parsed : { success: true, ...parsed };
}

// Persistent Live Scene Session State & Undo/Redo
let currentSceneState: Record<string, unknown> = {
  name: 'Live_Agentic_Studio_Scene',
  fps: 30,
  duration: 2.0,
  show_floor: true,
  show_grid: true,
  floor_color: [0.11, 0.12, 0.15],
  sky: 'studio',
  camera: { eye: [7.5, 5.2, 8.5], target: [0, 1.0, 0], up: [0, 1, 0], fov: 42 },
  lights: [
    { name: 'KeySun', type: 'Sun', position: [40, 60, 40], direction: [-0.5, -0.7, -0.5], color: [1.0, 0.94, 0.86], intensity: 3.5 },
  ],
  objects: [
    {
      name: 'Sculpt_Clay_Sphere',
      dsl: 'sphere(1.35, 32, 20)',
      pos: [0, 1.4, 0],
      rot: [0, 0, 0],
      scale: [1, 1, 1],
      material: { albedo: [0.91, 0.49, 0.05], roughness: 0.28, metallic: 0.12, clearcoat: 0.35, subsurface: 0.65 },
    },
    {
      name: 'Alloy_Gyro_Torus',
      dsl: 'torus(1.25, 0.42, 36, 18)',
      pos: [3.2, 1.3, -0.6],
      rot: [22, 18, 0],
      scale: [0.9, 0.9, 0.9],
      material: { albedo: [0.80, 0.84, 0.88], roughness: 0.14, metallic: 0.94, clearcoat: 0.6 },
    },
    {
      name: 'Jade_Crystal_Cone',
      dsl: 'cone(1.25, 0.0, 2.3, 32)',
      pos: [-3.0, 1.15, 0.4],
      rot: [0, 0, 0],
      scale: [1, 1, 1],
      material: { albedo: [0.06, 0.73, 0.51], roughness: 0.18, metallic: 0.0, transmission: 0.35, ior: 1.54, subsurface: 0.78 },
    },
  ],
};

const undoStack: string[] = [];
const redoStack: string[] = [];
let sseClients: express.Response[] = [];

function pushUndoState() {
  undoStack.push(JSON.stringify(currentSceneState));
  if (undoStack.length > 40) undoStack.shift();
  redoStack.length = 0;
}

function broadcastLiveState(actionName: string, source = 'mcp') {
  const payload = {
    type: 'live_scene_sync',
    action: actionName,
    source,
    scene: currentSceneState,
    timestamp: Date.now(),
  };
  const data = `data: ${JSON.stringify(payload)}\n\n`;
  for (const client of sseClients) {
    try {
      client.write(data);
    } catch {
      // ignore disconnected sockets; cleanup runs on req 'close'
    }
  }
}

function getActiveSceneFilePath(): string {
  ensureOutputsDir();
  const safeScene = sanitizeSceneExternalRefs(currentSceneState);
  const filePath = path.resolve(OUTPUTS_DIR, 'live_active_scene.axmscene');
  fs.writeFileSync(filePath, JSON.stringify(safeScene, null, 2), 'utf-8');
  return filePath;
}

function resolveScenePathArg(args: Record<string, unknown>, tempName: string): string {
  const inlineScene =
    args.scene && typeof args.scene === 'object' && !Array.isArray(args.scene)
      ? (args.scene as Record<string, unknown>)
      : args.scene_json && typeof args.scene_json === 'object' && !Array.isArray(args.scene_json)
        ? (args.scene_json as Record<string, unknown>)
        : null;
  if (inlineScene) {
    ensureOutputsDir();
    const sanitized = sanitizeSceneExternalRefs(inlineScene);
    const tmpPath = path.resolve(OUTPUTS_DIR, tempName);
    fs.writeFileSync(tmpPath, JSON.stringify(sanitized, null, 2), 'utf-8');
    return tmpPath;
  }
  const fileCandidate =
    typeof args.scene_file === 'string' && args.scene_file.trim().length > 0
      ? args.scene_file
      : typeof args.scene === 'string' && args.scene.trim().length > 0
        ? args.scene
        : '';
  if (fileCandidate) {
    return safeWorkspaceInputPath(fileCandidate, ALLOWED_SCENE_EXTS, 'scene');
  }
  return getActiveSceneFilePath();
}

export const MCP_TOOLS = [
  { name: 'axm_build_model', description: 'Build a watertight procedural primitive via axm-blender-cli.' },
  { name: 'axm_pipe_model', description: 'Evaluate a Forma-style declarative Pipe DSL expression.' },
  { name: 'axm_check_topology', description: 'Run native half-edge manifold & watertightness audit.' },
  { name: 'axm_import_model', description: 'Import an OBJ, STL, or GLB mesh into the native engine and inspect topology.' },
  { name: 'axm_export_model', description: 'Export a DSL/primitive/scene to GLB, STL, OBJ+MTL, or KINETA JSON.' },
  { name: 'axm_render_preview', description: 'Render a 2x2 studio preview contact sheet PNG.' },
  { name: 'axm_render_scene', description: 'Render a full scene JSON or preset .axmscene file to PNG.' },
  { name: 'axm_render_thumbnail', description: 'Render a 2D+3D hybrid thumbnail PNG.' },
  { name: 'axm_render_video', description: 'Render an animated H.264 MP4 video with optional audio muxing.' },
  { name: 'axm_render_cinema_video', description: 'Render a cinema-grade 1080p60 H.264 MP4 with physics, shatter, and audio.' },
  { name: 'axm_simulate_physics', description: 'Run headless rigid-body, cloth, shatter, particle, and fluid simulation and export events JSON.' },
  { name: 'axm_run_script', description: 'Execute a workspace .axm script safely.' },
  { name: 'axm_session_get_state', description: 'Get live 3D session state graph and spatial inspection report.' },
  { name: 'axm_look', description: 'Render AI vision pass (beauty, annotated, object_id, depth, normal, wireframe) or 2x2 look-at contact sheet.' },
  { name: 'axm_raycast', description: 'Probe a screen (x, y) coordinate and return hit object, material, distance, world point, and normal.' },
  { name: 'axm_upsert_object', description: 'Add or update an object in the live session with geometry DSL, position, rotation, scale, and PBR material.' },
  { name: 'axm_delete_object', description: 'Remove an object by name from the live session.' },
  { name: 'axm_transform_object', description: 'Update position, rotation, or scale of a named object.' },
  { name: 'axm_set_material', description: 'Update PBR Principled BSDF material properties of a named object.' },
  { name: 'axm_set_camera', description: 'Update camera eye, target, fov, or DoF parameters.' },
  { name: 'axm_set_lighting', description: 'Update lights, floor grid toggle, and sky environment (studio, sun, night).' },
  { name: 'axm_undo', description: 'Undo last live session mutation.' },
  { name: 'axm_redo', description: 'Redo previously undone mutation.' },
];

export function registerAxmMcpServer(app: express.Express) {
  app.get('/api/mcp/tools', (_req, res) => {
    res.json({ success: true, version: '9.0.0', engine: 'axm-blender-cli', tools: MCP_TOOLS });
  });

  app.get('/api/scenes', (_req, res) => {
    try {
      if (!fs.existsSync(SCENES_DIR)) return res.json({ success: true, scenes: [] });
      const files = fs
        .readdirSync(SCENES_DIR)
        .filter((f) => f.endsWith('.axmscene') || f.endsWith('.json'))
        .map((f) => `scenes/${f}`);
      return res.json({ success: true, scenes: files });
    } catch (err) {
      return res.status(500).json({ success: false, error: err instanceof Error ? err.message : 'Failed to list scenes' });
    }
  });

  app.get('/api/scenes/:filename', (req, res) => {
    try {
      const base = path.basename(String(req.params.filename || ''));
      const safeRel = safeWorkspaceInputPath(`scenes/${base}`, ALLOWED_SCENE_EXTS, 'scene');
      const fullPath = path.resolve(WORKSPACE_ROOT, safeRel);
      const raw = JSON.parse(fs.readFileSync(fullPath, 'utf-8')) as Record<string, unknown>;
      return res.json({ success: true, path: safeRel, scene: sanitizeSceneExternalRefs(raw) });
    } catch (err) {
      return res.status(400).json({ success: false, error: err instanceof Error ? err.message : 'Invalid scene request' });
    }
  });

  app.get('/api/live/events', (req, res) => {
    res.setHeader('Content-Type', 'text/event-stream');
    res.setHeader('Cache-Control', 'no-cache');
    res.setHeader('Connection', 'keep-alive');
    res.flushHeaders();
    sseClients.push(res);
    res.write(`data: ${JSON.stringify({ type: 'connected', scene: currentSceneState, timestamp: Date.now() })}\n\n`);
    req.on('close', () => {
      sseClients = sseClients.filter((c) => c !== res);
    });
  });

  app.post('/api/live/sync', (req, res) => {
    try {
      const body = req.body && typeof req.body === 'object' ? (req.body as Record<string, unknown>) : {};
      const incoming = body.scene && typeof body.scene === 'object' ? (body.scene as Record<string, unknown>) : null;
      if (!incoming) {
        return res.status(400).json({ success: false, error: 'Missing "scene" object in sync payload' });
      }
      const sanitized = sanitizeSceneExternalRefs(incoming);
      currentSceneState = {
        ...currentSceneState,
        ...sanitized,
      };
      broadcastLiveState('human_sync', 'studio');
      return res.json({ success: true, scene: currentSceneState });
    } catch (err) {
      return res.status(400).json({ success: false, error: err instanceof Error ? err.message : 'Sync failed' });
    }
  });

  app.get('/api/outputs/:filename', (req, res) => {
    try {
      ensureOutputsDir();
      const base = path.basename(String(req.params.filename || ''));
      const resolved = path.resolve(OUTPUTS_DIR, base);
      if (!resolved.startsWith(OUTPUTS_DIR + path.sep) || !fs.existsSync(resolved)) {
        return res.status(404).json({ error: 'File not found' });
      }
      return res.sendFile(resolved);
    } catch {
      return res.status(400).json({ error: 'Invalid file request' });
    }
  });

  app.post('/api/mcp/tool', async (req, res) => {
    try {
      const body = req.body && typeof req.body === 'object' ? (req.body as Record<string, unknown>) : {};
      const tool = typeof body.tool === 'string' ? body.tool.trim() : '';
      const args = body.arguments && typeof body.arguments === 'object' ? (body.arguments as Record<string, unknown>) : {};

      if (tool === 'axm_session_get_state') {
        const sceneFile = getActiveSceneFilePath();
        const spatialReport = await runCli(['--scene', sceneFile, '--inspect-scene']);
        return res.json({
          success: true,
          session_state: currentSceneState,
          spatial_inspection: spatialReport,
        });
      }

      if (tool === 'axm_look') {
        const pass = typeof args.pass === 'string' && ALLOWED_PASSES.has(args.pass.trim().toLowerCase())
          ? args.pass.trim().toLowerCase()
          : 'beauty';
        const w = clampInt(args.width, 960, 160, 1920);
        const h = clampInt(args.height, 540, 120, 1080);
        const outPath = safeOutputPath(args.output, `ai_vision_${pass}.png`, '.png');
        const sceneFile = resolveScenePathArg(args, 'temp_vision_scene.axmscene');
        const cliArgs = [
          '--scene', sceneFile,
          '--engine', 'raster',
          '--render', outPath,
          '--pass', pass,
          '--width', String(w),
          '--height', String(h),
          '--samples', '1',
        ];
        if (args.no_grid === true) cliArgs.push('--no-grid');
        const lookTarget =
          typeof args.target_object === 'string' && args.target_object.trim().length > 0
            ? args.target_object
            : typeof args.look_at === 'string' && args.look_at.trim().length > 0
              ? args.look_at
              : '';
        if (lookTarget) {
          cliArgs.push('--look-at', sanitizeText(lookTarget, '', 64));
          if (typeof args.orbit_angles === 'string' && /^[0-9.,\s-]+$/.test(args.orbit_angles)) {
            cliArgs.push('--orbit-angles', args.orbit_angles.trim());
          }
        }
        const result = await runCli(cliArgs);
        const fileBuffer = fs.readFileSync(outPath);
        const base64Vision = fileBuffer.toString('base64');
        return res.json({
          ...result,
          pass,
          image_url: `/api/outputs/${path.basename(outPath)}`,
          vision_payload_base64: `data:image/png;base64,${base64Vision}`,
        });
      }

      if (tool === 'axm_raycast') {
        const x = clampFloat(args.x, 0.5, 0.0, 1.0);
        const y = clampFloat(args.y, 0.5, 0.0, 1.0);
        const sceneFile = resolveScenePathArg(args, 'temp_raycast_scene.axmscene');
        const result = await runCli(['--scene', sceneFile, '--raycast', `${x},${y}`]);
        return res.json(result);
      }

      if (tool === 'axm_upsert_object') {
        pushUndoState();
        const objName = sanitizeText(args.name, `Object_${Date.now()}`, 48);
        const dsl = validateDsl(args.dsl || 'box(2,2,2)');
        const posSrc = Array.isArray(args.position) ? args.position : args.pos;
        const rotSrc = Array.isArray(args.rotation) ? args.rotation : args.rot;
        const pos = Array.isArray(posSrc) ? posSrc.map((v) => Number(v) || 0) : [0, 2, 0];
        const rot = Array.isArray(rotSrc) ? rotSrc.map((v) => Number(v) || 0) : [0, 0, 0];
        const scale = Array.isArray(args.scale) ? args.scale.map((v) => Number(v) || 1) : [1, 1, 1];
        const mat = args.material && typeof args.material === 'object' ? args.material : { albedo: [0.8, 0.5, 0.2], roughness: 0.3 };

        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        const existingIdx = objs.findIndex((o) => o.name === objName);
        const newObj = { name: objName, dsl, pos, rot, scale, material: mat };
        if (existingIdx >= 0) objs[existingIdx] = { ...objs[existingIdx], ...newObj };
        else objs.push(newObj);
        currentSceneState = sanitizeSceneExternalRefs({ ...currentSceneState, objects: objs });
        broadcastLiveState('upsert_object', 'mcp');
        return res.json({
          success: true,
          message: `Object '${objName}' upserted`,
          object: newObj,
          object_count: objs.length,
          state: currentSceneState,
        });
      }

      if (tool === 'axm_delete_object') {
        pushUndoState();
        const objName = sanitizeText(args.name, '', 64);
        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        currentSceneState.objects = objs.filter((o) => o.name !== objName);
        broadcastLiveState('delete_object', 'mcp');
        return res.json({ success: true, message: `Object '${objName}' deleted`, state: currentSceneState });
      }

      if (tool === 'axm_transform_object') {
        pushUndoState();
        const objName = sanitizeText(args.name, '', 64);
        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        const target = objs.find((o) => o.name === objName);
        if (!target) return res.status(404).json({ success: false, error: `Object '${objName}' not found` });
        if (Array.isArray(args.position)) target.pos = args.position.map((v) => Number(v) || 0);
        if (Array.isArray(args.rotation)) target.rot = args.rotation.map((v) => Number(v) || 0);
        if (Array.isArray(args.scale)) target.scale = args.scale.map((v) => Number(v) || 1);
        broadcastLiveState('transform_object', 'mcp');
        return res.json({ success: true, message: `Object '${objName}' transformed`, object: target });
      }

      if (tool === 'axm_set_material') {
        pushUndoState();
        const objName = sanitizeText(args.name, '', 64);
        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        const target = objs.find((o) => o.name === objName);
        if (!target) return res.status(404).json({ success: false, error: `Object '${objName}' not found` });
        const nextMat = {
          ...((target.material as Record<string, unknown>) || {}),
          ...((args.material as Record<string, unknown>) || {}),
        };
        target.material = nextMat;
        currentSceneState = sanitizeSceneExternalRefs(currentSceneState);
        broadcastLiveState('set_material', 'mcp');
        return res.json({ success: true, message: `Material updated for '${objName}'`, object: target });
      }

      if (tool === 'axm_set_camera') {
        pushUndoState();
        const cam = (currentSceneState.camera as Record<string, unknown>) || {};
        if (Array.isArray(args.eye)) cam.eye = args.eye.map((v) => Number(v) || 0);
        if (Array.isArray(args.target)) cam.target = args.target.map((v) => Number(v) || 0);
        if (typeof args.fov === 'number') cam.fov = clampFloat(args.fov, 42, 10, 120);
        if (typeof args.aperture === 'number') cam.aperture = clampFloat(args.aperture, 0, 0, 5);
        currentSceneState.camera = cam;
        broadcastLiveState('set_camera', 'mcp');
        return res.json({ success: true, message: 'Camera updated', camera: cam });
      }

      if (tool === 'axm_set_lighting') {
        pushUndoState();
        if (typeof args.sky === 'string' && ALLOWED_SKIES.has(args.sky.trim().toLowerCase())) {
          currentSceneState.sky = args.sky.trim().toLowerCase();
        }
        if (typeof args.show_grid === 'boolean') currentSceneState.show_grid = args.show_grid;
        if (Array.isArray(args.lights)) currentSceneState.lights = args.lights;
        broadcastLiveState('set_lighting', 'mcp');
        return res.json({ success: true, message: 'Lighting updated', state: currentSceneState });
      }

      if (tool === 'axm_undo') {
        if (undoStack.length === 0) return res.json({ success: false, message: 'Nothing to undo' });
        redoStack.push(JSON.stringify(currentSceneState));
        currentSceneState = JSON.parse(undoStack.pop()!);
        broadcastLiveState('undo', 'mcp');
        return res.json({ success: true, message: 'Undo applied', state: currentSceneState });
      }

      if (tool === 'axm_redo') {
        if (redoStack.length === 0) return res.json({ success: false, message: 'Nothing to redo' });
        undoStack.push(JSON.stringify(currentSceneState));
        currentSceneState = JSON.parse(redoStack.pop()!);
        broadcastLiveState('redo', 'mcp');
        return res.json({ success: true, message: 'Redo applied', state: currentSceneState });
      }

      if (tool === 'axm_build_model' || tool === 'axm_pipe_model' || tool === 'axm_check_topology') {
        const cliArgs = tool === 'axm_pipe_model' ? ['--pipe', validateDsl(args.dsl)] : [...buildSourceArgs(args)];
        cliArgs.push('--topology');
        if (args.export_glb) {
          const outGlb = safeOutputPath(args.output, 'pipe_built.glb', '.glb');
          cliArgs.push('--export-glb', outGlb);
          const result = await runCli(cliArgs);
          return res.json({ ...result, url: `/api/outputs/${path.basename(outGlb)}` });
        }
        const result = await runCli(cliArgs);
        return res.json(result);
      }

      if (tool === 'axm_import_model') {
        const safePath = safeWorkspaceInputPath(args.path, ALLOWED_IMPORT_EXTS, 'model path');
        const outGlb = safeOutputPath(args.output, 'imported_preview.glb', '.glb');
        const result = await runCli(['--pipe', `import("${safePath}")`, '--topology', '--export-glb', outGlb]);
        return res.json({ ...result, url: `/api/outputs/${path.basename(outGlb)}` });
      }

      if (tool === 'axm_export_model') {
        const format = typeof args.format === 'string' ? args.format.trim().toLowerCase() : 'glb';
        if (!ALLOWED_FORMATS.has(format)) {
          throw new Error(`Unsupported export format "${format}". Use glb, stl, obj, or kineta`);
        }
        const ext = format === 'kineta' ? '.json' : `.${format}`;
        const outPath = safeOutputPath(args.output, `model_export${ext}`, ext);
        const flag = `--export-${format}`;
        const cliArgs = [...buildSourceArgs(args), '--topology', flag, outPath];
        const result = await runCli(cliArgs);
        return res.json({ ...result, url: `/api/outputs/${path.basename(outPath)}` });
      }

      if (tool === 'axm_render_preview') {
        const outPath = safeOutputPath(args.output, 'preview_grid.png', '.png');
        const w = clampInt(args.width, 320, 128, 1280);
        const h = clampInt(args.height, 240, 120, 720);
        const samples = clampInt(args.samples, 4, 1, 64);
        const cliArgs = [...buildSourceArgs(args), '--preview-grid', outPath, '--width', String(w), '--height', String(h), '--samples', String(samples)];
        if (args.wireframe === true) cliArgs.push('--wireframe');
        const result = await runCli(cliArgs);
        return res.json({ ...result, url: `/api/outputs/${path.basename(outPath)}` });
      }

      if (tool === 'axm_render_scene') {
        const outPath = safeOutputPath(args.output, 'scene_render.png', '.png');
        const engine = typeof args.engine === 'string' && ALLOWED_ENGINES.has(args.engine.trim().toLowerCase())
          ? args.engine.trim().toLowerCase()
          : 'hybrid';
        const sky = typeof args.sky === 'string' && ALLOWED_SKIES.has(args.sky.trim().toLowerCase())
          ? args.sky.trim().toLowerCase()
          : 'studio';
        const pass = typeof args.pass === 'string' && ALLOWED_PASSES.has(args.pass.trim().toLowerCase())
          ? args.pass.trim().toLowerCase()
          : 'beauty';
        const w = clampInt(args.width, 1280, 160, 1920);
        const h = clampInt(args.height, 720, 120, 1080);
        const samples = clampInt(args.samples, 8, 1, 128);
        const scenePathArg = resolveScenePathArg(args, 'temp_render_scene.axmscene');
        const cliArgs = [
          '--scene', scenePathArg,
          '--engine', engine,
          '--sky', sky,
          '--pass', pass,
          '--width', String(w),
          '--height', String(h),
          '--samples', String(samples),
          '--render', outPath,
        ];
        if (args.upscale === true) cliArgs.push('--upscale');
        if (args.no_grid === true) cliArgs.push('--no-grid');
        if (args.cinema_bars === true) cliArgs.push('--cinema-bars');
        if (args.simulate_physics === true) cliArgs.push('--simulate-physics');
        if (args.export_glb === true) {
          cliArgs.push('--export-glb', safeOutputPath(args.glb_output, 'scene_export.glb', '.glb'));
        }
        const result = await runCli(cliArgs);
        const url = `/api/outputs/${path.basename(outPath)}`;
        return res.json({
          ...result,
          url,
          render_url: url,
          ...(args.export_glb === true ? { glb_url: `/api/outputs/${path.basename(safeOutputPath(args.glb_output, 'scene_export.glb', '.glb'))}` } : {}),
        });
      }

      if (tool === 'axm_render_thumbnail') {
        const outPath = safeOutputPath(args.output, 'thumbnail.png', '.png');
        const presetRaw = typeof args.preset === 'string' ? args.preset.trim().toLowerCase() : 'youtube';
        const preset = ALLOWED_PRESETS.has(presetRaw) ? presetRaw : 'youtube';
        const title = sanitizeText(args.title, 'AXM-BLENDER 3D', 48);
        const subtitle = sanitizeText(args.subtitle, 'AGENTIC VISION STUDIO', 64);
        const badge = sanitizeText(args.badge, 'V9.0.0', 16);
        const samples = clampInt(args.samples, 8, 1, 64);
        const cliArgs = [
          ...buildSourceArgs(args),
          '--thumbnail', outPath,
          '--preset', preset,
          '--title', title,
          '--subtitle', subtitle,
          '--badge', badge,
          '--samples', String(samples),
        ];
        const result = await runCli(cliArgs);
        const url = `/api/outputs/${path.basename(outPath)}`;
        return res.json({ ...result, url, thumbnail_url: url });
      }

      if (tool === 'axm_render_video' || tool === 'axm_render_cinema_video') {
        const isCinema = tool === 'axm_render_cinema_video';
        const sceneFile = resolveScenePathArg(args, 'temp_video_scene.axmscene');
        const outPath = safeOutputPath(args.output, isCinema ? 'cinema_v9.mp4' : 'turntable.mp4', '.mp4');
        const engine = typeof args.engine === 'string' && ALLOWED_ENGINES.has(args.engine.trim().toLowerCase())
          ? args.engine.trim().toLowerCase()
          : (isCinema ? 'raster' : 'hybrid');
        const w = clampInt(args.width, isCinema ? 1280 : 640, 160, 1920);
        const h = clampInt(args.height, isCinema ? 720 : 360, 120, 1080);
        const frames = clampInt(args.frames, isCinema ? 48 : 24, 4, 300);
        const fps = clampInt(args.fps, isCinema ? 30 : 24, 12, 60);
        const fg = clampInt(args.frame_gen, isCinema ? 2 : 1, 1, 3);
        const cliArgs = [
          '--scene', sceneFile,
          '--engine', engine,
          '--render-video', outPath,
          '--width', String(w),
          '--height', String(h),
          '--frames', String(frames),
          '--fps', String(fps),
          '--frame-gen', String(fg),
        ];
        if (args.upscale === true || isCinema) cliArgs.push('--upscale');
        if (args.cinema_bars === true || isCinema) cliArgs.push('--cinema-bars');
        if (args.auto_sfx === true || isCinema) cliArgs.push('--auto-sfx');
        if (args.simulate_physics === true || isCinema) cliArgs.push('--simulate-physics');
        if (typeof args.audio === 'string' && args.audio.trim().length > 0) {
          const safeAudio = safeWorkspaceInputPath(args.audio, ALLOWED_AUDIO_EXTS, 'audio track');
          cliArgs.push('--audio', safeAudio);
        }
        const result = await runCli(cliArgs, 300_000);
        return res.json({ ...result, video_url: `/api/outputs/${path.basename(outPath)}`, url: `/api/outputs/${path.basename(outPath)}` });
      }

      if (tool === 'axm_simulate_physics') {
        const sceneFile = resolveScenePathArg(args, 'temp_physics_scene.axmscene');
        const eventsPath = safeOutputPath(args.events_output, 'physics_events.json', '.json');
        const frames = clampInt(args.frames, 60, 4, 300);
        const cliArgs = ['--scene', sceneFile, '--simulate-physics', '--frames', String(frames), '--events-json', eventsPath];
        let glbOut: string | null = null;
        if (args.export_glb === true) {
          glbOut = safeOutputPath(args.glb_output, 'baked_physics_scene.glb', '.glb');
          cliArgs.push('--export-glb', glbOut);
        }
        const result = await runCli(cliArgs);
        return res.json({
          ...result,
          events_url: `/api/outputs/${path.basename(eventsPath)}`,
          ...(glbOut ? { glb_url: `/api/outputs/${path.basename(glbOut)}` } : {}),
        });
      }

      if (tool === 'axm_run_script') {
        const scriptPath = safeWorkspaceInputPath(args.path, ALLOWED_SCRIPT_EXTS, 'AXM script');
        const outGlb = safeOutputPath(args.output, 'script_output.glb', '.glb');
        const result = await runCli(['--axm-script', scriptPath, '--topology', '--export-glb', outGlb]);
        return res.json({ ...result, url: `/api/outputs/${path.basename(outGlb)}` });
      }

      return res.status(400).json({ success: false, error: `Unknown MCP tool: ${tool}` });
    } catch (err) {
      const msg = err instanceof Error ? err.message : 'MCP execution error';
      return res.status(400).json({ success: false, error: msg });
    }
  });

  console.log('[AXM MCP Server] Registered v9.0.0 Agentic Vision + Live Studio session server, /api/scenes, and SSE sync.');
}
