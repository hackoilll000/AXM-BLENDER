/**
 * AXM-BLENDER v8.0 Agentic Vision + Live Studio MCP Server (`mcp/axm_mcp.ts`)
 * Persistent live scene session, undo/redo history stack, SSE live sync (`/api/live/events`),
 * and AI vision perception tools (`axm_look`, `axm_raycast`, `axm_session_get_state`, `axm_upsert_object`, etc.)
 * backed by real compiled native binary (`./axm-blender-cli`) via execFile (shell: false).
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
const ALLOWED_SCRIPT_EXTS = new Set(['.axm']);

const WORKSPACE_ROOT = process.cwd();
const BINARY_PATH = path.resolve(WORKSPACE_ROOT, 'axm-blender-cli');
const OUTPUTS_DIR = path.resolve(WORKSPACE_ROOT, 'outputs');
const SCENES_DIR = path.resolve(WORKSPACE_ROOT, 'scenes');
const ASSETS_DIR = path.resolve(WORKSPACE_ROOT, 'assets');
const AXM_DIR = path.resolve(WORKSPACE_ROOT, 'axm-blender');

function ensureOutputsDir() {
  if (!fs.existsSync(OUTPUTS_DIR)) {
    fs.mkdirSync(OUTPUTS_DIR, { recursive: true });
  }
}

function safeOutputPath(rawName: unknown, fallbackName: string, expectedExt: string): string {
  ensureOutputsDir();
  const baseInput = typeof rawName === 'string' && rawName.trim().length > 0 ? rawName.trim() : fallbackName;
  const baseOnly = path.basename(baseInput).replace(/[^a-zA-Z0-9._-]/g, '_');
  let filename = baseOnly.length > 0 && !baseOnly.startsWith('.') ? baseOnly : fallbackName;
  if (!filename.toLowerCase().endsWith(expectedExt)) {
    filename = `${filename.replace(/\.[^.]+$/, '')}${expectedExt}`;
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
    resolved.startsWith(AXM_DIR + path.sep);
  if (!inAllowedDir) {
    throw new Error(`Path "${trimmed}" must stay inside outputs/, scenes/, assets/, or axm-blender/`);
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
  return dsl;
}

function buildSourceArgs(args: Record<string, unknown>): string[] {
  const prim = typeof args.primitive === 'string' && ALLOWED_PRIMITIVES.has(args.primitive.trim().toLowerCase())
    ? args.primitive.trim().toLowerCase()
    : 'box';
  const size = clampFloat(args.size, 20.0, 0.1, 1000.0);
  const segs = clampInt(args.segments || args.segs, 32, 3, 256);
  return ['--build', prim, '--size', String(size), '--segs', String(segs)];
}

async function runCli(cliArgs: string[], timeoutMs = 180_000): Promise<Record<string, unknown>> {
  if (!fs.existsSync(BINARY_PATH)) {
    throw new Error('Native binary axm-blender-cli not found in project root');
  }
  const { stdout } = await execFileAsync(BINARY_PATH, cliArgs, {
    cwd: WORKSPACE_ROOT,
    timeout: timeoutMs,
    maxBuffer: 12 * 1024 * 1024,
    shell: false,
  });
  const parsed = JSON.parse(stdout) as Record<string, unknown>;
  if (!parsed || parsed.success !== true) {
    throw new Error(typeof parsed?.error === 'string' ? parsed.error : 'Native engine returned failure');
  }
  return parsed;
}

// Persistent Live Scene Session State & Undo/Redo
let currentSceneState: Record<string, unknown> = {
  name: "Live_Agentic_Studio_Scene",
  fps: 30,
  duration: 2.0,
  show_floor: true,
  show_grid: true,
  floor_color: [0.11, 0.12, 0.15],
  sky: "studio",
  camera: { eye: [50, 30, 60], target: [0, 5, 0], up: [0, 1, 0] },
  lights: [
    { name: "KeySun", type: "Sun", position: [40, 60, 40], direction: [-0.5, -0.7, -0.5], color: [1.0, 0.94, 0.86], intensity: 3.5 }
  ],
  objects: [
    {
      name: "HeroSphere",
      dsl: "sphere(1.5, 32, 20)",
      pos: [0, 2, 0],
      material: { albedo: [0.9, 0.5, 0.1], roughness: 0.2, metallic: 0.1 }
    }
  ]
};

const undoStack: string[] = [];
const redoStack: string[] = [];
let sseClients: express.Response[] = [];

function pushUndoState() {
  undoStack.push(JSON.stringify(currentSceneState));
  if (undoStack.length > 40) undoStack.shift();
  redoStack.length = 0;
}

function broadcastLiveState(actionName: string) {
  const payload = {
    type: 'live_scene_sync',
    action: actionName,
    scene: currentSceneState,
    timestamp: Date.now()
  };
  const data = `data: ${JSON.stringify(payload)}\n\n`;
  for (const client of sseClients) {
    try { client.write(data); } catch {}
  }
}

function getActiveSceneFilePath(): string {
  ensureOutputsDir();
  const filePath = path.resolve(OUTPUTS_DIR, 'live_active_scene.axmscene');
  fs.writeFileSync(filePath, JSON.stringify(currentSceneState, null, 2), 'utf-8');
  return filePath;
}

export const MCP_TOOLS = [
  { name: 'axm_build_model', description: 'Build a watertight procedural primitive via axm-blender-cli.' },
  { name: 'axm_pipe_model', description: 'Evaluate a Forma-style declarative Pipe DSL expression.' },
  { name: 'axm_session_get_state', description: 'Get live 3D session state graph and spatial inspection report.' },
  { name: 'axm_look', description: 'Render AI vision pass (beauty, annotated with 2D bounding boxes, object_id mask, depth, wireframe) or 2x2 contact sheet for multi-modal perception.' },
  { name: 'axm_raycast', description: 'Probe a screen (x, y) coordinate or 3D ray and report exact hit object, surface normal, and distance.' },
  { name: 'axm_upsert_object', description: 'Add or update an object in the live session with geometry DSL, position, rotation, scale, and PBR material.' },
  { name: 'axm_delete_object', description: 'Remove an object by name from the live session.' },
  { name: 'axm_transform_object', description: 'Update position, rotation, or scale of a named object.' },
  { name: 'axm_set_material', description: 'Update PBR material properties (albedo, roughness, metallic, texture, triplanar) of a named object.' },
  { name: 'axm_set_camera', description: 'Update camera position, target, fov, or DoF parameters.' },
  { name: 'axm_set_lighting', description: 'Add or update lights and sky environment (studio, sun, night).' },
  { name: 'axm_undo', description: 'Undo last live session mutation.' },
  { name: 'axm_redo', description: 'Redo previously undone mutation.' },
  { name: 'axm_render_cinema_video', description: 'Render a cinema-grade 1080p60 H.264 MP4 with physics, shatter, and audio.' },
];

export function registerAxmMcpServer(app: express.Express) {
  app.get('/api/mcp/tools', (_req, res) => {
    res.json({ success: true, version: '8.0', engine: 'axm-blender-cli', tools: MCP_TOOLS });
  });

  app.get('/api/live/events', (req, res) => {
    res.setHeader('Content-Type', 'text/event-stream');
    res.setHeader('Cache-Control', 'no-cache');
    res.setHeader('Connection', 'keep-alive');
    res.flushHeaders();
    sseClients.push(res);
    res.write(`data: ${JSON.stringify({ type: 'connected', scene: currentSceneState })}\n\n`);
    req.on('close', () => {
      sseClients = sseClients.filter((c) => c !== res);
    });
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
        const cliArgs = ['--scene', sceneFile, '--inspect-scene'];
        let spatialReport = {};
        try {
          const out = await runCli(cliArgs);
          spatialReport = out;
        } catch {
          // fallback
        }
        return res.json({
          success: true,
          session_state: currentSceneState,
          spatial_inspection: spatialReport
        });
      }

      if (tool === 'axm_look') {
        const pass = typeof args.pass === 'string' && ALLOWED_PASSES.has(args.pass.trim().toLowerCase())
          ? args.pass.trim().toLowerCase()
          : 'beauty';
        const outPath = safeOutputPath(args.output, `ai_vision_${pass}.png`, '.png');
        const sceneFile = getActiveSceneFilePath();
        const cliArgs = ['--scene', sceneFile, '--render', outPath, '--pass', pass, '--width', '1280', '--height', '720', '--samples', '8'];
        if (args.target_object && typeof args.target_object === 'string') {
          cliArgs.push('--look-at', args.target_object.trim());
        }
        const result = await runCli(cliArgs);
        const fileBuffer = fs.readFileSync(outPath);
        const base64Vision = fileBuffer.toString('base64');
        return res.json({
          ...result,
          pass,
          image_url: `/api/outputs/${path.basename(outPath)}`,
          vision_payload_base64: `data:image/png;base64,${base64Vision}`
        });
      }

      if (tool === 'axm_raycast') {
        const x = clampFloat(args.x, 0.5, 0.0, 1.0);
        const y = clampFloat(args.y, 0.5, 0.0, 1.0);
        const sceneFile = getActiveSceneFilePath();
        const cliArgs = ['--scene', sceneFile, '--raycast', `${x},${y}`];
        const result = await runCli(cliArgs);
        return res.json(result);
      }

      if (tool === 'axm_upsert_object') {
        pushUndoState();
        const objName = sanitizeText(args.name, `Object_${Date.now()}`, 32);
        const dsl = validateDsl(args.dsl || 'box(2,2,2)');
        const pos = Array.isArray(args.position) ? args.position.map((v) => Number(v) || 0) : [0, 2, 0];
        const rot = Array.isArray(args.rotation) ? args.rotation.map((v) => Number(v) || 0) : [0, 0, 0];
        const scale = Array.isArray(args.scale) ? args.scale.map((v) => Number(v) || 1) : [1, 1, 1];
        const mat = (args.material && typeof args.material === 'object') ? args.material : { albedo: [0.8, 0.5, 0.2], roughness: 0.3 };

        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        const existingIdx = objs.findIndex((o) => o.name === objName);
        const newObj = { name: objName, dsl, pos, rot, scale, material: mat };
        if (existingIdx >= 0) {
          objs[existingIdx] = { ...objs[existingIdx], ...newObj };
        } else {
          objs.push(newObj);
        }
        currentSceneState.objects = objs;
        broadcastLiveState('upsert_object');
        return res.json({ success: true, message: `Object '${objName}' upserted successfully`, state: currentSceneState });
      }

      if (tool === 'axm_delete_object') {
        pushUndoState();
        const objName = String(args.name || '');
        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        currentSceneState.objects = objs.filter((o) => o.name !== objName);
        broadcastLiveState('delete_object');
        return res.json({ success: true, message: `Object '${objName}' deleted`, state: currentSceneState });
      }

      if (tool === 'axm_transform_object') {
        pushUndoState();
        const objName = String(args.name || '');
        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        const target = objs.find((o) => o.name === objName);
        if (!target) return res.status(404).json({ error: `Object '${objName}' not found` });
        if (Array.isArray(args.position)) target.pos = args.position.map((v) => Number(v) || 0);
        if (Array.isArray(args.rotation)) target.rot = args.rotation.map((v) => Number(v) || 0);
        if (Array.isArray(args.scale)) target.scale = args.scale.map((v) => Number(v) || 1);
        broadcastLiveState('transform_object');
        return res.json({ success: true, message: `Object '${objName}' transformed`, object: target });
      }

      if (tool === 'axm_set_material') {
        pushUndoState();
        const objName = String(args.name || '');
        const objs = (currentSceneState.objects as Array<Record<string, unknown>>) || [];
        const target = objs.find((o) => o.name === objName);
        if (!target) return res.status(404).json({ error: `Object '${objName}' not found` });
        target.material = { ...(target.material as Record<string, unknown> || {}), ...(args.material as Record<string, unknown> || {}) };
        broadcastLiveState('set_material');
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
        broadcastLiveState('set_camera');
        return res.json({ success: true, message: 'Camera updated', camera: cam });
      }

      if (tool === 'axm_set_lighting') {
        pushUndoState();
        if (typeof args.sky === 'string') currentSceneState.sky = args.sky;
        if (Array.isArray(args.lights)) currentSceneState.lights = args.lights;
        broadcastLiveState('set_lighting');
        return res.json({ success: true, message: 'Lighting updated', state: currentSceneState });
      }

      if (tool === 'axm_undo') {
        if (undoStack.length === 0) return res.json({ success: false, message: 'Nothing to undo' });
        redoStack.push(JSON.stringify(currentSceneState));
        currentSceneState = JSON.parse(undoStack.pop()!);
        broadcastLiveState('undo');
        return res.json({ success: true, message: 'Undo applied', state: currentSceneState });
      }

      if (tool === 'axm_redo') {
        if (redoStack.length === 0) return res.json({ success: false, message: 'Nothing to redo' });
        undoStack.push(JSON.stringify(currentSceneState));
        currentSceneState = JSON.parse(redoStack.pop()!);
        broadcastLiveState('redo');
        return res.json({ success: true, message: 'Redo applied', state: currentSceneState });
      }

      if (tool === 'axm_build_model' || tool === 'axm_pipe_model') {
        const cliArgs = tool === 'axm_pipe_model' ? ['--pipe', validateDsl(args.dsl)] : [...buildSourceArgs(args)];
        cliArgs.push('--topology');
        const result = await runCli(cliArgs);
        return res.json(result);
      }

      if (tool === 'axm_render_cinema_video') {
        const sceneFile = getActiveSceneFilePath();
        const outPath = safeOutputPath(args.output, 'cinema_v8.mp4', '.mp4');
        const cliArgs = ['--scene', sceneFile, '--render-video', outPath, '--simulate-physics', '--upscale', '--frame-gen', '2', '--cinema-bars', '--auto-sfx', '--width', '1920', '--height', '1080', '--frames', '60', '--fps', '60'];
        const result = await runCli(cliArgs, 300_000);
        return res.json({
          ...result,
          video_url: `/api/outputs/${path.basename(outPath)}`
        });
      }

      return res.status(400).json({ error: `Unknown MCP tool: ${tool}` });
    } catch (err) {
      const msg = err instanceof Error ? err.message : 'MCP execution error';
      return res.status(400).json({ success: false, error: msg });
    }
  });

  console.log('[AXM MCP Server] Registered v8.0 Agentic Vision + Live Studio session server and SSE sync.');
}
