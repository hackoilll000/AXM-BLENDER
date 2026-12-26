/**
 * AXM-BLENDER v4.0 Model Context Protocol (MCP) Server (`mcp/axm_mcp.ts`)
 * Zero-fake-code server: every tool invokes the compiled native binary
 * (`./axm-blender-cli`) via child_process.execFile (shell: false) and returns
 * real computed geometry, physics simulation events, topology reports, and verified files.
 */

import express from 'express';
import { execFile } from 'child_process';
import fs from 'fs';
import path from 'path';
import { promisify } from 'util';

const execFileAsync = promisify(execFile);

const ALLOWED_PRIMITIVES = new Set(['box', 'cube', 'cylinder', 'sphere', 'cone', 'torus']);
const ALLOWED_FORMATS = new Set(['glb', 'stl', 'obj', 'kineta']);
const ALLOWED_PRESETS = new Set(['youtube', 'shorts', 'square', 'hd']);
const ALLOWED_OUTPUT_EXTS = new Set(['.png', '.glb', '.stl', '.obj', '.mtl', '.json', '.mp4']);
const ALLOWED_IMPORT_EXTS = new Set(['.obj', '.stl', '.glb']);
const ALLOWED_AUDIO_EXTS = new Set(['.wav', '.mp3', '.aac', '.m4a', '.ogg']);
const ALLOWED_TEXTURE_EXTS = new Set(['.png', '.jpg', '.jpeg', '.bmp', '.tga', '.hdr']);

const WORKSPACE_ROOT = process.cwd();
const BINARY_PATH = path.resolve(WORKSPACE_ROOT, 'axm-blender-cli');
const OUTPUTS_DIR = path.resolve(WORKSPACE_ROOT, 'outputs');
const SCENES_DIR = path.resolve(WORKSPACE_ROOT, 'scenes');
const ASSETS_DIR = path.resolve(WORKSPACE_ROOT, 'assets');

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
    throw new Error(`Invalid ${label} path "${trimmed}" (must be relative inside outputs/, scenes/, or assets/)`);
  }
  const resolved = path.resolve(WORKSPACE_ROOT, trimmed);
  const inAllowedDir =
    resolved.startsWith(OUTPUTS_DIR + path.sep) ||
    resolved.startsWith(SCENES_DIR + path.sep) ||
    resolved.startsWith(ASSETS_DIR + path.sep);
  if (!inAllowedDir) {
    throw new Error(`Path "${trimmed}" must stay inside outputs/, scenes/, or assets/`);
  }
  const ext = path.extname(resolved).toLowerCase();
  if (!allowedExts.has(ext)) {
    throw new Error(`Unsupported ${label} extension "${ext}". Allowed: ${Array.from(allowedExts).join(', ')}`);
  }
  if (!fs.existsSync(resolved) || !fs.statSync(resolved).isFile()) {
    throw new Error(`${label} file not found: ${trimmed}`);
  }
  return path.relative(WORKSPACE_ROOT, resolved).replace(/\\/g, '/');
}

function sanitizeSceneExternalRefs(sceneObj: Record<string, unknown>) {
  if (typeof sceneObj.hdri_env_map === 'string' && sceneObj.hdri_env_map.trim().length > 0) {
    sceneObj.hdri_env_map = safeWorkspaceInputPath(sceneObj.hdri_env_map, ALLOWED_TEXTURE_EXTS, 'hdri_env_map');
  }
  if (Array.isArray(sceneObj.objects)) {
    for (const item of sceneObj.objects) {
      if (!item || typeof item !== 'object') continue;
      const obj = item as Record<string, unknown>;
      if (typeof obj.import === 'string' && obj.import.trim().length > 0) {
        obj.import = safeWorkspaceInputPath(obj.import, ALLOWED_IMPORT_EXTS, 'object import');
      }
      if (typeof obj.dsl === 'string' && obj.dsl.includes('import(')) {
        validateDsl(obj.dsl);
      }
      if (obj.material && typeof obj.material === 'object') {
        const mat = obj.material as Record<string, unknown>;
        for (const mapKey of ['albedo_map', 'normal_map', 'roughness_map']) {
          if (typeof mat[mapKey] === 'string' && (mat[mapKey] as string).trim().length > 0) {
            mat[mapKey] = safeWorkspaceInputPath(mat[mapKey], ALLOWED_TEXTURE_EXTS, mapKey);
          }
        }
      }
    }
  }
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
  if (cleaned.startsWith('--')) return ` ${cleaned.slice(0, maxLen - 1)}`;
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
  // Validate any import("...") calls stay inside outputs/, scenes/, or assets/
  const importMatches = dsl.matchAll(/\bimport\s*\(\s*(['"])([^'"]+)\1/g);
  for (const m of importMatches) {
    safeWorkspaceInputPath(m[2], ALLOWED_IMPORT_EXTS, 'DSL import');
  }
  return dsl;
}

function buildSourceArgs(args: Record<string, unknown>): string[] {
  if (typeof args.dsl === 'string' && args.dsl.trim().length > 0) {
    return ['--pipe', validateDsl(args.dsl)];
  }
  const primRaw = typeof args.type === 'string' ? args.type.trim().toLowerCase() : 'box';
  if (!ALLOWED_PRIMITIVES.has(primRaw)) {
    throw new Error(`Unsupported primitive "${primRaw}". Allowed: ${Array.from(ALLOWED_PRIMITIVES).join(', ')}`);
  }
  const size = clampFloat(args.size, 20, 0.5, 500);
  const segs = clampInt(args.segs, 32, 6, 128);
  return ['--build', primRaw, '--size', String(size), '--segs', String(segs)];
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

export const MCP_TOOLS = [
  { name: 'axm_build_model', description: 'Build a watertight procedural primitive via axm-blender-cli and return real bounds and topology.' },
  { name: 'axm_pipe_model', description: 'Evaluate a Forma-style declarative Pipe DSL expression with bevel, shell, extrude, revolve, sweep, subdivide, mirror, fracture, subsurface, auto_uv, import, and booleans.' },
  { name: 'axm_check_topology', description: 'Run real half-edge / edge-hash manifold, watertight, winding, and Euler characteristic validation.' },
  { name: 'axm_render_preview', description: 'Render a real 2x2 CPU path-traced studio preview PNG (Front, Side, Top, Isometric).' },
  { name: 'axm_render_thumbnail', description: 'Render a real 2D+3D hybrid thumbnail PNG for youtube, shorts, square, or hd presets.' },
  { name: 'axm_export_model', description: 'Export real verified binary GLB (glTF 2.0), binary STL, Wavefront OBJ+MTL, or KINETA v1.0 JSON.' },
  { name: 'axm_render_video', description: 'Render a real orbiting H.264 yuv420p MP4 video via native path tracer and ffmpeg.' },
  { name: 'axm_render_scene', description: 'Load a multi-object .axmscene JSON graph with DoF, volumetric god-rays, SSS, image textures, physics, and TLAS/BLAS path tracing to render a denoised PNG and multi-material GLB.' },
  { name: 'axm_render_animated_scene', description: 'Evaluate a hierarchical keyframe/IK-animated multi-object scene, run collision checks, export animated GLB, and render an H.264 MP4 video.' },
  { name: 'axm_simulate_physics', description: 'Run deterministic headless rigid-body dynamics, Voronoi shatter, PBD cloth simulation, and particle VFX; bake animation tracks and return exact impact timestamps.' },
  { name: 'axm_import_model', description: 'Import real .obj, binary/ASCII .stl, or .glb meshes into the native engine, optionally pipe through CSG/CAD ops, validate watertight topology, and export.' },
  { name: 'axm_render_cinema_video', description: 'Render a full cinema-grade H.264 CRF-17 MP4 with physics, Voronoi shatter, PBD cloth, particles, 2-bone IK, DoF, motion blur, volumetric god-rays, and optional AAC audio track.' },
];

export function registerAxmMcpServer(app: express.Express) {
  app.get('/api/mcp/tools', (_req, res) => {
    res.json({ success: true, version: '4.0', engine: 'axm-blender-cli', tools: MCP_TOOLS });
  });

  app.get('/api/outputs/:filename', (req, res) => {
    try {
      ensureOutputsDir();
      const base = path.basename(String(req.params.filename || ''));
      const ext = path.extname(base).toLowerCase();
      if (!base || base.startsWith('.') || !ALLOWED_OUTPUT_EXTS.has(ext)) {
        return res.status(400).json({ error: 'Invalid filename or extension' });
      }
      const resolved = path.resolve(OUTPUTS_DIR, base);
      if (!resolved.startsWith(OUTPUTS_DIR + path.sep) || !fs.existsSync(resolved)) {
        return res.status(404).json({ error: 'Output file not found' });
      }
      return res.sendFile(resolved);
    } catch {
      return res.status(400).json({ error: 'Invalid file request' });
    }
  });

  app.get('/api/scenes', (_req, res) => {
    try {
      if (!fs.existsSync(SCENES_DIR)) return res.json({ success: true, scenes: [] });
      const files = fs.readdirSync(SCENES_DIR).filter((f) => f.toLowerCase().endsWith('.axmscene')).sort();
      return res.json({ success: true, scenes: files });
    } catch {
      return res.status(500).json({ success: false, error: 'Failed to list scenes' });
    }
  });

  app.get('/api/scenes/:filename', (req, res) => {
    try {
      const base = path.basename(String(req.params.filename || ''));
      if (!base || base.startsWith('.') || !base.toLowerCase().endsWith('.axmscene')) {
        return res.status(400).json({ error: 'Invalid scene filename' });
      }
      const resolved = path.resolve(SCENES_DIR, base);
      if (!resolved.startsWith(SCENES_DIR + path.sep) || !fs.existsSync(resolved)) {
        return res.status(404).json({ error: 'Scene not found' });
      }
      const raw = fs.readFileSync(resolved, 'utf-8');
      return res.status(200).type('application/json').send(raw);
    } catch {
      return res.status(400).json({ error: 'Failed to read scene' });
    }
  });

  app.post('/api/mcp/tool', async (req, res) => {
    try {
      const body = req.body && typeof req.body === 'object' ? (req.body as Record<string, unknown>) : {};
      const tool = typeof body.tool === 'string' ? body.tool.trim() : '';
      const args = body.arguments && typeof body.arguments === 'object' ? (body.arguments as Record<string, unknown>) : {};

      if (tool === 'axm_build_model') {
        const cliArgs = [...buildSourceArgs(args)];
        if (args.ground !== false) cliArgs.push('--ground');
        cliArgs.push('--topology');
        const result = await runCli(cliArgs);
        return res.json(result);
      }

      if (tool === 'axm_pipe_model') {
        const dsl = validateDsl(args.dsl);
        const cliArgs = ['--pipe', dsl];
        if (args.ground !== false) cliArgs.push('--ground');
        cliArgs.push('--topology');
        const result = await runCli(cliArgs);
        return res.json(result);
      }

      if (tool === 'axm_check_topology') {
        const cliArgs = [...buildSourceArgs(args), '--topology'];
        const result = await runCli(cliArgs);
        return res.json(result);
      }

      if (tool === 'axm_import_model') {
        const relPath = safeWorkspaceInputPath(args.path, ALLOWED_IMPORT_EXTS, 'model');
        let dsl = `import("${relPath}")`;
        if (typeof args.pipe_ops === 'string' && args.pipe_ops.trim().length > 0) {
          const ops = args.pipe_ops.trim();
          if (ops.length > 2000 || ops.includes('\0')) throw new Error('Invalid pipe_ops expression');
          dsl += ` |> ${ops}`;
        }
        validateDsl(dsl);
        const cliArgs = ['--pipe', dsl];
        if (args.ground !== false) cliArgs.push('--ground');
        cliArgs.push('--topology');

        let exportUrl: string | undefined;
        let exportFmt: string | undefined;
        if (typeof args.export_format === 'string' && args.export_format.trim().length > 0) {
          const fmt = args.export_format.trim().toLowerCase();
          if (!ALLOWED_FORMATS.has(fmt)) {
            throw new Error(`Unsupported export_format "${fmt}". Allowed: glb, stl, obj, kineta`);
          }
          const ext = fmt === 'kineta' ? '.kineta.json' : `.${fmt}`;
          const outPath = safeOutputPath(args.output, `imported_model${ext}`, ext);
          cliArgs.push(`--export-${fmt}`, outPath);
          exportFmt = fmt.toUpperCase();
          exportUrl = `/api/outputs/${path.basename(outPath)}`;
        }

        const result = await runCli(cliArgs);
        return res.json({
          ...result,
          imported_path: relPath,
          ...(exportUrl ? { format: exportFmt, download_url: exportUrl } : {}),
        });
      }

      if (tool === 'axm_render_preview') {
        const outPath = safeOutputPath(args.output, 'review_2x2.png', '.png');
        const width = clampInt(args.width, 320, 128, 640);
        const height = clampInt(args.height, 240, 96, 480);
        const samples = clampInt(args.samples, 6, 1, 32);
        const bounces = clampInt(args.bounces, 4, 1, 8);
        const cliArgs = [
          ...buildSourceArgs(args),
          '--ground',
          '--topology',
          '--preview-grid', outPath,
          '--width', String(width),
          '--height', String(height),
          '--samples', String(samples),
          '--bounces', String(bounces),
        ];
        if (args.wireframe === true) cliArgs.push('--wireframe');
        const result = await runCli(cliArgs);
        return res.json({
          ...result,
          preview_url: `/api/outputs/${path.basename(outPath)}`,
        });
      }

      if (tool === 'axm_render_thumbnail') {
        const presetRaw = typeof args.preset === 'string' ? args.preset.trim().toLowerCase() : 'youtube';
        if (!ALLOWED_PRESETS.has(presetRaw)) {
          return res.status(400).json({ error: `Unsupported preset "${presetRaw}". Allowed: youtube, shorts, square, hd` });
        }
        const outPath = safeOutputPath(args.output, `thumbnail_${presetRaw}.png`, '.png');
        const title = sanitizeText(args.title, 'AXM-BLENDER 3D', 48);
        const subtitle = sanitizeText(args.subtitle, 'ZERO-GPU STUDIO ENGINE', 64);
        const badge = sanitizeText(args.badge, 'NATIVE', 16);
        const samples = clampInt(args.samples, 6, 1, 24);
        const cliArgs = [
          ...buildSourceArgs(args),
          '--ground',
          '--topology',
          '--thumbnail', outPath,
          '--preset', presetRaw,
          '--title', title,
          '--subtitle', subtitle,
          '--badge', badge,
          '--samples', String(samples),
        ];
        const result = await runCli(cliArgs);
        return res.json({
          ...result,
          thumbnail_url: `/api/outputs/${path.basename(outPath)}`,
        });
      }

      if (tool === 'axm_export_model') {
        const format = typeof args.format === 'string' ? args.format.trim().toLowerCase() : 'glb';
        if (!ALLOWED_FORMATS.has(format)) {
          return res.status(400).json({ error: `Unsupported export format "${format}". Allowed: glb, stl, obj, kineta` });
        }
        const ext = format === 'kineta' ? '.kineta.json' : `.${format}`;
        const outPath = safeOutputPath(args.output, `output_model${ext}`, ext);
        const flag = `--export-${format}`;
        const cliArgs = [...buildSourceArgs(args), '--ground', '--topology', flag, outPath];
        const result = await runCli(cliArgs);
        return res.json({
          ...result,
          format: format.toUpperCase(),
          download_url: `/api/outputs/${path.basename(outPath)}`,
        });
      }

      if (tool === 'axm_render_video') {
        const outPath = safeOutputPath(args.output, 'anim_verify.mp4', '.mp4');
        const width = clampInt(args.width, 320, 128, 1280);
        const height = clampInt(args.height, 180, 96, 720);
        const frames = clampInt(args.frames, 24, 6, 240);
        const fps = clampInt(args.fps, 24, 10, 60);
        const samples = clampInt(args.samples, 2, 1, 16);
        const cliArgs = [
          ...buildSourceArgs(args),
          '--ground',
          '--topology',
          '--render-video', outPath,
          '--width', String(width),
          '--height', String(height),
          '--frames', String(frames),
          '--fps', String(fps),
          '--samples', String(samples),
        ];
        const result = await runCli(cliArgs, 180_000);
        return res.json({
          ...result,
          video_url: `/api/outputs/${path.basename(outPath)}`,
        });
      }

      if (
        tool === 'axm_render_scene' ||
        tool === 'axm_render_animated_scene' ||
        tool === 'axm_simulate_physics' ||
        tool === 'axm_render_cinema_video'
      ) {
        let sceneFile = '';
        let cleanupTempScene = false;

        if (typeof args.scene_file === 'string' && args.scene_file.trim().length > 0) {
          const allowedSceneExts = new Set(['.axmscene', '.json']);
          sceneFile = safeWorkspaceInputPath(args.scene_file, allowedSceneExts, 'scene_file');
        } else {
          const sceneObj = args.scene;
          if (!sceneObj || typeof sceneObj !== 'object' || Array.isArray(sceneObj)) {
            return res.status(400).json({ error: 'Parameter "scene" must be a valid JSON object matching the .axmscene schema' });
          }
          const clone = JSON.parse(JSON.stringify(sceneObj)) as Record<string, unknown>;
          sanitizeSceneExternalRefs(clone);
          const serialized = JSON.stringify(clone);
          if (serialized.length > 500_000) {
            return res.status(400).json({ error: 'Scene JSON exceeds 500 KB limit' });
          }
          sceneFile = safeOutputPath(args.scene_name, `scene_${Date.now()}.axmscene`, '.axmscene');
          fs.writeFileSync(sceneFile, serialized, 'utf-8');
          cleanupTempScene = true;
        }

        try {
          const cliArgs: string[] = ['--scene', sceneFile];
          if (args.check_collisions === true || (tool !== 'axm_simulate_physics' && args.check_collisions !== false)) {
            cliArgs.push('--check-collisions');
          }
          if (tool === 'axm_simulate_physics' || tool === 'axm_render_cinema_video' || args.simulate_physics === true) {
            cliArgs.push('--simulate-physics');
          }
          if (typeof args.time === 'number' && Number.isFinite(args.time)) {
            cliArgs.push('--time', String(Math.max(0, args.time)));
          }
          if (typeof args.aperture === 'number' && Number.isFinite(args.aperture)) {
            cliArgs.push('--aperture', String(clampFloat(args.aperture, 0, 0, 5.0)));
          }
          if (typeof args.focus_dist === 'number' && Number.isFinite(args.focus_dist)) {
            cliArgs.push('--focus-dist', String(clampFloat(args.focus_dist, 60, 0.5, 1000)));
          }
          if (typeof args.shutter === 'number' && Number.isFinite(args.shutter)) {
            cliArgs.push('--shutter', String(clampFloat(args.shutter, 0, 0, 0.1)));
          }

          let glbOut: string | null = null;
          if (args.export_glb !== false) {
            glbOut = safeOutputPath(args.glb_output, `${path.basename(sceneFile, path.extname(sceneFile))}.glb`, '.glb');
            cliArgs.push('--export-glb', glbOut);
          }

          if (tool === 'axm_simulate_physics') {
            const fps = clampInt(args.fps, 30, 10, 60);
            const frames = clampInt(args.frames, 60, 2, 300);
            const eventsOut = safeOutputPath(args.events_output, 'physics_events.json', '.json');
            cliArgs.push('--fps', String(fps), '--frames', String(frames), '--events-json', eventsOut);
            const result = await runCli(cliArgs, 180_000);
            return res.json({
              ...result,
              events_url: `/api/outputs/${path.basename(eventsOut)}`,
              ...(glbOut ? { glb_url: `/api/outputs/${path.basename(glbOut)}` } : {}),
            });
          } else if (tool === 'axm_render_scene') {
            const outPng = safeOutputPath(args.output, 'scene_render.png', '.png');
            const width = clampInt(args.width, 1280, 128, 1920);
            const height = clampInt(args.height, 720, 96, 1080);
            const samples = clampInt(args.samples, 16, 1, 64);
            const bounces = clampInt(args.bounces, 4, 1, 8);
            cliArgs.push('--render', outPng, '--width', String(width), '--height', String(height),
              '--samples', String(samples), '--bounces', String(bounces));
            const result = await runCli(cliArgs, 240_000);
            return res.json({
              ...result,
              render_url: `/api/outputs/${path.basename(outPng)}`,
              ...(glbOut ? { glb_url: `/api/outputs/${path.basename(glbOut)}` } : {}),
            });
          } else {
            // axm_render_animated_scene or axm_render_cinema_video
            const outMp4 = safeOutputPath(args.output, tool === 'axm_render_cinema_video' ? 'cinema_v4.mp4' : 'scene_anim.mp4', '.mp4');
            const eventsOut = safeOutputPath(args.events_output, 'cinema_events.json', '.json');
            const width = clampInt(args.width, 640, 128, 1920);
            const height = clampInt(args.height, 360, 96, 1080);
            const frames = clampInt(args.frames, tool === 'axm_render_cinema_video' ? 60 : 48, 6, 240);
            const fps = clampInt(args.fps, tool === 'axm_render_cinema_video' ? 30 : 24, 10, 60);
            const samples = clampInt(args.samples, 4, 1, 32);
            const bounces = clampInt(args.bounces, 4, 1, 8);
            cliArgs.push(
              '--render-video', outMp4,
              '--events-json', eventsOut,
              '--width', String(width),
              '--height', String(height),
              '--frames', String(frames),
              '--fps', String(fps),
              '--samples', String(samples),
              '--bounces', String(bounces),
            );
            if (typeof args.audio === 'string' && args.audio.trim().length > 0) {
              const safeAudio = safeWorkspaceInputPath(args.audio, ALLOWED_AUDIO_EXTS, 'audio');
              cliArgs.push('--audio', safeAudio);
            }
            const result = await runCli(cliArgs, 300_000);
            return res.json({
              ...result,
              video_url: `/api/outputs/${path.basename(outMp4)}`,
              events_url: `/api/outputs/${path.basename(eventsOut)}`,
              ...(glbOut ? { glb_url: `/api/outputs/${path.basename(glbOut)}` } : {}),
            });
          }
        } finally {
          if (cleanupTempScene && sceneFile && fs.existsSync(sceneFile)) {
            try { fs.unlinkSync(sceneFile); } catch { /* ignore cleanup errors */ }
          }
        }
      }

      return res.status(400).json({ error: `Unknown MCP tool: ${tool}` });
    } catch (err) {
      const msg = err instanceof Error ? err.message : 'MCP execution error';
      return res.status(400).json({ success: false, error: msg });
    }
  });

  console.log('[AXM MCP Server] Registered 12 real v4.0 native tools backed by ./axm-blender-cli.');
}
