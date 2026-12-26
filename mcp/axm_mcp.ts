/**
 * AXM-BLENDER v7.0 Model Context Protocol (MCP) Server (`mcp/axm_mcp.ts`)
 * Zero-fake-code server: every tool invokes the compiled native binary
 * (`./axm-blender-cli`) via child_process.execFile (shell: false) and returns
 * real computed geometry, physics/fluid/skeletal simulation events, topology reports, and verified files.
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
const ALLOWED_OUTPUT_EXTS = new Set(['.png', '.glb', '.stl', '.obj', '.mtl', '.json', '.mp4']);
const ALLOWED_IMPORT_EXTS = new Set(['.obj', '.stl', '.glb']);
const ALLOWED_AUDIO_EXTS = new Set(['.wav', '.mp3', '.aac', '.m4a', '.ogg']);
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
    throw new Error(`Invalid ${label} path "${trimmed}" (must be relative inside outputs/, scenes/, or assets/)`);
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

function appendRenderOptionFlags(cliArgs: string[], args: Record<string, unknown>, allowPreset = true) {
  if (typeof args.engine === 'string' && args.engine.trim().length > 0) {
    const eng = args.engine.trim().toLowerCase();
    if (!ALLOWED_ENGINES.has(eng)) {
      throw new Error(`Unsupported engine "${eng}". Allowed: hybrid, raster, pathtrace`);
    }
    cliArgs.push('--engine', eng);
  }
  if (allowPreset && typeof args.preset === 'string' && args.preset.trim().length > 0) {
    const preset = args.preset.trim().toLowerCase();
    if (!ALLOWED_PRESETS.has(preset)) {
      throw new Error(`Unsupported preset "${preset}". Allowed: youtube, shorts, square, hd, movie`);
    }
    cliArgs.push('--preset', preset);
  }
  if (args.upscale === true) cliArgs.push('--upscale');
  if (args.cinema_bars === true) cliArgs.push('--cinema-bars');
  if (typeof args.bloom === 'number' && Number.isFinite(args.bloom)) {
    cliArgs.push('--bloom', String(clampFloat(args.bloom, 0.25, 0, 2.0)));
  } else if (args.bloom === false) {
    cliArgs.push('--bloom', '0');
  }
  if (args.fxaa === false) cliArgs.push('--no-fxaa');
  if (typeof args.sky === 'string' && args.sky.trim().length > 0) {
    const sky = args.sky.trim().toLowerCase();
    if (!ALLOWED_SKIES.has(sky)) {
      throw new Error(`Unsupported sky "${sky}". Allowed: studio, sun, night`);
    }
    cliArgs.push('--sky', sky);
  }
  if (typeof args.frame_gen === 'number' && Number.isFinite(args.frame_gen)) {
    cliArgs.push('--frame-gen', String(clampInt(args.frame_gen, 1, 1, 3)));
  }
  if (args.auto_frame === true) cliArgs.push('--auto-frame');
  if (args.auto_sfx === true) cliArgs.push('--auto-sfx');
  if (typeof args.chromatic_aberration === 'number' && Number.isFinite(args.chromatic_aberration)) {
    cliArgs.push('--chromatic', String(clampFloat(args.chromatic_aberration, 0, 0, 3.0)));
  }
  if (typeof args.temperature === 'number' && Number.isFinite(args.temperature)) {
    cliArgs.push('--temp', String(clampFloat(args.temperature, 0, -1.0, 1.0)));
  }
  if (typeof args.saturation === 'number' && Number.isFinite(args.saturation)) {
    cliArgs.push('--saturation', String(clampFloat(args.saturation, 1.04, 0, 2.5)));
  }
  if (typeof args.contrast === 'number' && Number.isFinite(args.contrast)) {
    cliArgs.push('--contrast', String(clampFloat(args.contrast, 1.0, 0.4, 2.0)));
  }
}

export const MCP_TOOLS = [
  { name: 'axm_build_model', description: 'Build a watertight procedural primitive via axm-blender-cli and return real bounds and topology.' },
  { name: 'axm_pipe_model', description: 'Evaluate a Forma-style declarative Pipe DSL expression with bevel, shell, extrude, revolve, sweep, subdivide, TrueType 3D text, extrude_svg, sdf_smooth_union, sdf_smooth_sub, displace_noise, mirror, fracture, subsurface, auto_uv, import, and booleans.' },
  { name: 'axm_check_topology', description: 'Run real half-edge / edge-hash manifold, watertight, winding, and Euler characteristic validation.' },
  { name: 'axm_render_preview', description: 'Render a real 2x2 CPU path-traced studio preview PNG (Front, Side, Top, Isometric).' },
  { name: 'axm_render_thumbnail', description: 'Render a real 2D+3D hybrid thumbnail PNG for youtube, shorts, square, hd, or movie presets.' },
  { name: 'axm_export_model', description: 'Export real verified binary GLB (glTF 2.0 with UVs), binary STL, Wavefront OBJ+MTL, or KINETA v1.0 JSON for a DSL mesh or full scene.' },
  { name: 'axm_render_video', description: 'Render a real orbiting H.264 yuv420p MP4 video via native v7.0 engine (raster/hybrid/pathtrace) and pipelined ffmpeg.' },
  { name: 'axm_render_scene', description: 'Load a multi-object .axmscene JSON graph with instancing, skeletal LBS, fluid fire/smoke, Nishita physical sky, triplanar textures, DoF, volumetric god-rays, and raster/hybrid/pathtrace rendering.' },
  { name: 'axm_render_animated_scene', description: 'Evaluate a hierarchical keyframe/IK/skeletal-animated multi-object scene, run collision checks, export GLB/STL/OBJ/KINETA, and render an H.264 MP4 video.' },
  { name: 'axm_simulate_physics', description: 'Run deterministic headless rigid-body dynamics (>=10 swept substeps), Voronoi shatter, PBD cloth simulation, 3D voxel fluid fire/smoke, and particle VFX; bake animation tracks and return exact impact timestamps.' },
  { name: 'axm_import_model', description: 'Import real .obj, binary/ASCII .stl, or .glb meshes into the native engine, optionally pipe through CSG/CAD ops, validate watertight topology, and export.' },
  { name: 'axm_render_cinema_video', description: 'Render a full cinema-grade H.264 MP4 (up to 1080p60 movie preset, 2x CAS upscale, optical-flow frame-gen, Dual-Kawase bloom, 2.39:1 cinema bars, auto-sfx WAV synthesis) with physics, shatter, cloth, fluid, particles, IK, and DoF.' },
  { name: 'axm_run_script', description: 'Execute an AXM-LANG (.axm) procedural 3D script via axm-blender-cli (--axm-script) to generate geometry or scenes, verify topology, render PNG, or export verified 3D files.' },
];

export function registerAxmMcpServer(app: express.Express) {
  app.get('/api/mcp/tools', (_req, res) => {
    res.json({ success: true, version: '7.0', engine: 'axm-blender-cli', tools: MCP_TOOLS });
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
          return res.status(400).json({ error: `Unsupported preset "${presetRaw}". Allowed: youtube, shorts, square, hd, movie` });
        }
        const outPath = safeOutputPath(args.output, `thumbnail_${presetRaw}.png`, '.png');
        const title = sanitizeText(args.title, 'AXM-BLENDER 3D', 48);
        const subtitle = sanitizeText(args.subtitle, 'ZERO-GPU STUDIO ENGINE', 64);
        const badge = sanitizeText(args.badge, 'V7.0', 16);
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
        appendRenderOptionFlags(cliArgs, args, false);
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

        let sourceArgs: string[];
        let cleanupSceneFile = '';
        if (typeof args.scene_file === 'string' && args.scene_file.trim().length > 0) {
          sourceArgs = ['--scene', safeWorkspaceInputPath(args.scene_file, new Set(['.axmscene', '.json']), 'scene_file')];
        } else if (args.scene && typeof args.scene === 'object' && !Array.isArray(args.scene)) {
          const clone = JSON.parse(JSON.stringify(args.scene)) as Record<string, unknown>;
          sanitizeSceneExternalRefs(clone);
          cleanupSceneFile = safeOutputPath(`export_tmp_${Date.now()}.axmscene`, 'export_tmp.axmscene', '.axmscene');
          fs.writeFileSync(cleanupSceneFile, JSON.stringify(clone), 'utf-8');
          sourceArgs = ['--scene', cleanupSceneFile];
        } else {
          sourceArgs = [...buildSourceArgs(args), '--ground', '--topology'];
        }

        try {
          const cliArgs = [...sourceArgs, flag, outPath];
          const result = await runCli(cliArgs);
          return res.json({
            ...result,
            format: format.toUpperCase(),
            download_url: `/api/outputs/${path.basename(outPath)}`,
          });
        } finally {
          if (cleanupSceneFile && fs.existsSync(cleanupSceneFile)) {
            try { fs.unlinkSync(cleanupSceneFile); } catch { /* ignore */ }
          }
        }
      }

      if (tool === 'axm_render_video') {
        const outPath = safeOutputPath(args.output, 'anim_verify.mp4', '.mp4');
        const isMovie = typeof args.preset === 'string' && args.preset.trim().toLowerCase() === 'movie';
        const width = clampInt(args.width, isMovie ? 1920 : 320, 128, 1920);
        const height = clampInt(args.height, isMovie ? 1080 : 180, 96, 1080);
        const frames = clampInt(args.frames, 24, 6, 240);
        const fps = clampInt(args.fps, isMovie ? 60 : 24, 10, 60);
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
        appendRenderOptionFlags(cliArgs, args);
        const result = await runCli(cliArgs, 240_000);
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
          let stlOut: string | null = null;
          if (typeof args.stl_output === 'string' && args.stl_output.trim().length > 0) {
            stlOut = safeOutputPath(args.stl_output, `${path.basename(sceneFile, path.extname(sceneFile))}.stl`, '.stl');
            cliArgs.push('--export-stl', stlOut);
          }
          let objOut: string | null = null;
          if (typeof args.obj_output === 'string' && args.obj_output.trim().length > 0) {
            objOut = safeOutputPath(args.obj_output, `${path.basename(sceneFile, path.extname(sceneFile))}.obj`, '.obj');
            cliArgs.push('--export-obj', objOut);
          }
          let kinetaOut: string | null = null;
          if (typeof args.kineta_output === 'string' && args.kineta_output.trim().length > 0) {
            kinetaOut = safeOutputPath(args.kineta_output, `${path.basename(sceneFile, path.extname(sceneFile))}.kineta.json`, '.kineta.json');
            cliArgs.push('--export-kineta', kinetaOut);
          }
          appendRenderOptionFlags(cliArgs, args);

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
              ...(stlOut ? { stl_url: `/api/outputs/${path.basename(stlOut)}` } : {}),
              ...(objOut ? { obj_url: `/api/outputs/${path.basename(objOut)}` } : {}),
              ...(kinetaOut ? { kineta_url: `/api/outputs/${path.basename(kinetaOut)}` } : {}),
            });
          } else if (tool === 'axm_render_scene') {
            const outPng = safeOutputPath(args.output, 'scene_render.png', '.png');
            const isMovie = typeof args.preset === 'string' && args.preset.trim().toLowerCase() === 'movie';
            const width = clampInt(args.width, isMovie ? 1920 : 1280, 128, 1920);
            const height = clampInt(args.height, isMovie ? 1080 : 720, 96, 1080);
            const samples = clampInt(args.samples, 16, 1, 64);
            const bounces = clampInt(args.bounces, 4, 1, 8);
            cliArgs.push('--render', outPng, '--width', String(width), '--height', String(height),
              '--samples', String(samples), '--bounces', String(bounces));
            const result = await runCli(cliArgs, 240_000);
            return res.json({
              ...result,
              render_url: `/api/outputs/${path.basename(outPng)}`,
              ...(glbOut ? { glb_url: `/api/outputs/${path.basename(glbOut)}` } : {}),
              ...(stlOut ? { stl_url: `/api/outputs/${path.basename(stlOut)}` } : {}),
              ...(objOut ? { obj_url: `/api/outputs/${path.basename(objOut)}` } : {}),
              ...(kinetaOut ? { kineta_url: `/api/outputs/${path.basename(kinetaOut)}` } : {}),
            });
          } else {
            // axm_render_animated_scene or axm_render_cinema_video
            const outMp4 = safeOutputPath(args.output, tool === 'axm_render_cinema_video' ? 'cinema_v7.mp4' : 'scene_anim.mp4', '.mp4');
            const eventsOut = safeOutputPath(args.events_output, 'cinema_events.json', '.json');
            const isMovie = typeof args.preset === 'string' && args.preset.trim().toLowerCase() === 'movie';
            const width = clampInt(args.width, isMovie ? 1920 : 640, 128, 1920);
            const height = clampInt(args.height, isMovie ? 1080 : 360, 96, 1080);
            const frames = clampInt(args.frames, tool === 'axm_render_cinema_video' ? 60 : 48, 6, 240);
            const fps = clampInt(args.fps, isMovie ? 60 : (tool === 'axm_render_cinema_video' ? 30 : 24), 10, 60);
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
              ...(stlOut ? { stl_url: `/api/outputs/${path.basename(stlOut)}` } : {}),
              ...(objOut ? { obj_url: `/api/outputs/${path.basename(objOut)}` } : {}),
              ...(kinetaOut ? { kineta_url: `/api/outputs/${path.basename(kinetaOut)}` } : {}),
            });
          }
        } finally {
          if (cleanupTempScene && sceneFile && fs.existsSync(sceneFile)) {
            try { fs.unlinkSync(sceneFile); } catch { /* ignore cleanup errors */ }
          }
        }
      }

      if (tool === 'axm_run_script') {
        const scriptPath = safeWorkspaceInputPath(args.script_path ?? args.path, ALLOWED_SCRIPT_EXTS, 'script_path');
        const cliArgs: string[] = ['--axm-script', scriptPath, '--topology'];
        appendRenderOptionFlags(cliArgs, args);

        let exportUrl: string | undefined;
        let exportFmt: string | undefined;
        if (typeof args.export_format === 'string' && args.export_format.trim().length > 0) {
          const fmt = args.export_format.trim().toLowerCase();
          if (!ALLOWED_FORMATS.has(fmt)) {
            throw new Error(`Unsupported export_format "${fmt}". Allowed: glb, stl, obj, kineta`);
          }
          const ext = fmt === 'kineta' ? '.kineta.json' : `.${fmt}`;
          const outPath = safeOutputPath(args.export_output ?? args.output, `script_export${ext}`, ext);
          cliArgs.push(`--export-${fmt}`, outPath);
          exportFmt = fmt.toUpperCase();
          exportUrl = `/api/outputs/${path.basename(outPath)}`;
        }

        let renderUrl: string | undefined;
        if (typeof args.render_output === 'string' && args.render_output.trim().length > 0) {
          const outPng = safeOutputPath(args.render_output, 'script_render.png', '.png');
          const width = clampInt(args.width, 960, 128, 1920);
          const height = clampInt(args.height, 540, 96, 1080);
          const samples = clampInt(args.samples, 8, 1, 64);
          const bounces = clampInt(args.bounces, 4, 1, 8);
          cliArgs.push('--render', outPng, '--width', String(width), '--height', String(height),
            '--samples', String(samples), '--bounces', String(bounces));
          renderUrl = `/api/outputs/${path.basename(outPng)}`;
        }

        const result = await runCli(cliArgs, 240_000);
        return res.json({
          ...result,
          script_path: scriptPath,
          ...(exportUrl ? { format: exportFmt, download_url: exportUrl } : {}),
          ...(renderUrl ? { render_url: renderUrl } : {}),
        });
      }

      return res.status(400).json({ error: `Unknown MCP tool: ${tool}` });
    } catch (err) {
      const msg = err instanceof Error ? err.message : 'MCP execution error';
      return res.status(400).json({ success: false, error: msg });
    }
  });

  console.log('[AXM MCP Server] Registered 13 real v7.0 native tools backed by ./axm-blender-cli.');
}
