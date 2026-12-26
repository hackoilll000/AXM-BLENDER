/**
 * AXM-BLENDER Model Context Protocol (MCP) Server (`mcp/axm_mcp.ts`)
 * Zero-fake-code server: every tool invokes the compiled native binary
 * (`./axm-blender-cli`) via child_process.execFile (no shell) and returns
 * real computed geometry, topology reports, and verified files on disk.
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

const BINARY_PATH = path.resolve(process.cwd(), 'axm-blender-cli');
const OUTPUTS_DIR = path.resolve(process.cwd(), 'outputs');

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
  if (dsl.startsWith('--')) {
    throw new Error('Invalid DSL expression');
  }
  if (dsl.includes('\0')) {
    throw new Error('Invalid character in DSL expression');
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

async function runCli(cliArgs: string[], timeoutMs = 120_000): Promise<Record<string, unknown>> {
  if (!fs.existsSync(BINARY_PATH)) {
    throw new Error('Native binary axm-blender-cli not found in project root');
  }
  const { stdout } = await execFileAsync(BINARY_PATH, cliArgs, {
    cwd: process.cwd(),
    timeout: timeoutMs,
    maxBuffer: 8 * 1024 * 1024,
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
  { name: 'axm_pipe_model', description: 'Evaluate a Forma-style declarative Pipe DSL expression with bevel, shell, extrude, revolve, sweep, subdivide, mirror, and booleans.' },
  { name: 'axm_check_topology', description: 'Run real half-edge / edge-hash manifold, watertight, winding, and Euler characteristic validation.' },
  { name: 'axm_render_preview', description: 'Render a real 2x2 CPU path-traced studio preview PNG (Front, Side, Top, Isometric).' },
  { name: 'axm_render_thumbnail', description: 'Render a real 2D+3D hybrid thumbnail PNG for youtube, shorts, square, or hd presets.' },
  { name: 'axm_export_model', description: 'Export real verified binary GLB (glTF 2.0), binary STL, Wavefront OBJ+MTL, or KINETA v1.0 JSON.' },
  { name: 'axm_render_video', description: 'Render a real orbiting H.264 yuv420p MP4 video via native path tracer and ffmpeg.' },
  { name: 'axm_render_scene', description: 'Load a multi-object .axmscene JSON graph with procedural PBR textures, custom lights, and TLAS/BLAS path tracing to render a denoised PNG, 2x2 preview, collision report, and multi-material GLB.' },
  { name: 'axm_render_animated_scene', description: 'Evaluate a hierarchical keyframe-animated multi-object scene, run collision checks, export animated GLB, and render an H.264 MP4 video.' },
];

export function registerAxmMcpServer(app: express.Express) {
  app.get('/api/mcp/tools', (_req, res) => {
    res.json({ success: true, engine: 'axm-blender-cli', tools: MCP_TOOLS });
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

      if (tool === 'axm_render_scene' || tool === 'axm_render_animated_scene') {
        const sceneObj = args.scene;
        if (!sceneObj || typeof sceneObj !== 'object' || Array.isArray(sceneObj)) {
          return res.status(400).json({ error: 'Parameter "scene" must be a valid JSON object matching the .axmscene schema' });
        }
        const serialized = JSON.stringify(sceneObj);
        if (serialized.length > 200_000) {
          return res.status(400).json({ error: 'Scene JSON exceeds 200 KB limit' });
        }
        const sceneFile = safeOutputPath(args.scene_name, `scene_${Date.now()}.axmscene`, '.axmscene');
        fs.writeFileSync(sceneFile, serialized, 'utf-8');

        try {
          const cliArgs: string[] = ['--scene', sceneFile];
          if (args.check_collisions !== false) cliArgs.push('--check-collisions');

          let glbOut: string | null = null;
          if (args.export_glb !== false) {
            glbOut = safeOutputPath(args.glb_output, `${path.basename(sceneFile, '.axmscene')}.glb`, '.glb');
            cliArgs.push('--export-glb', glbOut);
          }

          if (tool === 'axm_render_scene') {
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
            const outMp4 = safeOutputPath(args.output, 'scene_anim.mp4', '.mp4');
            const width = clampInt(args.width, 640, 128, 1280);
            const height = clampInt(args.height, 360, 96, 720);
            const frames = clampInt(args.frames, 48, 6, 240);
            const fps = clampInt(args.fps, 24, 10, 60);
            const samples = clampInt(args.samples, 4, 1, 16);
            const bounces = clampInt(args.bounces, 4, 1, 6);
            cliArgs.push('--render-video', outMp4, '--width', String(width), '--height', String(height),
              '--frames', String(frames), '--fps', String(fps), '--samples', String(samples), '--bounces', String(bounces));
            const result = await runCli(cliArgs, 300_000);
            return res.json({
              ...result,
              video_url: `/api/outputs/${path.basename(outMp4)}`,
              ...(glbOut ? { glb_url: `/api/outputs/${path.basename(glbOut)}` } : {}),
            });
          }
        } finally {
          if (fs.existsSync(sceneFile)) {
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

  console.log('[AXM MCP Server] Registered 9 real native tools backed by ./axm-blender-cli.');
}
