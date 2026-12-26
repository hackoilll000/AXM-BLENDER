import * as THREE from 'three';

export interface WebGPUProbeResult {
  available: boolean;
  adapterName: string;
}

interface GpuLikeDevice {
  createShaderModule(desc: { code: string }): unknown;
  createComputePipeline(desc: unknown): unknown;
  createBuffer(desc: { size: number; usage: number; mappedAtCreation?: boolean }): GpuLikeBuffer;
  createBindGroup(desc: unknown): unknown;
  createCommandEncoder(): GpuLikeEncoder;
  queue: { submit(cmds: unknown[]): void };
  destroy?: () => void;
}

interface GpuLikeBuffer {
  size: number;
  getMappedRange(): ArrayBuffer;
  unmap(): void;
  mapAsync(mode: number): Promise<void>;
  destroy(): void;
}

interface GpuLikeEncoder {
  beginComputePass(): {
    setPipeline(p: unknown): void;
    setBindGroup(idx: number, bg: unknown): void;
    dispatchWorkgroups(x: number): void;
    end(): void;
  };
  copyBufferToBuffer(src: GpuLikeBuffer, srcOff: number, dst: GpuLikeBuffer, dstOff: number, size: number): void;
  finish(): unknown;
}

export async function probeWebGPUCompute(): Promise<WebGPUProbeResult> {
  try {
    const nav = typeof navigator !== 'undefined' ? (navigator as unknown as { gpu?: { requestAdapter?: () => Promise<unknown> } }) : null;
    if (!nav?.gpu || typeof nav.gpu.requestAdapter !== 'function') {
      return { available: false, adapterName: 'WebGL2 / OpenMP Fallback' };
    }
    const adapter = (await nav.gpu.requestAdapter()) as { name?: string; info?: { description?: string; architecture?: string } } | null;
    if (!adapter) {
      return { available: false, adapterName: 'WebGL2 / OpenMP Fallback' };
    }
    const name = adapter.info?.description || adapter.name || adapter.info?.architecture || 'WebGPU Compute Adapter';
    return { available: true, adapterName: String(name) };
  } catch {
    return { available: false, adapterName: 'WebGL2 / OpenMP Fallback' };
  }
}

function hashNoise3D(x: number, y: number, z: number): number {
  const s = Math.sin(x * 12.9898 + y * 78.233 + z * 37.719) * 43758.5453;
  return (s - Math.floor(s)) * 2.0 - 1.0;
}

function cpuSmoothNoise3D(x: number, y: number, z: number): number {
  const xi = Math.floor(x);
  const yi = Math.floor(y);
  const zi = Math.floor(z);
  const tx = x - xi;
  const ty = y - yi;
  const tz = z - zi;
  const ux = tx * tx * (3 - 2 * tx);
  const uy = ty * ty * (3 - 2 * ty);
  const uz = tz * tz * (3 - 2 * tz);
  const c000 = hashNoise3D(xi, yi, zi);
  const c100 = hashNoise3D(xi + 1, yi, zi);
  const c010 = hashNoise3D(xi, yi + 1, zi);
  const c110 = hashNoise3D(xi + 1, yi + 1, zi);
  const c001 = hashNoise3D(xi, yi, zi + 1);
  const c101 = hashNoise3D(xi + 1, yi, zi + 1);
  const c011 = hashNoise3D(xi, yi + 1, zi + 1);
  const c111 = hashNoise3D(xi + 1, yi + 1, zi + 1);
  const x00 = c000 + (c100 - c000) * ux;
  const x10 = c010 + (c110 - c010) * ux;
  const x01 = c001 + (c101 - c001) * ux;
  const x11 = c011 + (c111 - c011) * ux;
  const y0 = x00 + (x10 - x00) * uy;
  const y1 = x01 + (x11 - x01) * uy;
  return y0 + (y1 - y0) * uz;
}

const WGSL_DISPLACE_SHADER = /* wgsl */ `
struct Params {
  count : u32,
  amplitude : f32,
  frequency : f32,
  seed : f32,
};

@group(0) @binding(0) var<uniform> params : Params;
@group(0) @binding(1) var<storage, read_write> positions : array<f32>;
@group(0) @binding(2) var<storage, read> normals : array<f32>;

fn hash3(p : vec3<f32>) -> f32 {
  let d = dot(p, vec3<f32>(12.9898, 78.233, 37.719));
  return fract(sin(d) * 43758.5453) * 2.0 - 1.0;
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid : vec3<u32>) {
  let i = gid.x;
  if (i >= params.count) { return; }
  let base = i * 3u;
  let px = positions[base];
  let py = positions[base + 1u];
  let pz = positions[base + 2u];
  let nx = normals[base];
  let ny = normals[base + 1u];
  let nz = normals[base + 2u];
  let q = vec3<f32>(px, py, pz) * params.frequency + vec3<f32>(params.seed);
  let disp = (sin(q.x * 1.7 + cos(q.y * 2.1)) * cos(q.z * 1.9) + hash3(floor(q * 2.0)) * 0.35) * params.amplitude;
  positions[base] = px + nx * disp;
  positions[base + 1u] = py + ny * disp;
  positions[base + 2u] = pz + nz * disp;
}
`;

export async function applyWebGPUDisplacement(
  geometry: THREE.BufferGeometry,
  amplitude = 0.08,
  frequency = 2.4,
  seed = 1.0,
): Promise<'webgpu' | 'cpu'> {
  const posAttr = geometry.getAttribute('position') as THREE.BufferAttribute | undefined;
  if (!posAttr) return 'cpu';
  if (!geometry.getAttribute('normal')) {
    geometry.computeVertexNormals();
  }
  const normAttr = geometry.getAttribute('normal') as THREE.BufferAttribute;
  const posArray = posAttr.array as Float32Array;
  const normArray = normAttr.array as Float32Array;
  const count = posAttr.count;

  try {
    const gpu = (navigator as unknown as { gpu?: { requestAdapter?: () => Promise<{ requestDevice?: () => Promise<GpuLikeDevice> }> } }).gpu;
    const gpuUsage = (globalThis as unknown as { GPUBufferUsage?: Record<string, number>; GPUMapMode?: Record<string, number> }).GPUBufferUsage;
    const gpuMapMode = (globalThis as unknown as { GPUMapMode?: Record<string, number> }).GPUMapMode;
    const adapter = gpu?.requestAdapter ? await gpu.requestAdapter() : null;
    const device = adapter?.requestDevice ? await adapter.requestDevice() : null;

    if (device && gpuUsage && gpuMapMode) {
      const byteLen = posArray.byteLength;
      const paramBuf = device.createBuffer({
        size: 16,
        usage: gpuUsage.UNIFORM | gpuUsage.COPY_DST,
        mappedAtCreation: true,
      });
      const paramView = new DataView(paramBuf.getMappedRange());
      paramView.setUint32(0, count, true);
      paramView.setFloat32(4, amplitude, true);
      paramView.setFloat32(8, frequency, true);
      paramView.setFloat32(12, seed, true);
      paramBuf.unmap();

      const posBuf = device.createBuffer({
        size: byteLen,
        usage: gpuUsage.STORAGE | gpuUsage.COPY_SRC,
        mappedAtCreation: true,
      });
      new Float32Array(posBuf.getMappedRange()).set(posArray);
      posBuf.unmap();

      const normBuf = device.createBuffer({
        size: byteLen,
        usage: gpuUsage.STORAGE,
        mappedAtCreation: true,
      });
      new Float32Array(normBuf.getMappedRange()).set(normArray);
      normBuf.unmap();

      const readBuf = device.createBuffer({
        size: byteLen,
        usage: gpuUsage.MAP_READ | gpuUsage.COPY_DST,
      });

      const module = device.createShaderModule({ code: WGSL_DISPLACE_SHADER });
      const pipeline = device.createComputePipeline({
        layout: 'auto',
        compute: { module, entryPoint: 'main' },
      }) as { getBindGroupLayout?: (i: number) => unknown };

      if (typeof pipeline.getBindGroupLayout === 'function') {
        const bindGroup = device.createBindGroup({
          layout: pipeline.getBindGroupLayout(0),
          entries: [
            { binding: 0, resource: { buffer: paramBuf } },
            { binding: 1, resource: { buffer: posBuf } },
            { binding: 2, resource: { buffer: normBuf } },
          ],
        });

        const encoder = device.createCommandEncoder();
        const pass = encoder.beginComputePass();
        pass.setPipeline(pipeline);
        pass.setBindGroup(0, bindGroup);
        pass.dispatchWorkgroups(Math.ceil(count / 64));
        pass.end();
        encoder.copyBufferToBuffer(posBuf, 0, readBuf, 0, byteLen);
        device.queue.submit([encoder.finish()]);

        await readBuf.mapAsync(gpuMapMode.READ);
        posArray.set(new Float32Array(readBuf.getMappedRange()));
        readBuf.unmap();

        paramBuf.destroy();
        posBuf.destroy();
        normBuf.destroy();
        readBuf.destroy();
        device.destroy?.();

        posAttr.needsUpdate = true;
        geometry.computeVertexNormals();
        geometry.computeBoundingSphere();
        return 'webgpu';
      }
      device.destroy?.();
    }
  } catch {
    // Graceful CPU fallback when WebGPU compute is unavailable
  }

  for (let i = 0; i < count; i++) {
    const idx = i * 3;
    const px = posArray[idx];
    const py = posArray[idx + 1];
    const pz = posArray[idx + 2];
    const disp =
      cpuSmoothNoise3D(px * frequency + seed, py * frequency + seed, pz * frequency + seed) * amplitude;
    posArray[idx] = px + normArray[idx] * disp;
    posArray[idx + 1] = py + normArray[idx + 1] * disp;
    posArray[idx + 2] = pz + normArray[idx + 2] * disp;
  }
  posAttr.needsUpdate = true;
  geometry.computeVertexNormals();
  geometry.computeBoundingSphere();
  return 'cpu';
}
