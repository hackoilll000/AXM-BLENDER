import React from 'react';
import { GitBranch } from 'lucide-react';
import { ShaderGraphConfig } from '../types/studio';

interface ShaderGraphPanelProps {
  config: ShaderGraphConfig;
  onChange: (next: ShaderGraphConfig) => void;
}

function hexToRgbTuple(hex: string): [number, number, number] {
  const c = hex.replace('#', '');
  const n = Number.parseInt(c.length === 3 ? c.replace(/(.)/g, '$1$1') : c, 16);
  if (!Number.isFinite(n)) return [0.5, 0.5, 0.5];
  return [
    Number((((n >> 16) & 255) / 255).toFixed(3)),
    Number((((n >> 8) & 255) / 255).toFixed(3)),
    Number(((n & 255) / 255).toFixed(3)),
  ];
}

export function serializeShaderGraphJson(cfg?: ShaderGraphConfig): string | undefined {
  if (!cfg || !cfg.enabled) return undefined;
  return JSON.stringify({
    nodes: [
      { type: 'mapping', scale: 1.0 },
      { type: cfg.generator, scale: cfg.scale },
      {
        type: 'colorramp',
        color_a: hexToRgbTuple(cfg.colorA),
        color_b: hexToRgbTuple(cfg.colorB),
      },
      {
        type: 'principled_bsdf',
        use_color_output: true,
        roughness_from_fac: cfg.roughnessFromFac,
        rough_min: 0.1,
        rough_max: 0.78,
      },
    ],
  });
}

export const ShaderGraphPanel: React.FC<ShaderGraphPanelProps> = ({ config, onChange }) => {
  return (
    <div className="space-y-2 pt-2 border-t border-[#262b36]">
      <div className="flex items-center justify-between">
        <span className="text-xs font-semibold text-slate-300 flex items-center gap-1.5">
          <GitBranch className="w-3.5 h-3.5 text-cyan-400" /> Shader Nodes
        </span>
        <label className="flex items-center gap-1 text-[11px] text-slate-400 cursor-pointer">
          <input
            type="checkbox"
            checked={config.enabled}
            onChange={(e) => onChange({ ...config, enabled: e.target.checked })}
            className="accent-cyan-400"
          />
          Active
        </label>
      </div>

      {config.enabled && (
        <div className="bg-[#0f1115] border border-[#262b36] rounded p-2 space-y-2 text-[11px]">
          <div className="flex items-center justify-between text-[10px] font-mono text-slate-500">
            <span>Mapping</span><span>-&gt;</span><span className="text-cyan-300 uppercase">{config.generator}</span><span>-&gt;</span><span>Ramp</span><span>-&gt;</span><span>BSDF</span>
          </div>

          <div className="grid grid-cols-2 gap-1.5">
            <label className="space-y-0.5">
              <span className="text-[10px] text-slate-400">Pattern Node</span>
              <select
                value={config.generator}
                onChange={(e) => onChange({ ...config, generator: e.target.value as ShaderGraphConfig['generator'] })}
                className="w-full bg-[#161920] border border-[#262b36] rounded px-1.5 py-1 text-[11px] text-slate-200 outline-none"
              >
                <option value="noise">Noise</option>
                <option value="voronoi">Voronoi</option>
                <option value="wave">Wave</option>
                <option value="checker">Checker</option>
                <option value="gradient">Gradient</option>
              </select>
            </label>
            <label className="space-y-0.5">
              <span className="text-[10px] text-slate-400">Scale ({config.scale.toFixed(1)})</span>
              <input
                type="range"
                min={0.5}
                max={10.0}
                step={0.5}
                value={config.scale}
                onChange={(e) => onChange({ ...config, scale: Number(e.target.value) })}
                className="w-full accent-cyan-400 cursor-pointer mt-1.5"
              />
            </label>
          </div>

          <div className="flex items-center justify-between gap-2">
            <label className="flex items-center gap-1.5 text-[10px] text-slate-400">
              <span>Stop A</span>
              <input
                type="color"
                value={config.colorA}
                onChange={(e) => onChange({ ...config, colorA: e.target.value })}
                className="w-5 h-5 bg-transparent border-0 cursor-pointer"
              />
            </label>
            <label className="flex items-center gap-1.5 text-[10px] text-slate-400">
              <span>Stop B</span>
              <input
                type="color"
                value={config.colorB}
                onChange={(e) => onChange({ ...config, colorB: e.target.value })}
                className="w-5 h-5 bg-transparent border-0 cursor-pointer"
              />
            </label>
            <label className="flex items-center gap-1 text-[10px] text-slate-400 cursor-pointer">
              <input
                type="checkbox"
                checked={config.roughnessFromFac}
                onChange={(e) => onChange({ ...config, roughnessFromFac: e.target.checked })}
                className="accent-cyan-400"
              />
              Rough
            </label>
          </div>
        </div>
      )}
    </div>
  );
};
