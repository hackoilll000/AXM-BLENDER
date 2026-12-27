import React, { useState } from 'react';
import { ArrowDown, ArrowUp, Layers3, Play, Plus, Trash2 } from 'lucide-react';
import { ModifierItem, ModifierKind, StudioObject } from '../types/studio';

interface ModifierStackPanelProps {
  object: StudioObject;
  onUpdateModifiers: (mods: ModifierItem[], compiledDsl: string) => void;
  onPreviewDsl: (dsl: string) => void;
  busy: boolean;
}

const MOD_META: Record<ModifierKind, { label: string; def: number; min: number; max: number; step: number }> = {
  bevel: { label: 'Bevel', def: 0.16, min: 0.02, max: 1.5, step: 0.02 },
  solidify: { label: 'Solidify', def: 0.15, min: 0.02, max: 1.2, step: 0.02 },
  decimate: { label: 'Decimate', def: 0.5, min: 0.1, max: 0.95, step: 0.05 },
  voxel_remesh: { label: 'Voxel Remesh', def: 20, min: 10, max: 48, step: 2 },
  lattice_twist: { label: 'Lattice Twist', def: 60, min: -180, max: 180, step: 5 },
  lattice_bend: { label: 'Lattice Bend', def: 35, min: -120, max: 120, step: 5 },
  lattice_taper: { label: 'Lattice Taper', def: 0.6, min: 0.15, max: 1.8, step: 0.05 },
  extrude_top: { label: 'Extrude Top', def: 0.8, min: -1.5, max: 3.0, step: 0.1 },
  weighted_normals: { label: 'Weighted Normals', def: 1, min: 1, max: 1, step: 1 },
  uv_pack: { label: 'UV Atlas Pack', def: 0.02, min: 0.0, max: 0.08, step: 0.01 },
};

export function compileModifierDsl(baseDsl: string, mods: ModifierItem[]): string {
  const parts = [baseDsl.split('|>')[0].trim()];
  for (const m of mods) {
    if (!m.enabled) continue;
    if (m.type === 'bevel') parts.push(`bevel(${m.param.toFixed(2)}, 2, edges(all))`);
    else if (m.type === 'weighted_normals') parts.push('weighted_normals()');
    else if (m.type === 'extrude_top') parts.push(`extrude_top(${m.param.toFixed(2)}, 0.82)`);
    else if (m.type === 'voxel_remesh') parts.push(`voxel_remesh(${Math.round(m.param)})`);
    else parts.push(`${m.type}(${m.param.toFixed(2)})`);
  }
  return parts.join(' |> ');
}

export const ModifierStackPanel: React.FC<ModifierStackPanelProps> = ({
  object,
  onUpdateModifiers,
  onPreviewDsl,
  busy,
}) => {
  const [nextKind, setNextKind] = useState<ModifierKind>('lattice_twist');
  const mods = object.modifiers || [];
  const baseDsl = object.baseDsl || object.dsl.split('|>')[0].trim();

  const commit = (next: ModifierItem[]) => {
    const compiled = compileModifierDsl(baseDsl, next);
    onUpdateModifiers(next, compiled);
  };

  const addMod = () => {
    const meta = MOD_META[nextKind];
    commit([...mods, { id: `mod_${Date.now()}`, type: nextKind, param: meta.def, enabled: true }]);
  };

  const move = (idx: number, dir: -1 | 1) => {
    const target = idx + dir;
    if (target < 0 || target >= mods.length) return;
    const copy = [...mods];
    [copy[idx], copy[target]] = [copy[target], copy[idx]];
    commit(copy);
  };

  return (
    <div className="space-y-2 pt-2 border-t border-[#262b36]">
      <div className="flex items-center justify-between">
        <span className="text-xs font-semibold text-slate-300 flex items-center gap-1.5">
          <Layers3 className="w-3.5 h-3.5 text-[#e87d0d]" /> Modifier Stack
        </span>
        <span className="text-[10px] font-mono text-slate-500">{mods.length}</span>
      </div>

      <div className="flex gap-1">
        <select
          value={nextKind}
          onChange={(e) => setNextKind(e.target.value as ModifierKind)}
          className="flex-1 min-w-0 bg-[#0f1115] border border-[#262b36] rounded px-1.5 py-1 text-[11px] text-slate-200 outline-none"
        >
          {(Object.keys(MOD_META) as ModifierKind[]).map((k) => (
            <option key={k} value={k}>{MOD_META[k].label}</option>
          ))}
        </select>
        <button
          onClick={addMod}
          className="px-2 py-1 bg-[#232834] hover:bg-[#2d3342] border border-[#343b4d] rounded text-[11px] text-slate-100 flex items-center gap-0.5 cursor-pointer shrink-0"
        >
          <Plus className="w-3 h-3" /> Add
        </button>
      </div>

      <div className="space-y-1.5">
        {mods.map((m, idx) => {
          const meta = MOD_META[m.type];
          return (
            <div key={m.id} className="bg-[#0f1115] border border-[#262b36] rounded p-2 space-y-1">
              <div className="flex items-center justify-between gap-1 text-[11px]">
                <label className="flex items-center gap-1.5 text-slate-200 cursor-pointer truncate">
                  <input
                    type="checkbox"
                    checked={m.enabled}
                    onChange={(e) => commit(mods.map((it) => it.id === m.id ? { ...it, enabled: e.target.checked } : it))}
                    className="accent-[#e87d0d]"
                  />
                  <span className="truncate">{meta.label}</span>
                </label>
                <div className="flex items-center gap-0.5 shrink-0">
                  <button onClick={() => move(idx, -1)} className="p-0.5 text-slate-500 hover:text-white cursor-pointer"><ArrowUp className="w-3 h-3" /></button>
                  <button onClick={() => move(idx, 1)} className="p-0.5 text-slate-500 hover:text-white cursor-pointer"><ArrowDown className="w-3 h-3" /></button>
                  <button onClick={() => commit(mods.filter((it) => it.id !== m.id))} className="p-0.5 text-slate-500 hover:text-red-400 cursor-pointer"><Trash2 className="w-3 h-3" /></button>
                </div>
              </div>
              {m.type !== 'weighted_normals' && (
                <div className="flex items-center gap-2">
                  <input
                    type="range"
                    min={meta.min}
                    max={meta.max}
                    step={meta.step}
                    value={m.param}
                    onChange={(e) => commit(mods.map((it) => it.id === m.id ? { ...it, param: Number(e.target.value) } : it))}
                    className="flex-1 accent-[#e87d0d] cursor-pointer"
                  />
                  <span className="text-[10px] font-mono tabular-nums text-slate-400 w-10 text-right">{m.param.toFixed(m.type === 'voxel_remesh' ? 0 : 2)}</span>
                </div>
              )}
            </div>
          );
        })}
      </div>

      {mods.length > 0 && (
        <button
          onClick={() => onPreviewDsl(compileModifierDsl(baseDsl, mods))}
          disabled={busy}
          className="w-full py-1 bg-[#232834] hover:bg-[#2d3342] border border-[#343b4d] disabled:opacity-40 rounded text-[11px] font-medium text-slate-100 flex items-center justify-center gap-1 cursor-pointer"
        >
          <Play className="w-3 h-3 text-[#e87d0d]" /> Build Modified GLB
        </button>
      )}
    </div>
  );
};
