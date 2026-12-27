import React, { useMemo, useState } from 'react';
import { Eye, EyeOff, Layers, Lock, Plus, Search, Trash2, Unlock } from 'lucide-react';
import { PrimitiveKind, StudioObject } from '../types/studio';

interface OutlinerPanelProps {
  objects: StudioObject[];
  selectedId: string | null;
  activeGlbUrl: string | null;
  onSelect: (id: string) => void;
  onAdd: (kind: PrimitiveKind) => void;
  onDelete: (id: string) => void;
  onToggleVisible: (id: string) => void;
  onToggleLocked: (id: string) => void;
}

const PRIMITIVE_BTNS: Array<{ kind: PrimitiveKind; label: string }> = [
  { kind: 'box', label: 'Box' },
  { kind: 'sphere', label: 'Sphere' },
  { kind: 'torus', label: 'Torus' },
  { kind: 'cylinder', label: 'Cyl' },
  { kind: 'cone', label: 'Cone' },
  { kind: 'screw', label: 'Helix' },
  { kind: 'bezier_tube', label: 'Bezier' },
];

export const OutlinerPanel: React.FC<OutlinerPanelProps> = ({
  objects,
  selectedId,
  activeGlbUrl,
  onSelect,
  onAdd,
  onDelete,
  onToggleVisible,
  onToggleLocked,
}) => {
  const [query, setQuery] = useState('');

  const grouped = useMemo(() => {
    const q = query.trim().toLowerCase();
    const filtered = q
      ? objects.filter((o) => o.name.toLowerCase().includes(q) || (o.collection || 'Scene').toLowerCase().includes(q))
      : objects;
    const map = new Map<string, StudioObject[]>();
    for (const o of filtered) {
      const col = o.collection || 'Scene Collection';
      const arr = map.get(col) || [];
      arr.push(o);
      map.set(col, arr);
    }
    return Array.from(map.entries());
  }, [objects, query]);

  return (
    <div className="p-4 border-b border-[#262b36] space-y-2.5">
      <div className="flex items-center justify-between">
        <span className="text-xs font-semibold text-slate-300 flex items-center gap-1.5">
          <Layers className="w-3.5 h-3.5 text-[#e87d0d]" /> Outliner
        </span>
        <span className="text-[11px] font-mono tabular-nums text-slate-400">{objects.length} meshes</span>
      </div>

      <div className="relative">
        <Search className="w-3 h-3 text-slate-500 absolute left-2 top-1/2 -translate-y-1/2 pointer-events-none" />
        <input
          type="text"
          value={query}
          onChange={(e) => setQuery(e.target.value)}
          placeholder="Filter objects or collections..."
          className="w-full bg-[#0f1115] border border-[#262b36] focus:border-[#e87d0d] outline-none rounded pl-6 pr-2 py-1 text-[11px] text-slate-200"
        />
      </div>

      <div className="flex flex-wrap gap-1">
        {PRIMITIVE_BTNS.map(({ kind, label }) => (
          <button
            key={kind}
            onClick={() => onAdd(kind)}
            className="px-1.5 py-0.5 bg-[#0f1115] hover:bg-[#1f2430] border border-[#262b36] rounded text-[10px] text-slate-300 flex items-center gap-0.5 cursor-pointer"
          >
            <Plus className="w-2.5 h-2.5 text-[#e87d0d]" /> {label}
          </button>
        ))}
      </div>

      <div className="space-y-1.5 max-h-44 overflow-y-auto">
        {grouped.map(([colName, items]) => (
          <div key={colName} className="space-y-0.5">
            <div className="text-[10px] font-mono uppercase tracking-wider text-slate-500 px-1">
              {colName} ({items.length})
            </div>
            {items.map((o) => {
              const isVis = o.visible !== false;
              const isLock = o.locked === true;
              const isSel = selectedId === o.id && !activeGlbUrl;
              return (
                <div
                  key={o.id}
                  onClick={() => onSelect(o.id)}
                  className={`flex items-center justify-between px-2 py-1 rounded text-xs cursor-pointer transition-colors ${
                    isSel
                      ? 'bg-[#262b36] text-white font-medium'
                      : 'text-slate-400 hover:bg-[#1d212b] hover:text-slate-200'
                  }`}
                >
                  <span className={`truncate pr-1 ${isVis ? '' : 'opacity-45 line-through'}`}>{o.name}</span>
                  <div className="flex items-center gap-0.5 shrink-0">
                    <button
                      onClick={(e) => { e.stopPropagation(); onToggleVisible(o.id); }}
                      className="p-0.5 text-slate-500 hover:text-slate-200 cursor-pointer"
                      title={isVis ? 'Hide object' : 'Show object'}
                    >
                      {isVis ? <Eye className="w-3 h-3" /> : <EyeOff className="w-3 h-3" />}
                    </button>
                    <button
                      onClick={(e) => { e.stopPropagation(); onToggleLocked(o.id); }}
                      className="p-0.5 text-slate-500 hover:text-amber-400 cursor-pointer"
                      title={isLock ? 'Unlock object' : 'Lock object'}
                    >
                      {isLock ? <Lock className="w-3 h-3 text-amber-400" /> : <Unlock className="w-3 h-3" />}
                    </button>
                    <button
                      onClick={(e) => { e.stopPropagation(); onDelete(o.id); }}
                      className="p-0.5 text-slate-500 hover:text-red-400 cursor-pointer"
                      aria-label={`Delete ${o.name}`}
                    >
                      <Trash2 className="w-3 h-3" />
                    </button>
                  </div>
                </div>
              );
            })}
          </div>
        ))}
        {grouped.length === 0 && (
          <div className="text-[11px] text-slate-500 text-center py-2">No matching objects</div>
        )}
      </div>
    </div>
  );
};
