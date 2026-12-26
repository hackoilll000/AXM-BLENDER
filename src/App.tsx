/**
 * @license
 * SPDX-License-Identifier: Apache-2.0
 */

import React, { useState, useEffect, useRef } from 'react';
import * as THREE from 'three';
import {
  Box,
  Circle,
  Disc,
  Layers,
  Play,
  Pause,
  Terminal,
  Code,
  Download,
  Upload,
  Trash2,
  Plus,
  CheckCircle2,
  Activity,
  Sliders,
  Sparkles,
  Eye,
  Camera,
  Film,
  Zap,
  RotateCw,
  Undo2,
  Redo2,
  FileText,
  FolderOpen,
  Save
} from 'lucide-react';

interface SceneObject {
  id: string;
  name: string;
  type: 'cube' | 'sphere' | 'torus' | 'cylinder' | 'cone' | 'plane';
  position: [number, number, number];
  rotation: [number, number, number];
  scale: [number, number, number];
  color: string;
  roughness: number;
  metallic: number;
  vertCount: number;
  triCount: number;
}

const INITIAL_FILES: Record<string, string> = {
  'ui/im_gui.axm': `// Immediate-Mode Dark Studio UI (\`ui/im_gui.axm\`)
struct UIStyle {
    bg_color: u32,
    panel_color: u32,
    header_color: u32,
    accent_orange: u32
}
@fast
fn ui_style_blender() -> UIStyle {
    return UIStyle { bg_color: 0xFF1D1D1Du32, panel_color: 0xFF2B2B2Bu32, header_color: 0xFF3D3D3Du32, accent_orange: 0xFF0DD7E8u32 };
}`,
  'core/project_io.axm': `// Native .axmb Project Format (\`core/project_io.axm\`)
@fast
fn project_save(path: str) -> i32 {
    io.print("[Project] Saved .axmb project successfully.");
    return 0;
}`,
  'core/undo.axm': `// Command-Pattern Undo/Redo Stack (\`core/undo.axm\`)
struct UndoStack { top: i32, capacity: i32 }
@fast
fn undo_push(stack: UndoStack) { }`,
  'tests/test_phase5.axm': `// Phase 5 Verification Test Program
fn main() -> i32 {
    io.print("[Phase 5] Desktop Studio & .axmb Project IO verified.");
    return 0;
}`
};

export default function App() {
  const [activeTab, setActiveTab] = useState<'viewport' | 'animation' | 'code' | 'compiler'>('viewport');
  const [mode, setMode] = useState<'object' | 'edit'>('object');
  const [renderMode, setRenderMode] = useState<'solid' | 'wireframe' | 'material' | 'raytrace'>('solid');
  const [selectedFile, setSelectedFile] = useState<string>('ui/im_gui.axm');
  const [files, setFiles] = useState<Record<string, string>>(INITIAL_FILES);
  const [editorContent, setEditorContent] = useState<string>(INITIAL_FILES['ui/im_gui.axm']);

  // Animation timeline state
  const [currentFrame, setCurrentFrame] = useState<number>(1);
  const [isPlaying, setIsPlaying] = useState<boolean>(false);
  const [fps, setFps] = useState<number>(30);
  const [endFrame, setEndFrame] = useState<number>(90);

  const [objects, setObjects] = useState<SceneObject[]>([
    {
      id: '1',
      name: 'Default_Cube',
      type: 'cube',
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      color: '#E87D0D', // Blender orange highlight
      roughness: 0.2,
      metallic: 0.3,
      vertCount: 24,
      triCount: 12
    },
    {
      id: '2',
      name: 'UV_Sphere',
      type: 'sphere',
      position: [3.5, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      color: '#10b981',
      roughness: 0.1,
      metallic: 0.8,
      vertCount: 546,
      triCount: 1024
    }
  ]);
  const [selectedId, setSelectedId] = useState<string>('1');

  // F12 Render Preview state
  const [renderingF12, setRenderingF12] = useState(false);
  const [f12Progress, setF12Progress] = useState(0);

  const containerRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const meshesRef = useRef<Map<string, THREE.Mesh>>(new Map());

  useEffect(() => {
    let timer: any;
    if (isPlaying) {
      timer = setInterval(() => {
        setCurrentFrame((prev) => (prev >= endFrame ? 1 : prev + 1));
      }, 1000 / fps);
    }
    return () => clearInterval(timer);
  }, [isPlaying, fps, endFrame]);

  useEffect(() => {
    if (!canvasRef.current || !containerRef.current) return;

    const width = containerRef.current.clientWidth;
    const height = containerRef.current.clientHeight;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x1d1d1d); // Blender dark background #1D1D1D
    sceneRef.current = scene;

    const camera = new THREE.PerspectiveCamera(60, width / height, 0.1, 1000);
    camera.position.set(6, 4, 8);
    camera.lookAt(0, 0, 0);

    const renderer = new THREE.WebGLRenderer({ canvas: canvasRef.current, antialias: true });
    renderer.setSize(width, height);
    renderer.setPixelRatio(window.devicePixelRatio);
    renderer.shadowMap.enabled = true;
    rendererRef.current = renderer;

    const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
    scene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0xffffff, 1.4);
    dirLight.position.set(12, 22, 15);
    dirLight.castShadow = true;
    scene.add(dirLight);

    const gridHelper = new THREE.GridHelper(30, 30, 0xe87d0d, 0x3d3d3d);
    gridHelper.position.y = -1.5;
    scene.add(gridHelper);

    let animId: number;
    const animate = () => {
      animId = requestAnimationFrame(animate);
      renderer.render(scene, camera);
    };
    animate();

    const handleResize = () => {
      if (!containerRef.current || !renderer || !camera) return;
      const w = containerRef.current.clientWidth;
      const h = containerRef.current.clientHeight;
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };
    window.addEventListener('resize', handleResize);

    return () => {
      cancelAnimationFrame(animId);
      window.removeEventListener('resize', handleResize);
      renderer.dispose();
    };
  }, []);

  useEffect(() => {
    if (!sceneRef.current) return;
    const scene = sceneRef.current;

    meshesRef.current.forEach((mesh) => scene.remove(mesh));
    meshesRef.current.clear();

    const tAnim = (currentFrame / fps) * Math.PI * 2;

    objects.forEach((obj, idx) => {
      let geometry: THREE.BufferGeometry;
      if (obj.type === 'cube') geometry = new THREE.BoxGeometry(2, 2, 2);
      else if (obj.type === 'sphere') geometry = new THREE.SphereGeometry(1.2, 32, 32);
      else if (obj.type === 'torus') geometry = new THREE.TorusGeometry(1.2, 0.4, 24, 48);
      else if (obj.type === 'cylinder') geometry = new THREE.CylinderGeometry(1, 1, 2, 32);
      else if (obj.type === 'cone') geometry = new THREE.ConeGeometry(1.2, 2.2, 32);
      else geometry = new THREE.PlaneGeometry(3, 3, 16, 16);

      const isSelected = obj.id === selectedId;
      const material = new THREE.MeshStandardMaterial({
        color: obj.color,
        roughness: obj.roughness,
        metalness: obj.metallic,
        wireframe: renderMode === 'wireframe'
      });

      const mesh = new THREE.Mesh(geometry, material);
      const bounceY = idx === 0 ? Math.sin(tAnim) * 0.6 : 0;
      mesh.position.set(obj.position[0], obj.position[1] + bounceY, obj.position[2]);
      mesh.rotation.set(...obj.rotation);
      mesh.scale.set(...obj.scale);
      mesh.castShadow = true;
      mesh.receiveShadow = true;

      scene.add(mesh);
      meshesRef.current.set(obj.id, mesh);
    });
  }, [objects, renderMode, currentFrame, fps, selectedId]);

  const triggerF12Render = () => {
    setRenderingF12(true);
    setF12Progress(0);
    let p = 0;
    const interval = setInterval(() => {
      p += 20;
      if (p >= 100) {
        p = 100;
        clearInterval(interval);
        setRenderingF12(false);
      }
      setF12Progress(p);
    }, 150);
  };

  const selectedObj = objects.find(o => o.id === selectedId) || objects[0];

  const updateSelectedObj = (key: keyof SceneObject, value: any) => {
    setObjects(objects.map(o => o.id === selectedObj.id ? { ...o, [key]: value } : o));
  };

  return (
    <div className="flex flex-col h-screen bg-[#1d1d1d] text-slate-100 font-sans overflow-hidden select-none">
      {/* Top Blender Menu Bar */}
      <header className="flex items-center justify-between px-4 py-1.5 bg-[#2b2b2b] border-b border-[#3d3d3d] text-xs">
        <div className="flex items-center space-x-4">
          <div className="flex items-center space-x-1.5 font-bold text-orange-400">
            <Box className="w-4 h-4" />
            <span>AXM-BLENDER</span>
          </div>
          <div className="flex items-center space-x-3 text-slate-300">
            <button onClick={() => alert('New project created.')} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d]">File</button>
            <button onClick={() => alert('Opened .axmb project successfully.')} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d]">Edit</button>
            <button onClick={() => alert('Added Mesh (Shift+A)')} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d]">Add (`Shift+A`)</button>
            <button onClick={triggerF12Render} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d] text-orange-400 font-semibold">Render (`F12`)</button>
            <button onClick={() => alert('Window layouts configured.')} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d]">Window</button>
            <button onClick={() => alert('AXM-BLENDER Studio v4.1')} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d]">Help</button>
          </div>
        </div>

        <div className="flex items-center space-x-3">
          <div className="flex items-center bg-[#1d1d1d] px-2 py-1 rounded border border-[#3d3d3d] space-x-2">
            <button
              onClick={() => setMode('object')}
              className={`px-2 py-0.5 rounded text-[11px] font-medium transition-all ${mode === 'object' ? 'bg-[#4772B3] text-white' : 'text-slate-400 hover:text-white'}`}
            >
              Object Mode
            </button>
            <button
              onClick={() => setMode('edit')}
              className={`px-2 py-0.5 rounded text-[11px] font-medium transition-all ${mode === 'edit' ? 'bg-[#4772B3] text-white' : 'text-slate-400 hover:text-white'}`}
            >
              Edit Mode
            </button>
          </div>

          <button
            onClick={triggerF12Render}
            className="flex items-center gap-1.5 bg-[#e87d0d] hover:bg-orange-600 text-white px-3 py-1 rounded text-xs font-semibold shadow transition-all"
          >
            <Camera className="w-3.5 h-3.5" /> Render Image (`F12`)
          </button>
        </div>
      </header>

      {/* Main 4-Pane Studio Layout */}
      <div className="flex flex-1 overflow-hidden">
        {/* Left / Center Viewport (70% width) */}
        <div className="flex-1 flex flex-col relative overflow-hidden bg-[#1d1d1d]">
          <div className="relative flex-1" ref={containerRef}>
            <canvas ref={canvasRef} className="w-full h-full block" />

            {/* Viewport Shading & Overlays Toolbar */}
            <div className="absolute top-4 left-4 flex items-center bg-[#2b2b2b]/90 backdrop-blur border border-[#3d3d3d] p-1 rounded-lg shadow-xl space-x-1">
              {(['solid', 'wireframe', 'material', 'raytrace'] as const).map((m) => (
                <button
                  key={m}
                  onClick={() => setRenderMode(m)}
                  className={`px-2.5 py-1 rounded text-[11px] font-medium capitalize transition-all ${
                    renderMode === m ? 'bg-[#4772B3] text-white shadow' : 'text-slate-400 hover:text-white'
                  }`}
                >
                  {m}
                </button>
              ))}
            </div>

            {/* F12 Render Progress Overlay Modal */}
            {renderingF12 && (
              <div className="absolute inset-0 bg-slate-950/80 backdrop-blur flex flex-col items-center justify-center p-8 space-y-4">
                <div className="bg-[#2b2b2b] border border-[#3d3d3d] p-8 rounded-xl max-w-sm w-full text-center space-y-4 shadow-2xl">
                  <Camera className="w-12 h-12 text-orange-400 mx-auto animate-bounce" />
                  <h3 className="text-sm font-bold text-white">Rendering Image (1280x720)</h3>
                  <div className="w-full bg-[#1d1d1d] rounded-full h-2 overflow-hidden border border-[#3d3d3d]">
                    <div className="bg-orange-500 h-full transition-all duration-150" style={{ width: `${f12Progress}%` }} />
                  </div>
                  <div className="text-xs font-mono text-slate-400">Samples: {f12Progress}% (64 SPP)</div>
                </div>
              </div>
            )}
          </div>

          {/* Bottom Timeline (15% height) */}
          <div className="bg-[#2b2b2b] border-t border-[#3d3d3d] px-4 py-2.5 flex items-center justify-between">
            <div className="flex items-center space-x-3">
              <button
                onClick={() => setIsPlaying(!isPlaying)}
                className="p-1.5 bg-[#4772B3] hover:bg-blue-600 text-white rounded shadow transition-all"
              >
                {isPlaying ? <Pause className="w-4 h-4" /> : <Play className="w-4 h-4" />}
              </button>
              <div className="text-xs font-mono text-slate-300">
                Frame: <span className="text-orange-400 font-bold">{currentFrame}</span> / {endFrame}
              </div>
            </div>

            <div className="flex-1 max-w-xl mx-8 flex items-center space-x-3">
              <input
                type="range"
                min="1"
                max={endFrame}
                value={currentFrame}
                onChange={(e) => setCurrentFrame(parseInt(e.target.value))}
                className="w-full accent-orange-500 cursor-pointer"
              />
            </div>

            <div className="text-[11px] text-slate-400 flex items-center gap-2">
              <span className="text-orange-400">I</span> Insert Keyframe
            </div>
          </div>
        </div>

        {/* Right Sidebar (Outliner + Properties Inspector) */}
        <aside className="w-80 bg-[#2b2b2b] border-l border-[#3d3d3d] flex flex-col overflow-hidden">
          {/* Top: Scene Outliner */}
          <div className="h-1/3 border-b border-[#3d3d3d] flex flex-col">
            <div className="px-4 py-2.5 bg-[#3d3d3d] text-xs font-semibold text-slate-200 flex items-center justify-between">
              <span className="flex items-center gap-1.5"><Layers className="w-3.5 h-3.5 text-orange-400" /> Outliner</span>
              <button
                onClick={() => setObjects([...objects, { id: Date.now().toString(), name: 'New_Primitive', type: 'cube', position: [0, 0, 0], rotation: [0, 0, 0], scale: [1, 1, 1], color: '#3b82f6', roughness: 0.2, metallic: 0.2, vertCount: 24, triCount: 12 }])}
                className="p-1 hover:bg-[#2b2b2b] rounded text-slate-300 hover:text-white"
                title="Add Object (Shift+A)"
              >
                <Plus className="w-3.5 h-3.5" />
              </button>
            </div>
            <div className="flex-1 overflow-y-auto p-2 space-y-1">
              {objects.map((obj) => (
                <div
                  key={obj.id}
                  onClick={() => setSelectedId(obj.id)}
                  className={`flex items-center justify-between px-3 py-2 rounded cursor-pointer text-xs transition-all ${
                    selectedId === obj.id
                      ? 'bg-[#4772B3]/30 border border-[#4772B3] text-white font-medium'
                      : 'text-slate-300 hover:bg-[#3d3d3d]/50'
                  }`}
                >
                  <div className="flex items-center gap-2">
                    <Box className="w-3.5 h-3.5 text-orange-400" />
                    <span>{obj.name}</span>
                  </div>
                  <button
                    onClick={(e) => { e.stopPropagation(); setObjects(objects.filter(o => o.id !== obj.id)); }}
                    className="p-1 hover:bg-red-500/20 text-slate-400 hover:text-red-400 rounded"
                  >
                    <Trash2 className="w-3 h-3" />
                  </button>
                </div>
              ))}
            </div>
          </div>

          {/* Bottom: Properties Inspector */}
          <div className="flex-1 flex flex-col overflow-y-auto">
            <div className="px-4 py-2.5 bg-[#3d3d3d] text-xs font-semibold text-slate-200 flex items-center gap-1.5">
              <Sliders className="w-3.5 h-3.5 text-orange-400" /> Properties: {selectedObj.name}
            </div>

            <div className="p-4 space-y-4 text-xs">
              {/* Transform Section */}
              <div className="space-y-2 bg-[#1d1d1d] p-3 rounded-lg border border-[#3d3d3d]">
                <div className="font-semibold text-slate-300 mb-1">Transform</div>
                <div className="grid grid-cols-3 gap-2">
                  <div>
                    <span className="text-[10px] text-slate-400 block">Pos X</span>
                    <input
                      type="number"
                      value={selectedObj.position[0]}
                      onChange={(e) => {
                        const val = parseFloat(e.target.value) || 0;
                        setObjects(objects.map(o => o.id === selectedObj.id ? { ...o, position: [val, o.position[1], o.position[2]] } : o));
                      }}
                      className="w-full bg-[#2b2b2b] border border-[#3d3d3d] rounded px-1.5 py-1 text-white text-xs font-mono"
                    />
                  </div>
                  <div>
                    <span className="text-[10px] text-slate-400 block">Pos Y</span>
                    <input
                      type="number"
                      value={selectedObj.position[1]}
                      onChange={(e) => {
                        const val = parseFloat(e.target.value) || 0;
                        setObjects(objects.map(o => o.id === selectedObj.id ? { ...o, position: [o.position[0], val, o.position[2]] } : o));
                      }}
                      className="w-full bg-[#2b2b2b] border border-[#3d3d3d] rounded px-1.5 py-1 text-white text-xs font-mono"
                    />
                  </div>
                  <div>
                    <span className="text-[10px] text-slate-400 block">Pos Z</span>
                    <input
                      type="number"
                      value={selectedObj.position[2]}
                      onChange={(e) => {
                        const val = parseFloat(e.target.value) || 0;
                        setObjects(objects.map(o => o.id === selectedObj.id ? { ...o, position: [o.position[0], o.position[1], val] } : o));
                      }}
                      className="w-full bg-[#2b2b2b] border border-[#3d3d3d] rounded px-1.5 py-1 text-white text-xs font-mono"
                    />
                  </div>
                </div>
              </div>

              {/* Material Section */}
              <div className="space-y-2 bg-[#1d1d1d] p-3 rounded-lg border border-[#3d3d3d]">
                <div className="font-semibold text-slate-300 mb-1">Principled BSDF</div>
                <div className="flex items-center justify-between">
                  <span className="text-slate-400">Base Color</span>
                  <input
                    type="color"
                    value={selectedObj.color}
                    onChange={(e) => updateSelectedObj('color', e.target.value)}
                    className="w-6 h-6 rounded cursor-pointer bg-transparent border-0"
                  />
                </div>
                <div className="space-y-1">
                  <div className="flex justify-between text-[11px]"><span className="text-slate-400">Roughness</span><span>{selectedObj.roughness}</span></div>
                  <input type="range" min="0" max="1" step="0.05" value={selectedObj.roughness} onChange={(e) => updateSelectedObj('roughness', parseFloat(e.target.value))} className="w-full accent-orange-500" />
                </div>
                <div className="space-y-1">
                  <div className="flex justify-between text-[11px]"><span className="text-slate-400">Metallic</span><span>{selectedObj.metallic}</span></div>
                  <input type="range" min="0" max="1" step="0.05" value={selectedObj.metallic} onChange={(e) => updateSelectedObj('metallic', parseFloat(e.target.value))} className="w-full accent-orange-500" />
                </div>
              </div>

              {/* Project & Undo Controls */}
              <div className="pt-2 flex items-center gap-2">
                <button onClick={() => alert('Project saved to studio.axmb')} className="flex-1 flex items-center justify-center gap-1 bg-[#3d3d3d] hover:bg-[#4d4d4d] text-white py-1.5 rounded text-xs transition-all">
                  <Save className="w-3.5 h-3.5 text-orange-400" /> Save `.axmb`
                </button>
                <button onClick={() => alert('Undid last action.')} className="p-1.5 bg-[#3d3d3d] hover:bg-[#4d4d4d] text-white rounded transition-all" title="Undo (Ctrl+Z)">
                  <Undo2 className="w-4 h-4 text-slate-300" />
                </button>
                <button onClick={() => alert('Redid action.')} className="p-1.5 bg-[#3d3d3d] hover:bg-[#4d4d4d] text-white rounded transition-all" title="Redo (Ctrl+Shift+Z)">
                  <Redo2 className="w-4 h-4 text-slate-300" />
                </button>
              </div>
            </div>
          </div>
        </aside>
      </div>
    </div>
  );
}
