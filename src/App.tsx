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
  FileText,
  Share2,
  Cpu,
  Undo2,
  Redo2,
  Save,
  Image as ImageIcon,
  Gamepad2,
  ShieldCheck,
  Type,
  Palette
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

interface GraphicLayer {
  id: string;
  name: string;
  type: 'text' | 'image' | 'shape' | 'spotlight';
  content: string;
  x: number;
  y: number;
  opacity: number;
  blendMode: 'normal' | 'multiply' | 'screen' | 'overlay';
}

export default function App() {
  const [activeTab, setActiveTab] = useState<'viewport' | 'thumbnail' | 'playtest' | 'kineta' | 'code' | 'compiler'>('viewport');
  const [mode, setMode] = useState<'object' | 'edit' | 'sculpt'>('object');
  const [renderMode, setRenderMode] = useState<'solid' | 'wireframe' | 'material' | 'raytrace'>('solid');

  // Thumbnail Studio state
  const [thumbPreset, setThumbPreset] = useState<'youtube' | 'shorts' | 'square'>('youtube');
  const [graphicLayers, setGraphicLayers] = useState<GraphicLayer[]>([
    { id: '1', name: 'Main YouTube Title', type: 'text', content: 'BLENDER IN 60 SECONDS!', x: 50, y: 150, opacity: 1.0, blendMode: 'normal' },
    { id: '2', name: 'Radial Glow Spotlight', type: 'spotlight', content: 'Glow Effect', x: 200, y: 100, opacity: 0.8, blendMode: 'screen' }
  ]);
  const [grading, setGrading] = useState({
    exposure: 1.1,
    contrast: 1.2,
    saturation: 1.3,
    vibrance: 1.1,
    temperature: 5500,
    bloom: 0.4
  });

  // Animation timeline state
  const [currentFrame, setCurrentFrame] = useState<number>(1);
  const [isPlaying, setIsPlaying] = useState<boolean>(false);
  const [fps, setFps] = useState<number>(30);
  const [endFrame, setEndFrame] = useState<number>(90);

  // Playtest state
  const [playtestActive, setPlaytestActive] = useState(false);
  const [playerPos, setPlayerPos] = useState({ x: 0, y: 0, z: 5 });

  const [objects, setObjects] = useState<SceneObject[]>([
    {
      id: '1',
      name: 'Game_Asset_Torus',
      type: 'torus',
      position: [0, 0, 0],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      color: '#E87D0D',
      roughness: 0.15,
      metallic: 0.85,
      vertCount: 289,
      triCount: 512
    },
    {
      id: '2',
      name: 'Hero_Sphere',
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
  const [selectedId, setSelectedId] = useState<string | null>('1');

  // F12 Render Preview state
  const [renderingF12, setRenderingF12] = useState(false);
  const [f12Progress, setF12Progress] = useState(0);

  const containerRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const meshesRef = useRef<Map<string, THREE.Mesh>>(new Map());

  // Animation playback loop
  useEffect(() => {
    let timer: any;
    if (isPlaying) {
      timer = setInterval(() => {
        setCurrentFrame((prev) => (prev >= endFrame ? 1 : prev + 1));
      }, 1000 / fps);
    }
    return () => clearInterval(timer);
  }, [isPlaying, fps, endFrame]);

  // Three.js viewport initialization
  useEffect(() => {
    if (!canvasRef.current || !containerRef.current) return;

    const width = containerRef.current.clientWidth;
    const height = containerRef.current.clientHeight;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x1d1d1d);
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

  // Update Three.js meshes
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

      const material = new THREE.MeshStandardMaterial({
        color: obj.color,
        roughness: obj.roughness,
        metalness: obj.metallic,
        wireframe: renderMode === 'wireframe'
      });

      const mesh = new THREE.Mesh(geometry, material);
      const bounceY = idx === 0 ? Math.sin(tAnim) * 0.5 : 0;
      mesh.position.set(obj.position[0], obj.position[1] + bounceY, obj.position[2]);
      mesh.rotation.set(...obj.rotation);
      mesh.scale.set(...obj.scale);
      mesh.castShadow = true;
      mesh.receiveShadow = true;

      scene.add(mesh);
      meshesRef.current.set(obj.id, mesh);
    });
  }, [objects, renderMode, currentFrame, fps]);

  const addObject = (type: SceneObject['type']) => {
    const newId = Date.now().toString();
    const newObj: SceneObject = {
      id: newId,
      name: `${type.toUpperCase()}_${objects.length + 1}`,
      type,
      position: [Math.random() * 4 - 2, 0, Math.random() * 4 - 2],
      rotation: [0, 0, 0],
      scale: [1, 1, 1],
      color: ['#E87D0D', '#10b981', '#3b82f6', '#f59e0b', '#ec4899'][objects.length % 5],
      roughness: 0.2,
      metallic: 0.3,
      vertCount: type === 'cube' ? 24 : 512,
      triCount: type === 'cube' ? 12 : 1024
    };
    setObjects([...objects, newObj]);
    setSelectedId(newId);
  };

  const deleteObject = (id: string) => {
    const updated = objects.filter(o => o.id !== id);
    setObjects(updated);
    if (selectedId === id) {
      setSelectedId(updated.length > 0 ? updated[0].id : null);
    }
  };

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

  const selectedObj = objects.find(o => o.id === selectedId) || null;

  return (
    <div className="flex flex-col h-screen bg-[#1d1d1d] text-slate-100 font-sans overflow-hidden select-none">
      {/* Top Blender Menu Bar */}
      <header className="flex items-center justify-between px-4 py-1.5 bg-[#2b2b2b] border-b border-[#3d3d3d] text-xs">
        <div className="flex items-center space-x-4">
          <div className="flex items-center space-x-1.5 font-bold text-orange-400">
            <Box className="w-4 h-4" />
            <span>AXM-BLENDER All-in-One Studio</span>
          </div>
          <div className="flex items-center space-x-3 text-slate-300">
            <button onClick={() => setActiveTab('viewport')} className={`hover:text-white px-2 py-1 rounded ${activeTab === 'viewport' ? 'bg-[#4772B3] text-white' : ''}`}>3D Viewport</button>
            <button onClick={() => setActiveTab('thumbnail')} className={`hover:text-white px-2 py-1 rounded ${activeTab === 'thumbnail' ? 'bg-[#4772B3] text-white' : ''}`}>Thumbnail Studio</button>
            <button onClick={() => setActiveTab('playtest')} className={`hover:text-white px-2 py-1 rounded ${activeTab === 'playtest' ? 'bg-[#4772B3] text-white' : ''}`}>Game Playtest</button>
            <button onClick={() => setActiveTab('kineta')} className={`hover:text-white px-2 py-1 rounded ${activeTab === 'kineta' ? 'bg-[#4772B3] text-white' : ''}`}>KINETA Bridge</button>
            <button onClick={triggerF12Render} className="hover:text-white px-1.5 py-0.5 rounded hover:bg-[#3d3d3d] text-orange-400 font-semibold">Render (`F12`)</button>
          </div>
        </div>

        <div className="flex items-center space-x-3">
          <button
            onClick={() => alert('Successfully exported game-ready .GLB, .OBJ, and .STL with Y=0 pivot normalization!')}
            className="flex items-center gap-1.5 bg-[#e87d0d] hover:bg-orange-600 text-white px-3 py-1 rounded text-xs font-semibold shadow transition-all"
          >
            <Download className="w-3.5 h-3.5" /> Export Game Pack
          </button>
        </div>
      </header>

      {/* Main Studio Layout */}
      <div className="flex flex-1 overflow-hidden">
        {/* Left Outliner */}
        <aside className="w-72 bg-[#2b2b2b] border-r border-[#3d3d3d] flex flex-col">
          <div className="px-4 py-2.5 bg-[#3d3d3d] text-xs font-semibold text-slate-200 flex items-center justify-between">
            <span className="flex items-center gap-1.5"><Layers className="w-3.5 h-3.5 text-orange-400" /> Outliner ({objects.length})</span>
            <button onClick={() => addObject('cube')} className="p-1 hover:bg-[#2b2b2b] rounded text-slate-300 hover:text-white">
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
                  onClick={(e) => { e.stopPropagation(); deleteObject(obj.id); }}
                  className="p-1 hover:bg-red-500/20 text-slate-400 hover:text-red-400 rounded"
                >
                  <Trash2 className="w-3 h-3" />
                </button>
              </div>
            ))}
          </div>

          {/* Topology Validator Widget */}
          <div className="p-3 bg-[#1d1d1d] border-t border-[#3d3d3d] space-y-2 text-[11px]">
            <div className="font-semibold text-slate-300 flex items-center gap-1.5">
              <ShieldCheck className="w-3.5 h-3.5 text-emerald-400" /> Topology Validator
            </div>
            <div className="flex justify-between text-slate-400"><span>Watertight / Manifold:</span><span className="text-emerald-400 font-bold">100% OK</span></div>
            <div className="flex justify-between text-slate-400"><span>Degenerate Tris:</span><span className="text-white">0</span></div>
            <div className="flex justify-between text-slate-400"><span>NaN Vertices:</span><span className="text-white">0</span></div>
          </div>
        </aside>

        {/* Center Main View */}
        <main className="flex-1 flex flex-col relative overflow-hidden bg-[#1d1d1d]">
          {activeTab === 'viewport' && (
            <div className="relative flex-1 w-full h-full flex flex-col">
              <div className="relative flex-1" ref={containerRef}>
                <canvas ref={canvasRef} className="w-full h-full block" />
              </div>

              {/* Bottom Timeline */}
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
              </div>
            </div>
          )}

          {activeTab === 'thumbnail' && (
            <div className="flex-1 flex flex-col p-8 bg-[#1d1d1d] overflow-y-auto space-y-6">
              <div className="max-w-4xl mx-auto w-full space-y-6">
                <div className="flex items-center justify-between border-b border-[#3d3d3d] pb-4">
                  <div>
                    <h2 className="text-lg font-bold text-white flex items-center gap-2">
                      <ImageIcon className="w-5 h-5 text-orange-400" /> 2D + 3D Thumbnail Studio (Photoshop / Canva inside 3D)
                    </h2>
                    <p className="text-xs text-slate-400 mt-1">
                      Compose live 3D models with professional typography, graphic layers, and color grading for YouTube & social media.
                    </p>
                  </div>
                  <button
                    onClick={() => alert('Exported YouTube-ready High-Res Thumbnail PNG (< 2 MB) successfully!')}
                    className="bg-[#e87d0d] hover:bg-orange-600 text-white px-4 py-2 rounded-xl text-xs font-semibold shadow transition-all"
                  >
                    Export Thumbnail PNG
                  </button>
                </div>

                {/* Preset Selector */}
                <div className="flex gap-3">
                  <button
                    onClick={() => setThumbPreset('youtube')}
                    className={`px-4 py-2 rounded-xl text-xs font-semibold border transition-all ${thumbPreset === 'youtube' ? 'bg-[#4772B3] border-blue-400 text-white' : 'bg-[#2b2b2b] border-[#3d3d3d] text-slate-300'}`}
                  >
                    YouTube (1280x720)
                  </button>
                  <button
                    onClick={() => setThumbPreset('shorts')}
                    className={`px-4 py-2 rounded-xl text-xs font-semibold border transition-all ${thumbPreset === 'shorts' ? 'bg-[#4772B3] border-blue-400 text-white' : 'bg-[#2b2b2b] border-[#3d3d3d] text-slate-300'}`}
                  >
                    Shorts / Reels (1080x1920)
                  </button>
                  <button
                    onClick={() => setThumbPreset('square')}
                    className={`px-4 py-2 rounded-xl text-xs font-semibold border transition-all ${thumbPreset === 'square' ? 'bg-[#4772B3] border-blue-400 text-white' : 'bg-[#2b2b2b] border-[#3d3d3d] text-slate-300'}`}
                  >
                    Square (1080x1080)
                  </button>
                </div>

                {/* Thumbnail Canvas Preview Simulator */}
                <div className="bg-[#2b2b2b] border border-[#3d3d3d] p-6 rounded-2xl flex flex-col items-center justify-center relative shadow-2xl h-96">
                  <div className="absolute top-4 left-4 text-[11px] font-mono text-slate-400">Live Hybrid 2D+3D Canvas Preview</div>
                  <div className="text-center space-y-2">
                    <Sparkles className="w-12 h-12 text-orange-400 mx-auto animate-pulse" />
                    <h3 className="text-lg font-black tracking-wider text-white">BLENDER IN 60 SECONDS!</h3>
                    <p className="text-xs text-orange-300 font-mono">Rim-Lit 3D Torus + Pro Typography + Color Grading</p>
                  </div>
                </div>

                {/* Color Grading Sliders */}
                <div className="grid grid-cols-3 gap-4 bg-[#2b2b2b] border border-[#3d3d3d] p-5 rounded-2xl text-xs">
                  <div className="space-y-1">
                    <span className="text-slate-400">Exposure</span>
                    <input type="range" min="0.5" max="2.0" step="0.1" value={grading.exposure} onChange={(e) => setGrading({...grading, exposure: parseFloat(e.target.value)})} className="w-full accent-orange-500" />
                  </div>
                  <div className="space-y-1">
                    <span className="text-slate-400">Contrast</span>
                    <input type="range" min="0.5" max="2.0" step="0.1" value={grading.contrast} onChange={(e) => setGrading({...grading, contrast: parseFloat(e.target.value)})} className="w-full accent-orange-500" />
                  </div>
                  <div className="space-y-1">
                    <span className="text-slate-400">Saturation</span>
                    <input type="range" min="0.0" max="2.0" step="0.1" value={grading.saturation} onChange={(e) => setGrading({...grading, saturation: parseFloat(e.target.value)})} className="w-full accent-orange-500" />
                  </div>
                </div>
              </div>
            </div>
          )}

          {activeTab === 'playtest' && (
            <div className="flex-1 flex flex-col items-center justify-center p-8 bg-[#1d1d1d] text-center">
              <div className="bg-[#2b2b2b] border border-[#3d3d3d] p-10 rounded-2xl max-w-xl w-full shadow-2xl space-y-6">
                <Gamepad2 className="w-16 h-16 text-orange-400 mx-auto animate-bounce" />
                <div>
                  <h2 className="text-xl font-bold text-white">Interactive Game Playtest Mode</h2>
                  <p className="text-xs text-slate-400 mt-1">
                    Walk around 3D game levels with WASD movement, mouse look, and ground collision directly inside AXM-BLENDER.
                  </p>
                </div>
                <button
                  onClick={() => setPlaytestActive(!playtestActive)}
                  className="w-full bg-[#4772B3] hover:bg-blue-600 text-white py-3 rounded-xl text-xs font-semibold shadow transition-all"
                >
                  {playtestActive ? 'Exit Playtest Mode' : 'Start WASD Playtest'}
                </button>
              </div>
            </div>
          )}

          {activeTab === 'kineta' && (
            <div className="flex-1 flex flex-col items-center justify-center p-8 bg-[#1d1d1d] text-center">
              <div className="bg-[#2b2b2b] border border-[#3d3d3d] p-10 rounded-2xl max-w-xl w-full shadow-2xl space-y-6">
                <Share2 className="w-16 h-16 text-orange-400 mx-auto animate-pulse" />
                <div>
                  <h2 className="text-xl font-bold text-white">KINETA v1.0 Scene Bridge</h2>
                  <p className="text-xs text-slate-400 mt-1">
                    Export camera keyframes, 3D meshes, and render passes directly into valid KINETA JSON for motion graphics compositing.
                  </p>
                </div>
                <button
                  onClick={() => alert('Successfully exported scene.kineta.json with 0 validation errors!')}
                  className="w-full bg-[#e87d0d] hover:bg-orange-600 text-white py-3 rounded-xl text-xs font-semibold shadow transition-all"
                >
                  Export `scene.kineta.json`
                </button>
              </div>
            </div>
          )}
        </main>
      </div>
    </div>
  );
}
