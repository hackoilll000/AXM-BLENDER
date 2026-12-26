export type PrimitiveKind = 'box' | 'sphere' | 'torus' | 'cylinder' | 'cone';
export type SculptBrushKind = 'clay' | 'smooth' | 'grab' | 'inflate' | 'flatten';
export type WorkspaceTab = 'viewport' | 'thumbnails' | 'playtest' | 'code';
export type InteractionMode = 'select' | 'sculpt';
export type RenderEngineMode = 'hybrid' | 'raster' | 'pathtrace';

export interface StudioObject {
  id: string;
  name: string;
  type: PrimitiveKind;
  dsl: string;
  position: [number, number, number];
  rotation: [number, number, number];
  scale: [number, number, number];
  color: string;
  metallic: number;
  roughness: number;
  clearcoat: number;
  transmission: number;
  ior: number;
  subsurface: number;
  subsurfaceColor: string;
  emissionStrength: number;
  subdivisions: number;
}

export interface CinemaCameraConfig {
  eye: [number, number, number];
  target: [number, number, number];
  fov: number;
  aperture: number;
  focusDistance: number;
  shutter: number;
}

export interface VolumetricFogConfig {
  enabled: boolean;
  density: number;
  anisotropy: number;
  color: string;
}

export interface PhysicsImpactEvent {
  frame: number;
  time_sec: number;
  body_a: string;
  body_b: string;
  impact_speed: number;
  shatter?: boolean;
}

export interface TopologyReport {
  vert_count: number;
  edge_count: number;
  tri_count: number;
  open_edges: number;
  non_manifold_edges: number;
  degenerate_count: number;
  nan_count: number;
  euler_characteristic: number;
  is_manifold: boolean;
  is_watertight: boolean;
}

export interface RenderModalState {
  title: string;
  kind: 'image' | 'video' | 'export';
  url: string;
  stats: Array<{ label: string; value: string }>;
}
