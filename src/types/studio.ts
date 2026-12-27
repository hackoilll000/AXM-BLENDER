export type PrimitiveKind = 'box' | 'sphere' | 'torus' | 'cylinder' | 'cone' | 'screw' | 'bezier_tube';
export type SculptBrushKind = 'clay' | 'smooth' | 'grab' | 'inflate' | 'flatten';
export type WorkspaceTab = 'viewport' | 'thumbnails' | 'playtest' | 'code';
export type InteractionMode = 'select' | 'sculpt';
export type RenderEngineMode = 'hybrid' | 'raster' | 'pathtrace';
export type VisionPassMode = 'beauty' | 'annotated' | 'object_id' | 'depth' | 'normal' | 'wireframe';

export type ModifierKind =
  | 'bevel'
  | 'solidify'
  | 'decimate'
  | 'voxel_remesh'
  | 'lattice_twist'
  | 'lattice_bend'
  | 'lattice_taper'
  | 'extrude_top'
  | 'weighted_normals'
  | 'uv_pack';

export interface ModifierItem {
  id: string;
  type: ModifierKind;
  param: number;
  enabled: boolean;
}

export interface ShaderGraphConfig {
  enabled: boolean;
  generator: 'noise' | 'voronoi' | 'wave' | 'checker' | 'gradient';
  scale: number;
  colorA: string;
  colorB: string;
  roughnessFromFac: boolean;
}

export interface StudioObject {
  id: string;
  name: string;
  type: PrimitiveKind;
  dsl: string;
  baseDsl?: string;
  position: [number, number, number];
  rotation: [number, number, number];
  scale: [number, number, number];
  color: string;
  metallic: number;
  roughness: number;
  clearcoat: number;
  clearcoatRoughness?: number;
  sheen?: number;
  anisotropy?: number;
  transmission: number;
  ior: number;
  subsurface: number;
  subsurfaceColor: string;
  emissionStrength: number;
  subdivisions: number;
  visible?: boolean;
  locked?: boolean;
  parentId?: string | null;
  collection?: string;
  modifiers?: ModifierItem[];
  shaderGraph?: ShaderGraphConfig;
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
