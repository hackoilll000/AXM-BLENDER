import * as THREE from 'three';
import { PrimitiveKind, SculptBrushKind } from '../types/studio';

export interface VertexAdjacency {
  /** Groups of vertex indices sharing the exact same spatial position (keeps UV seams watertight). */
  seamGroups: number[][];
  /** Direct neighbor vertex group indices for Laplacian smoothing. */
  groupNeighbors: number[][];
  /** Maps each vertex index to its seam group index. */
  vertexToGroup: Int32Array;
}

export function createSculptableGeometry(kind: PrimitiveKind, subdivisions: number): THREE.BufferGeometry {
  const level = Math.max(1, Math.min(4, Math.round(subdivisions)));
  let geom: THREE.BufferGeometry;

  if (kind === 'sphere') {
    const segs = 16 + level * 12;
    const rings = 12 + level * 10;
    geom = new THREE.SphereGeometry(1.35, segs, rings);
  } else if (kind === 'box') {
    const segs = 4 + level * 4;
    geom = new THREE.BoxGeometry(2.2, 2.2, 2.2, segs, segs, segs);
  } else if (kind === 'torus') {
    const radSegs = 12 + level * 6;
    const tubSegs = 24 + level * 12;
    geom = new THREE.TorusGeometry(1.25, 0.42, radSegs, tubSegs);
  } else if (kind === 'cylinder') {
    const radSegs = 16 + level * 10;
    const hSegs = 4 + level * 4;
    geom = new THREE.CylinderGeometry(1.0, 1.0, 2.3, radSegs, hSegs);
  } else if (kind === 'screw') {
    const pts: THREE.Vector3[] = [];
    for (let i = 0; i <= 48; i++) {
      const u = i / 48;
      const th = u * Math.PI * 5;
      pts.push(new THREE.Vector3(Math.cos(th) * 1.15, (u - 0.5) * 2.6, Math.sin(th) * 1.15));
    }
    const curve = new THREE.CatmullRomCurve3(pts);
    geom = new THREE.TubeGeometry(curve, 48 + level * 12, 0.24, 10 + level * 2, false);
  } else if (kind === 'bezier_tube') {
    const curve = new THREE.CubicBezierCurve3(
      new THREE.Vector3(-1.5, -0.5, 0),
      new THREE.Vector3(-0.6, 1.8, 0.6),
      new THREE.Vector3(0.6, -1.6, -0.6),
      new THREE.Vector3(1.5, 0.7, 0),
    );
    geom = new THREE.TubeGeometry(curve, 24 + level * 8, 0.26, 12 + level * 2, false);
  } else {
    const radSegs = 16 + level * 10;
    const hSegs = 4 + level * 4;
    geom = new THREE.ConeGeometry(1.25, 2.3, radSegs, hSegs);
  }

  geom.computeVertexNormals();
  return geom;
}

export function buildVertexAdjacency(geom: THREE.BufferGeometry): VertexAdjacency {
  const pos = geom.getAttribute('position') as THREE.BufferAttribute;
  const count = pos.count;
  const keyToGroup = new Map<string, number>();
  const seamGroups: number[][] = [];
  const vertexToGroup = new Int32Array(count);

  const quant = (v: number) => Math.round(v * 10000);
  for (let i = 0; i < count; i++) {
    const key = `${quant(pos.getX(i))}_${quant(pos.getY(i))}_${quant(pos.getZ(i))}`;
    let gid = keyToGroup.get(key);
    if (gid === undefined) {
      gid = seamGroups.length;
      keyToGroup.set(key, gid);
      seamGroups.push([]);
    }
    seamGroups[gid].push(i);
    vertexToGroup[i] = gid;
  }

  const neighborSets: Array<Set<number>> = Array.from({ length: seamGroups.length }, () => new Set<number>());
  const indexAttr = geom.getIndex();
  const addTri = (a: number, b: number, c: number) => {
    const ga = vertexToGroup[a];
    const gb = vertexToGroup[b];
    const gc = vertexToGroup[c];
    if (ga !== gb) { neighborSets[ga].add(gb); neighborSets[gb].add(ga); }
    if (gb !== gc) { neighborSets[gb].add(gc); neighborSets[gc].add(gb); }
    if (gc !== ga) { neighborSets[gc].add(ga); neighborSets[ga].add(gc); }
  };

  if (indexAttr) {
    for (let i = 0; i + 2 < indexAttr.count; i += 3) {
      addTri(indexAttr.getX(i), indexAttr.getX(i + 1), indexAttr.getX(i + 2));
    }
  } else {
    for (let i = 0; i + 2 < count; i += 3) {
      addTri(i, i + 1, i + 2);
    }
  }

  const groupNeighbors = neighborSets.map((s) => Array.from(s));
  return { seamGroups, groupNeighbors, vertexToGroup };
}

const _invMat = new THREE.Matrix4();
const _normMat = new THREE.Matrix3();
const _localHit = new THREE.Vector3();
const _localNormal = new THREE.Vector3();
const _localGrab = new THREE.Vector3();
const _vPos = new THREE.Vector3();
const _vNorm = new THREE.Vector3();
const _toVert = new THREE.Vector3();
const _avgPos = new THREE.Vector3();

export interface SculptStrokeParams {
  geometry: THREE.BufferGeometry;
  adjacency: VertexAdjacency;
  hitPointWorld: THREE.Vector3;
  hitNormalWorld: THREE.Vector3;
  grabDeltaWorld?: THREE.Vector3;
  matrixWorld: THREE.Matrix4;
  brush: SculptBrushKind;
  radius: number;
  strength: number;
  invert?: boolean;
}

export function applySculptBrush(params: SculptStrokeParams): boolean {
  const {
    geometry,
    adjacency,
    hitPointWorld,
    hitNormalWorld,
    grabDeltaWorld,
    matrixWorld,
    brush,
    radius,
    strength,
    invert = false,
  } = params;

  const posAttr = geometry.getAttribute('position') as THREE.BufferAttribute;
  const normAttr = geometry.getAttribute('normal') as THREE.BufferAttribute;
  if (!posAttr || !normAttr) return false;

  _invMat.copy(matrixWorld).invert();
  _localHit.copy(hitPointWorld).applyMatrix4(_invMat);

  _normMat.getNormalMatrix(_invMat);
  _localNormal.copy(hitNormalWorld).applyMatrix3(_normMat).normalize();

  // Compute approximate uniform local scale for brush radius
  const sx = new THREE.Vector3().setFromMatrixColumn(matrixWorld, 0).length();
  const sy = new THREE.Vector3().setFromMatrixColumn(matrixWorld, 1).length();
  const sz = new THREE.Vector3().setFromMatrixColumn(matrixWorld, 2).length();
  const avgScale = Math.max(0.05, (sx + sy + sz) / 3);
  const localRadius = Math.max(0.04, radius / avgScale);
  const rSq = localRadius * localRadius;

  if (grabDeltaWorld) {
    _localGrab.copy(grabDeltaWorld).applyMatrix3(_normMat);
  } else {
    _localGrab.set(0, 0, 0);
  }

  const sign = invert ? -1 : 1;
  const stepAmount = strength * (0.14 / avgScale) * sign;

  // Snapshot original positions if smoothing or flattening
  const origPositions = brush === 'smooth' ? new Float32Array(posAttr.array as Float32Array) : null;
  let modified = false;

  for (let g = 0; g < adjacency.seamGroups.length; g++) {
    const repIdx = adjacency.seamGroups[g][0];
    _vPos.fromBufferAttribute(posAttr, repIdx);
    const dSq = _vPos.distanceToSquared(_localHit);
    if (dSq >= rSq) continue;

    const d = Math.sqrt(dSq);
    const t = 1 - d / localRadius;
    const falloff = t * t * (3 - 2 * t); // smoothstep falloff

    let nx = _vPos.x;
    let ny = _vPos.y;
    let nz = _vPos.z;

    if (brush === 'clay') {
      const disp = stepAmount * falloff;
      nx += _localNormal.x * disp;
      ny += _localNormal.y * disp;
      nz += _localNormal.z * disp;
    } else if (brush === 'inflate') {
      _vNorm.fromBufferAttribute(normAttr, repIdx).normalize();
      const disp = stepAmount * falloff;
      nx += _vNorm.x * disp;
      ny += _vNorm.y * disp;
      nz += _vNorm.z * disp;
    } else if (brush === 'grab') {
      nx += _localGrab.x * falloff;
      ny += _localGrab.y * falloff;
      nz += _localGrab.z * falloff;
    } else if (brush === 'flatten') {
      _toVert.copy(_vPos).sub(_localHit);
      const signedDist = _toVert.dot(_localNormal);
      const blend = Math.min(0.85, strength * 0.45 * falloff);
      nx -= _localNormal.x * signedDist * blend;
      ny -= _localNormal.y * signedDist * blend;
      nz -= _localNormal.z * signedDist * blend;
    } else if (brush === 'smooth' && origPositions) {
      const nbrs = adjacency.groupNeighbors[g];
      if (nbrs.length > 0) {
        _avgPos.set(0, 0, 0);
        for (let k = 0; k < nbrs.length; k++) {
          const nRep = adjacency.seamGroups[nbrs[k]][0] * 3;
          _avgPos.x += origPositions[nRep];
          _avgPos.y += origPositions[nRep + 1];
          _avgPos.z += origPositions[nRep + 2];
        }
        _avgPos.divideScalar(nbrs.length);
        const w = Math.min(0.75, strength * 0.55 * falloff);
        nx = nx + (_avgPos.x - nx) * w;
        ny = ny + (_avgPos.y - ny) * w;
        nz = nz + (_avgPos.z - nz) * w;
      }
    }

    const vertsInGroup = adjacency.seamGroups[g];
    for (let k = 0; k < vertsInGroup.length; k++) {
      posAttr.setXYZ(vertsInGroup[k], nx, ny, nz);
    }
    modified = true;
  }

  if (modified) {
    posAttr.needsUpdate = true;
    geometry.computeVertexNormals();
  }
  return modified;
}

export function exportMeshToObjText(geom: THREE.BufferGeometry, name: string): string {
  const pos = geom.getAttribute('position') as THREE.BufferAttribute;
  const norm = geom.getAttribute('normal') as THREE.BufferAttribute;
  const idx = geom.getIndex();
  const lines: string[] = [
    `# AXM-BLENDER Sculpted Mesh Export`,
    `o ${name.replace(/\s+/g, '_')}`,
  ];
  for (let i = 0; i < pos.count; i++) {
    lines.push(`v ${pos.getX(i).toFixed(5)} ${pos.getY(i).toFixed(5)} ${pos.getZ(i).toFixed(5)}`);
  }
  if (norm) {
    for (let i = 0; i < norm.count; i++) {
      lines.push(`vn ${norm.getX(i).toFixed(5)} ${norm.getY(i).toFixed(5)} ${norm.getZ(i).toFixed(5)}`);
    }
  }
  const hasNorm = Boolean(norm);
  const emitTri = (a: number, b: number, c: number) => {
    const i1 = a + 1;
    const i2 = b + 1;
    const i3 = c + 1;
    if (hasNorm) lines.push(`f ${i1}//${i1} ${i2}//${i2} ${i3}//${i3}`);
    else lines.push(`f ${i1} ${i2} ${i3}`);
  };
  if (idx) {
    for (let i = 0; i + 2 < idx.count; i += 3) emitTri(idx.getX(i), idx.getX(i + 1), idx.getX(i + 2));
  } else {
    for (let i = 0; i + 2 < pos.count; i += 3) emitTri(i, i + 1, i + 2);
  }
  return lines.join('\n') + '\n';
}
