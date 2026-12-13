import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { Vec3 } from '../control/types';
import type { MarkerStatus } from '../control/IKTestController';
import type { MujocoData, MujocoModel, MujocoModule } from '../sim/mujocoLoader';
import { validateCubePlacement, WORKSPACE } from '../sim/workspace';

interface RenderedGeom {
  geomIndex: number;
  mesh: THREE.Mesh;
}

export type TableClickHandler = (x: number, y: number) => void;

const MARKER_COLORS: Record<MarkerStatus, number> = {
  pending: 0x8b9bb0,
  active: 0xffd166,
  pass: 0x35d07f,
  fail: 0xff4d4f,
};

function createCheckerTexture(): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');

  if (ctx) {
    const half = size / 2;
    ctx.fillStyle = '#2d3a4a';
    ctx.fillRect(0, 0, size, size);
    ctx.fillStyle = '#232e3c';
    ctx.fillRect(0, 0, half, half);
    ctx.fillRect(half, half, half, half);
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(20, 20);
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

function buildMeshGeometry(model: MujocoModel, meshId: number): THREE.BufferGeometry {
  const vertAdr = model.mesh_vertadr[meshId] as number;
  const vertNum = model.mesh_vertnum[meshId] as number;
  const faceAdr = model.mesh_faceadr[meshId] as number;
  const faceNum = model.mesh_facenum[meshId] as number;

  const vertices = new Float32Array(vertNum * 3);
  for (let i = 0; i < vertNum * 3; i++) {
    vertices[i] = model.mesh_vert[vertAdr * 3 + i] as number;
  }

  const indices = new Uint32Array(faceNum * 3);
  for (let i = 0; i < faceNum * 3; i++) {
    indices[i] = model.mesh_face[faceAdr * 3 + i] as number;
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.computeVertexNormals();
  return geometry;
}

export class MujocoRenderer {
  private readonly container: HTMLElement;
  private readonly scene: THREE.Scene;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly controls: OrbitControls;
  private readonly mujocoRoot: THREE.Group;
  private readonly geomMeshes: RenderedGeom[] = [];
  private readonly tmpMatrix = new THREE.Matrix4();

  private readonly raycaster = new THREE.Raycaster();
  private readonly pointerNdc = new THREE.Vector2();
  private readonly tablePlaneWorld = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  private readonly hitWorld = new THREE.Vector3();
  private readonly hoverMarker: THREE.Mesh;
  private readonly hoverMaterial: THREE.MeshBasicMaterial;
  private readonly rejectMarker: THREE.Mesh;
  private rejectUntil = 0;
  private pointerDownPos: { x: number; y: number } | null = null;
  private tableClickHandler: TableClickHandler | null = null;

  private readonly ikMarkerGroup = new THREE.Group();
  private readonly ikMarkerMeshes: THREE.Mesh[] = [];
  private readonly tcpDot: THREE.Mesh;
  private readonly tcpRay: THREE.Line;
  private readonly tcpRayPosAttr: THREE.BufferAttribute;
  private readonly tmpCamDir = new THREE.Vector3();
  private readonly tmpCamUp = new THREE.Vector3();
  private readonly teleopTargetGroup = new THREE.Group();
  private readonly teleopTargetDot: THREE.Mesh;
  private readonly teleopTargetMat: THREE.MeshBasicMaterial;
  private readonly teleopDropLinePosAttr: THREE.BufferAttribute;
  private readonly teleopFloorRing: THREE.Mesh;
  private readonly teleopFloorRingMat: THREE.MeshBasicMaterial;

  constructor(container: HTMLElement, mujoco: MujocoModule, model: MujocoModel) {
    this.container = container;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x1c222b);

    const width = container.clientWidth || window.innerWidth;
    const height = container.clientHeight || window.innerHeight;

    this.camera = new THREE.PerspectiveCamera(45, width / height, 0.01, 50);
    this.camera.position.set(0.95, 0.72, 0.85);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(width, height);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0.22, 0.08, -0.05);
    this.controls.enableDamping = true;
    this.controls.update();

    this.setupLights();

    // Rotate MuJoCo Z-up world into Three.js Y-up space:
    // MuJoCo (x, y, z) -> Three.js (x, z, -y)
    this.mujocoRoot = new THREE.Group();
    this.mujocoRoot.rotation.x = -Math.PI / 2;
    this.scene.add(this.mujocoRoot);

    this.buildGeoms(mujoco, model);
    this.buildWorkspaceOverlay();

    this.hoverMaterial = new THREE.MeshBasicMaterial({
      color: 0x35d07f,
      transparent: true,
      opacity: 0.85,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.hoverMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.018, 0.026, 28),
      this.hoverMaterial
    );
    this.hoverMarker.visible = false;
    this.mujocoRoot.add(this.hoverMarker);

    this.rejectMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.012, 0.028, 28),
      new THREE.MeshBasicMaterial({
        color: 0xff4d4f,
        transparent: true,
        opacity: 0.9,
        side: THREE.DoubleSide,
        depthWrite: false,
      })
    );
    this.rejectMarker.visible = false;
    this.mujocoRoot.add(this.rejectMarker);

    this.mujocoRoot.add(this.ikMarkerGroup);

    this.tcpDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.005, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x00e5ff })
    );
    this.mujocoRoot.add(this.tcpDot);

    const rayGeo = new THREE.BufferGeometry();
    this.tcpRayPosAttr = new THREE.BufferAttribute(new Float32Array(6), 3);
    rayGeo.setAttribute('position', this.tcpRayPosAttr);
    this.tcpRay = new THREE.Line(
      rayGeo,
      new THREE.LineBasicMaterial({ color: 0x00e5ff })
    );
    this.mujocoRoot.add(this.tcpRay);
    this.teleopTargetMat = new THREE.MeshBasicMaterial({
      color: 0xff5fd7,
    });
    this.teleopTargetDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.011, 20, 16),
      this.teleopTargetMat
    );
    this.teleopTargetGroup.add(this.teleopTargetDot);

    const dropGeo = new THREE.BufferGeometry();
    this.teleopDropLinePosAttr = new THREE.BufferAttribute(new Float32Array(6), 3);
    dropGeo.setAttribute('position', this.teleopDropLinePosAttr);
    const dropLine = new THREE.Line(
      dropGeo,
      new THREE.LineBasicMaterial({
        color: 0xff5fd7,
        transparent: true,
        opacity: 0.65,
      })
    );
    this.teleopTargetGroup.add(dropLine);

    this.teleopFloorRingMat = new THREE.MeshBasicMaterial({
      color: 0xff5fd7,
      transparent: true,
      opacity: 0.8,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.teleopFloorRing = new THREE.Mesh(
      new THREE.RingGeometry(0.010, 0.016, 24),
      this.teleopFloorRingMat
    );
    this.teleopTargetGroup.add(this.teleopFloorRing);

    this.teleopTargetGroup.visible = false;
    this.mujocoRoot.add(this.teleopTargetGroup);

    const dom = this.renderer.domElement;
    dom.addEventListener('pointerdown', this.handlePointerDown);
    dom.addEventListener('pointermove', this.handlePointerMove);
    dom.addEventListener('pointerup', this.handlePointerUp);
    dom.addEventListener('pointerleave', this.handlePointerLeave);
    window.addEventListener('resize', this.handleResize);
  }

  public setTableClickHandler(handler: TableClickHandler): void {
    this.tableClickHandler = handler;
  }

  public flashRejectedPoint(x: number, y: number): void {
    this.rejectMarker.position.set(x, y, 0.0025);
    this.rejectMarker.visible = true;
    this.rejectUntil = performance.now() + 700;
  }

  public updateTcpMarker(pos: Vec3, zAxis: Vec3): void {
    this.tcpDot.position.set(pos[0], pos[1], pos[2]);
    const len = 0.045;
    this.tcpRayPosAttr.setXYZ(0, pos[0], pos[1], pos[2]);
    this.tcpRayPosAttr.setXYZ(
      1,
      pos[0] + zAxis[0] * len,
      pos[1] + zAxis[1] * len,
      pos[2] + zAxis[2] * len
    );
    this.tcpRayPosAttr.needsUpdate = true;
  }

  public setIKMarkers(markers: Array<{ pos: Vec3; status: MarkerStatus }>): void {
    while (this.ikMarkerMeshes.length < markers.length) {
      const mesh = new THREE.Mesh(
        new THREE.SphereGeometry(0.0075, 16, 12),
        new THREE.MeshBasicMaterial({
          color: MARKER_COLORS.pending,
          transparent: true,
          opacity: 0.85,
        })
      );
      this.ikMarkerGroup.add(mesh);
      this.ikMarkerMeshes.push(mesh);
    }

    for (let i = 0; i < this.ikMarkerMeshes.length; i++) {
      const mesh = this.ikMarkerMeshes[i];
      if (i < markers.length) {
        const { pos, status } = markers[i];
        mesh.visible = true;
        mesh.position.set(pos[0], pos[1], pos[2]);
        (mesh.material as THREE.MeshBasicMaterial).color.setHex(
          MARKER_COLORS[status]
        );
      } else {
        mesh.visible = false;
      }
    }
  }

  public getCameraHorizontalBasis(): {
    right: [number, number];
    forward: [number, number];
  } {
    // Three.js (tx, ty, tz) -> MuJoCo (mx = tx, my = -tz, mz = ty)
    this.camera.getWorldDirection(this.tmpCamDir);
    let fx = this.tmpCamDir.x;
    let fy = -this.tmpCamDir.z;
    let len = Math.hypot(fx, fy);

    if (len < 1e-4) {
      this.tmpCamUp.set(0, 1, 0).applyQuaternion(this.camera.quaternion);
      fx = this.tmpCamUp.x;
      fy = -this.tmpCamUp.z;
      len = Math.hypot(fx, fy) || 1;
    }

    const fwd: [number, number] = [fx / len, fy / len];
    // Right-handed in MuJoCo XY (+Z up): right x fwd = +Z => right = (fy, -fx)
    const right: [number, number] = [fwd[1], -fwd[0]];
    return { right, forward: fwd };
  }

  public setTeleopTarget(pos: Vec3 | null, inReach = true): void {
    if (!pos) {
      this.teleopTargetGroup.visible = false;
      return;
    }

    this.teleopTargetGroup.visible = true;
    const color = inReach ? 0xff5fd7 : 0xffaa33;
    this.teleopTargetMat.color.setHex(color);
    this.teleopFloorRingMat.color.setHex(color);

    this.teleopTargetDot.position.set(pos[0], pos[1], pos[2]);
    this.teleopFloorRing.position.set(pos[0], pos[1], 0.0022);
    this.teleopDropLinePosAttr.setXYZ(0, pos[0], pos[1], pos[2]);
    this.teleopDropLinePosAttr.setXYZ(1, pos[0], pos[1], 0.0022);
    this.teleopDropLinePosAttr.needsUpdate = true;
  }

  private setupLights(): void {
    const hemi = new THREE.HemisphereLight(0xdce8f8, 0x2a3038, 0.9);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.4);
    keyLight.position.set(1.5, 2.5, 1.5);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);
    keyLight.shadow.camera.near = 0.1;
    keyLight.shadow.camera.far = 10;
    const d = 1.5;
    keyLight.shadow.camera.left = -d;
    keyLight.shadow.camera.right = d;
    keyLight.shadow.camera.top = d;
    keyLight.shadow.camera.bottom = -d;
    keyLight.shadow.bias = -0.0005;
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xbcd4f0, 0.5);
    fillLight.position.set(-1.5, 1.2, -1.0);
    this.scene.add(fillLight);
  }

  private buildWorkspaceOverlay(): void {
    const { minRadius, maxRadius, minX } = WORKSPACE.reach;
    const outerAngle = Math.acos(minX / maxRadius);
    const innerAngle = Math.acos(minX / minRadius);
    const segments = 64;

    const points: THREE.Vector2[] = [];
    for (let i = 0; i <= segments; i++) {
      const t = -outerAngle + (2 * outerAngle * i) / segments;
      points.push(new THREE.Vector2(Math.cos(t) * maxRadius, Math.sin(t) * maxRadius));
    }
    for (let i = 0; i <= segments; i++) {
      const t = innerAngle - (2 * innerAngle * i) / segments;
      points.push(new THREE.Vector2(Math.cos(t) * minRadius, Math.sin(t) * minRadius));
    }

    const shape = new THREE.Shape(points);
    const fillMesh = new THREE.Mesh(
      new THREE.ShapeGeometry(shape),
      new THREE.MeshBasicMaterial({
        color: 0x35d07f,
        transparent: true,
        opacity: 0.12,
        side: THREE.DoubleSide,
        depthWrite: false,
      })
    );
    fillMesh.position.z = 0.0012;
    this.mujocoRoot.add(fillMesh);

    const borderPoints = points.map((p) => new THREE.Vector3(p.x, p.y, 0.0015));
    const borderLoop = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(borderPoints),
      new THREE.LineBasicMaterial({
        color: 0x35d07f,
        transparent: true,
        opacity: 0.55,
      })
    );
    this.mujocoRoot.add(borderLoop);

    const { centerX, centerY, outerHalfSize, clearance } = WORKSPACE.bin;
    const h = outerHalfSize + clearance;
    const binKeepoutPts = [
      new THREE.Vector3(centerX - h, centerY - h, 0.0016),
      new THREE.Vector3(centerX + h, centerY - h, 0.0016),
      new THREE.Vector3(centerX + h, centerY + h, 0.0016),
      new THREE.Vector3(centerX - h, centerY + h, 0.0016),
    ];
    const binKeepout = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(binKeepoutPts),
      new THREE.LineBasicMaterial({
        color: 0xff6b6b,
        transparent: true,
        opacity: 0.55,
      })
    );
    this.mujocoRoot.add(binKeepout);
  }

  private raycastTabletop(event: PointerEvent): { x: number; y: number } | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointerNdc.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    this.pointerNdc.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;

    this.raycaster.setFromCamera(this.pointerNdc, this.camera);
    const hit = this.raycaster.ray.intersectPlane(this.tablePlaneWorld, this.hitWorld);
    if (!hit) return null;

    const local = this.mujocoRoot.worldToLocal(this.hitWorld.clone());
    return { x: local.x, y: local.y };
  }

  private handlePointerDown = (event: PointerEvent): void => {
    if (event.button !== 0) return;
    this.pointerDownPos = { x: event.clientX, y: event.clientY };
  };

  private handlePointerMove = (event: PointerEvent): void => {
    const pt = this.raycastTabletop(event);
    const { table } = WORKSPACE;

    if (
      !pt ||
      pt.x < table.minX ||
      pt.x > table.maxX ||
      pt.y < table.minY ||
      pt.y > table.maxY
    ) {
      this.hoverMarker.visible = false;
      return;
    }

    const check = validateCubePlacement(pt.x, pt.y);
    this.hoverMaterial.color.setHex(check.valid ? 0x35d07f : 0xff4d4f);
    this.hoverMarker.position.set(pt.x, pt.y, 0.002);
    this.hoverMarker.visible = true;
  };

  private handlePointerUp = (event: PointerEvent): void => {
    if (event.button !== 0 || !this.pointerDownPos) return;

    const dist = Math.hypot(
      event.clientX - this.pointerDownPos.x,
      event.clientY - this.pointerDownPos.y
    );
    this.pointerDownPos = null;

    if (dist > 5 || !this.tableClickHandler) return;

    const pt = this.raycastTabletop(event);
    if (!pt) return;
    this.tableClickHandler(pt.x, pt.y);
  };

  private handlePointerLeave = (): void => {
    this.hoverMarker.visible = false;
    this.pointerDownPos = null;
  };

  private buildGeoms(mujoco: MujocoModule, model: MujocoModel): void {
    const G = mujoco.mjtGeom;
    const meshGeomCache = new Map<number, THREE.BufferGeometry>();
    const floorTexture = createCheckerTexture();

    for (let i = 0; i < model.ngeom; i++) {
      const group = model.geom_group[i] as number;
      if (group >= 3) continue;

      const type = model.geom_type[i] as number;
      const sx = model.geom_size[i * 3 + 0] as number;
      const sy = model.geom_size[i * 3 + 1] as number;
      const sz = model.geom_size[i * 3 + 2] as number;

      let geometry: THREE.BufferGeometry | null = null;
      let isPlane = false;

      if (type === G.mjGEOM_PLANE.value) {
        isPlane = true;
        const w = sx > 0 ? sx * 2 : 10;
        const h = sy > 0 ? sy * 2 : 10;
        geometry = new THREE.PlaneGeometry(w, h);
      } else if (type === G.mjGEOM_SPHERE.value) {
        geometry = new THREE.SphereGeometry(sx, 24, 16);
      } else if (type === G.mjGEOM_CAPSULE.value) {
        geometry = new THREE.CapsuleGeometry(sx, sy * 2, 12, 24);
        geometry.rotateX(Math.PI / 2);
      } else if (type === G.mjGEOM_ELLIPSOID.value) {
        geometry = new THREE.SphereGeometry(1, 24, 16);
        geometry.scale(sx, sy, sz);
      } else if (type === G.mjGEOM_CYLINDER.value) {
        geometry = new THREE.CylinderGeometry(sx, sx, sy * 2, 24);
        geometry.rotateX(Math.PI / 2);
      } else if (type === G.mjGEOM_BOX.value) {
        geometry = new THREE.BoxGeometry(sx * 2, sy * 2, sz * 2);
      } else if (type === G.mjGEOM_MESH.value) {
        const meshId = model.geom_dataid[i] as number;
        if (meshId >= 0) {
          geometry = meshGeomCache.get(meshId) ?? null;
          if (!geometry) {
            geometry = buildMeshGeometry(model, meshId);
            meshGeomCache.set(meshId, geometry);
          }
        }
      }

      if (!geometry) continue;

      const matId = model.geom_matid[i] as number;
      let r: number;
      let g: number;
      let b: number;
      let a: number;

      if (matId >= 0) {
        r = model.mat_rgba[matId * 4 + 0] as number;
        g = model.mat_rgba[matId * 4 + 1] as number;
        b = model.mat_rgba[matId * 4 + 2] as number;
        a = model.mat_rgba[matId * 4 + 3] as number;
      } else {
        r = model.geom_rgba[i * 4 + 0] as number;
        g = model.geom_rgba[i * 4 + 1] as number;
        b = model.geom_rgba[i * 4 + 2] as number;
        a = model.geom_rgba[i * 4 + 3] as number;
      }

      const material = isPlane
        ? new THREE.MeshStandardMaterial({
            map: floorTexture,
            roughness: 0.85,
            metalness: 0.05,
          })
        : new THREE.MeshStandardMaterial({
            color: new THREE.Color(r, g, b),
            roughness: 0.45,
            metalness: 0.25,
            transparent: a < 0.99,
            opacity: a,
          });

      const mesh = new THREE.Mesh(geometry, material);
      mesh.castShadow = !isPlane;
      mesh.receiveShadow = true;

      this.mujocoRoot.add(mesh);
      this.geomMeshes.push({ geomIndex: i, mesh });
    }
  }

  public sync(data: MujocoData): void {
    const xpos = data.geom_xpos;
    const xmat = data.geom_xmat;

    for (const { geomIndex, mesh } of this.geomMeshes) {
      const p = geomIndex * 3;
      mesh.position.set(
        xpos[p + 0] as number,
        xpos[p + 1] as number,
        xpos[p + 2] as number
      );

      const m = geomIndex * 9;
      this.tmpMatrix.set(
        xmat[m + 0] as number, xmat[m + 1] as number, xmat[m + 2] as number, 0,
        xmat[m + 3] as number, xmat[m + 4] as number, xmat[m + 5] as number, 0,
        xmat[m + 6] as number, xmat[m + 7] as number, xmat[m + 8] as number, 0,
        0, 0, 0, 1
      );
      mesh.quaternion.setFromRotationMatrix(this.tmpMatrix);
    }

    if (this.rejectMarker.visible && performance.now() > this.rejectUntil) {
      this.rejectMarker.visible = false;
    }
  }

  public render(): void {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  private handleResize = (): void => {
    const width = this.container.clientWidth || window.innerWidth;
    const height = this.container.clientHeight || window.innerHeight;
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  };
}