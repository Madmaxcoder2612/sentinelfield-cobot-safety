import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { SafetyState, SimConfig, SimSnapshot, Vec3 } from '../sim/types';
import { LIDAR_POS, OCCLUSION_PILLAR_POS, OCCLUSION_PILLAR_RADIUS } from '../sim/humanModel';
import { LINK_RADII } from '../sim/kinematics';

// Muted, realistic industrial indicator colors
const STATE_COLORS: Record<SafetyState, number> = {
  NORMAL: 0x16a34a, // clean green
  PREDICTIVE_SLOW: 0x0284c7, // slate blue
  CBF_DEFLECT: 0x7c3aed, // muted violet
  SAFE_STOP: 0xd97706, // industrial amber
  CYBER_FALLBACK: 0xdc2626, // safety red
};

function placeCylinderBetween(
  mesh: THREE.Mesh,
  a: Vec3,
  b: Vec3,
  radius: number
) {
  const va = new THREE.Vector3(a.x, a.y, a.z);
  const vb = new THREE.Vector3(b.x, b.y, b.z);
  const dir = new THREE.Vector3().subVectors(vb, va);
  const len = Math.max(0.001, dir.length());
  mesh.position.copy(va).addScaledVector(dir, 0.5);
  mesh.scale.set(radius, len, radius);
  const up = new THREE.Vector3(0, 1, 0);
  const quat = new THREE.Quaternion().setFromUnitVectors(up, dir.normalize());
  mesh.quaternion.copy(quat);
}

export class SentinelSceneController {
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private controls: OrbitControls;

  // Robot meshes
  private robotLinks: THREE.Mesh[] = [];
  private robotJoints: THREE.Mesh[] = [];
  private wristRing: THREE.Mesh;
  private gripperGroup: THREE.Group;
  private payloadMesh: THREE.Mesh;

  // Ghost legacy robot meshes
  private ghostGroup: THREE.Group;
  private ghostLinks: THREE.Mesh[] = [];
  private ghostJoints: THREE.Mesh[] = [];

  // Human operator meshes
  private humanTorso: THREE.Mesh;
  private humanHead: THREE.Mesh;
  private humanLimbs: THREE.Mesh[] = [];
  private humanJoints: THREE.Mesh[] = [];
  private humanHandMarker: THREE.Mesh;
  private spoofMarker: THREE.Mesh;
  private spoofLine: THREE.Line;

  // Understated CAD-style safety overlays
  private conformalGroup: THREE.Group;
  private conformalMeshes: THREE.Mesh[] = [];
  private riskFieldGroup: THREE.Group;
  private riskHaloTcp: THREE.Mesh;
  private riskHaloForearm: THREE.Mesh;
  private minSepLine: THREE.Line;
  private minSepMat: THREE.LineBasicMaterial;
  private deflectionLine: THREE.Line;
  private staticZonesGroup: THREE.Group;
  private lidarGroup: THREE.Group;
  private lidarRayLines: THREE.Line[] = [];
  private lidarBeaconMat: THREE.MeshStandardMaterial;

  // Shared materials updated per frame
  private statusMat: THREE.MeshStandardMaterial;
  private statusBaseRingMat: THREE.MeshBasicMaterial;
  private riskTcpMat: THREE.MeshBasicMaterial;
  private riskForearmMat: THREE.MeshBasicMaterial;
  private tcpTrailLine: THREE.Line;
  private tcpTrailPositions: Float32Array;
  private tcpTrailIdx = 0;

  private resizeObserver: ResizeObserver;

  constructor(container: HTMLElement) {
    this.container = container;

    // Renderer
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(container.clientWidth, container.clientHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    container.appendChild(this.renderer.domElement);

    // Light studio robotics lab backdrop
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xe6ebf0);
    this.scene.fog = new THREE.Fog(0xe6ebf0, 7.5, 18);

    // Camera
    this.camera = new THREE.PerspectiveCamera(
      40,
      container.clientWidth / Math.max(1, container.clientHeight),
      0.05,
      40
    );
    this.camera.position.set(-2.05, 1.92, 2.55);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.06;
    this.controls.target.set(0.05, 1.04, 0.18);
    this.controls.maxPolarAngle = Math.PI * 0.49;
    this.controls.minDistance = 1.15;
    this.controls.maxDistance = 6.5;
    this.controls.update();

    // Natural daylight studio lighting
    const hemi = new THREE.HemisphereLight(0xffffff, 0xcbd5e1, 1.05);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight(0xfffaf0, 1.55);
    keyLight.position.set(3.4, 5.6, 2.8);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);
    keyLight.shadow.camera.near = 0.5;
    keyLight.shadow.camera.far = 14;
    keyLight.shadow.camera.left = -2.8;
    keyLight.shadow.camera.right = 2.8;
    keyLight.shadow.camera.top = 2.8;
    keyLight.shadow.camera.bottom = -2.8;
    keyLight.shadow.bias = -0.0004;
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xdbeafe, 0.55);
    fillLight.position.set(-3.2, 2.5, -2.0);
    this.scene.add(fillLight);

    // Environment
    this.buildEnvironment();

    // Subtle status ring at robot base on workbench
    const baseHaloGeo = new THREE.RingGeometry(0.095, 0.115, 48);
    baseHaloGeo.rotateX(-Math.PI / 2);
    this.statusBaseRingMat = new THREE.MeshBasicMaterial({
      color: 0x16a34a,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.72,
    });
    const baseHalo = new THREE.Mesh(baseHaloGeo, this.statusBaseRingMat);
    baseHalo.position.set(0, 0.782, 0);
    this.scene.add(baseHalo);

    this.statusMat = new THREE.MeshStandardMaterial({
      color: 0x16a34a,
      emissive: 0x16a34a,
      emissiveIntensity: 0.45,
      roughness: 0.35,
    });

    // Subtle floor static zones
    this.staticZonesGroup = this.buildStaticZones();
    this.scene.add(this.staticZonesGroup);

    // Overhead sensor mast
    const { group: lidarGroup, beaconMat } = this.buildLidarGantry();
    this.lidarGroup = lidarGroup;
    this.lidarBeaconMat = beaconMat;
    this.scene.add(this.lidarGroup);

    // Cobot Arm
    this.gripperGroup = new THREE.Group();
    this.wristRing = this.buildRobotArm();

    // Anodized workpiece payload
    const payloadGeo = new THREE.BoxGeometry(0.068, 0.068, 0.068);
    const payloadMat = new THREE.MeshStandardMaterial({
      color: 0x3b82f6,
      metalness: 0.35,
      roughness: 0.35,
    });
    this.payloadMesh = new THREE.Mesh(payloadGeo, payloadMat);
    this.payloadMesh.castShadow = true;
    this.scene.add(this.payloadMesh);

    // Ghost Legacy Robot (subtle wireframe reference)
    this.ghostGroup = new THREE.Group();
    this.buildGhostRobot();
    this.scene.add(this.ghostGroup);

    // Human Operator
    const humanBuilt = this.buildHuman();
    this.humanTorso = humanBuilt.torso;
    this.humanHead = humanBuilt.head;
    this.humanHandMarker = humanBuilt.handMarker;
    this.spoofMarker = humanBuilt.spoofMarker;
    this.spoofLine = humanBuilt.spoofLine;

    // Minimalist Conformal Prediction Spheres
    this.conformalGroup = new THREE.Group();
    const coneSphereGeo = new THREE.SphereGeometry(1, 20, 16);
    for (let i = 0; i < 5; i++) {
      const mat = new THREE.MeshBasicMaterial({
        color: 0x0284c7,
        transparent: true,
        opacity: 0.14 - i * 0.022,
        depthWrite: false,
      });
      const mesh = new THREE.Mesh(coneSphereGeo, mat);
      this.conformalMeshes.push(mesh);
      this.conformalGroup.add(mesh);
    }
    this.scene.add(this.conformalGroup);

    // Single understated translucent safety bubble around TCP & forearm
    this.riskFieldGroup = new THREE.Group();
    this.riskTcpMat = new THREE.MeshBasicMaterial({
      color: 0x0284c7,
      transparent: true,
      opacity: 0.1,
      depthWrite: false,
    });
    this.riskForearmMat = new THREE.MeshBasicMaterial({
      color: 0x0284c7,
      transparent: true,
      opacity: 0.07,
      depthWrite: false,
    });
    this.riskHaloTcp = new THREE.Mesh(new THREE.SphereGeometry(1, 24, 18), this.riskTcpMat);
    this.riskHaloForearm = new THREE.Mesh(new THREE.SphereGeometry(1, 18, 14), this.riskForearmMat);
    this.riskFieldGroup.add(this.riskHaloTcp, this.riskHaloForearm);
    this.scene.add(this.riskFieldGroup);

    // Minimum separation connector
    this.minSepMat = new THREE.LineBasicMaterial({ color: 0x16a34a, transparent: true, opacity: 0.75 });
    this.minSepLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      this.minSepMat
    );
    this.scene.add(this.minSepLine);

    // Deflection vector line
    this.deflectionLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0x7c3aed, transparent: true, opacity: 0.85 })
    );
    this.scene.add(this.deflectionLine);

    // Subtle TCP motion trail
    const trailLen = 40;
    this.tcpTrailPositions = new Float32Array(trailLen * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(this.tcpTrailPositions, 3));
    this.tcpTrailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({ color: 0x64748b, transparent: true, opacity: 0.42 })
    );
    this.scene.add(this.tcpTrailLine);

    this.resizeObserver = new ResizeObserver(() => this.handleResize());
    this.resizeObserver.observe(container);
  }

  private buildEnvironment() {
    // Clean light-grey concrete/epoxy lab floor
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(20, 20),
      new THREE.MeshStandardMaterial({ color: 0xdbe2ea, roughness: 0.85, metalness: 0.04 })
    );
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    this.scene.add(floor);

    const grid = new THREE.GridHelper(12, 24, 0xbfc9d4, 0xcfd7e0);
    grid.position.y = 0.002;
    this.scene.add(grid);

    // Natural industrial workbench (warm matte laminate/ash top)
    const benchTop = new THREE.Mesh(
      new THREE.BoxGeometry(1.56, 0.052, 0.88),
      new THREE.MeshStandardMaterial({ color: 0xc8b39a, roughness: 0.72, metalness: 0.04 })
    );
    benchTop.position.set(0, 0.754, 0);
    benchTop.castShadow = true;
    benchTop.receiveShadow = true;
    this.scene.add(benchTop);

    // Brushed steel frame/legs
    const legGeo = new THREE.BoxGeometry(0.055, 0.728, 0.055);
    const legMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.55, roughness: 0.42 });
    for (const lx of [-0.7, 0.7]) {
      for (const lz of [-0.36, 0.36]) {
        const leg = new THREE.Mesh(legGeo, legMat);
        leg.position.set(lx, 0.364, lz);
        leg.castShadow = true;
        leg.receiveShadow = true;
        this.scene.add(leg);
      }
    }

    // Simple matte steel crossbars
    const barMat = legMat;
    const barFront = new THREE.Mesh(new THREE.BoxGeometry(1.4, 0.032, 0.032), barMat);
    barFront.position.set(0, 0.16, 0.36);
    this.scene.add(barFront);
    const barBack = new THREE.Mesh(new THREE.BoxGeometry(1.4, 0.032, 0.032), barMat);
    barBack.position.set(0, 0.16, -0.36);
    this.scene.add(barBack);

    // Pick & Place fixture trays
    const makeTray = (x: number, z: number, color: number) => {
      const tray = new THREE.Mesh(
        new THREE.BoxGeometry(0.24, 0.014, 0.22),
        new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.65 })
      );
      tray.position.set(x, 0.787, z);
      tray.receiveShadow = true;
      this.scene.add(tray);

      const border = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(0.242, 0.016, 0.222)),
        new THREE.LineBasicMaterial({ color })
      );
      border.position.set(x, 0.787, z);
      this.scene.add(border);
    };
    makeTray(-0.46, 0.14, 0x0284c7);
    makeTray(0.48, 0.08, 0x16a34a);

    // Structural column (creates real sensor blind spot)
    const pillar = new THREE.Mesh(
      new THREE.CylinderGeometry(OCCLUSION_PILLAR_RADIUS, OCCLUSION_PILLAR_RADIUS, 2.3, 28),
      new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.65, metalness: 0.2 })
    );
    pillar.position.set(OCCLUSION_PILLAR_POS.x, 1.15, OCCLUSION_PILLAR_POS.z);
    pillar.castShadow = true;
    pillar.receiveShadow = true;
    this.scene.add(pillar);

    // Muted amber safety tape band
    const band = new THREE.Mesh(
      new THREE.CylinderGeometry(OCCLUSION_PILLAR_RADIUS + 0.003, OCCLUSION_PILLAR_RADIUS + 0.003, 0.06, 28),
      new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.55 })
    );
    band.position.set(OCCLUSION_PILLAR_POS.x, 1.08, OCCLUSION_PILLAR_POS.z);
    this.scene.add(band);
  }

  private buildStaticZones(): THREE.Group {
    const g = new THREE.Group();
    const makeRing = (inner: number, outer: number, color: number, opacity: number) => {
      const geo = new THREE.RingGeometry(inner, outer, 64);
      geo.rotateX(-Math.PI / 2);
      const mesh = new THREE.Mesh(
        geo,
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false })
      );
      mesh.position.y = 0.006;
      return mesh;
    };
    g.add(makeRing(0.89, 0.915, 0xdc2626, 0.42));
    g.add(makeRing(1.31, 1.335, 0xd97706, 0.35));
    return g;
  }

  private buildLidarGantry(): { group: THREE.Group; beaconMat: THREE.MeshStandardMaterial } {
    const g = new THREE.Group();
    const frameMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.55, roughness: 0.4 });
    const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.032, 2.38, 16), frameMat);
    mast.position.set(0, 1.19, -0.56);
    mast.castShadow = true;
    g.add(mast);

    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.048, 0.048, 0.3), frameMat);
    arm.position.set(0, 2.36, -0.45);
    g.add(arm);

    const housing = new THREE.Mesh(
      new THREE.CylinderGeometry(0.068, 0.06, 0.062, 24),
      new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.5, roughness: 0.35 })
    );
    housing.position.set(LIDAR_POS.x, LIDAR_POS.y, LIDAR_POS.z);
    g.add(housing);

    const beaconMat = new THREE.MeshStandardMaterial({
      color: 0x0284c7,
      emissive: 0x0284c7,
      emissiveIntensity: 0.4,
    });
    const beacon = new THREE.Mesh(new THREE.SphereGeometry(0.028, 16, 12), beaconMat);
    beacon.position.set(LIDAR_POS.x, LIDAR_POS.y - 0.032, LIDAR_POS.z);
    g.add(beacon);

    for (let i = 0; i < 4; i++) {
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(LIDAR_POS.x, LIDAR_POS.y - 0.03, LIDAR_POS.z),
          new THREE.Vector3(),
        ]),
        new THREE.LineBasicMaterial({ color: 0x64748b, transparent: true, opacity: 0.25 })
      );
      this.lidarRayLines.push(line);
      g.add(line);
    }

    return { group: g, beaconMat };
  }

  private buildRobotArm(): THREE.Mesh {
    // Realistic matte ceramic-white & dark slate industrial cobot
    const shellMat = new THREE.MeshStandardMaterial({ color: 0xf1f5f9, roughness: 0.38, metalness: 0.14 });
    const jointMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.42, metalness: 0.45 });

    const cylGeo = new THREE.CylinderGeometry(1, 1, 1, 20);
    const sphGeo = new THREE.SphereGeometry(1, 20, 16);

    for (let i = 0; i < 5; i++) {
      const link = new THREE.Mesh(cylGeo, i === 4 ? jointMat : shellMat);
      link.castShadow = true;
      link.receiveShadow = true;
      this.robotLinks.push(link);
      this.scene.add(link);
    }

    for (let i = 0; i < 5; i++) {
      const joint = new THREE.Mesh(sphGeo, jointMat);
      const r = LINK_RADII[i] * 1.1;
      joint.scale.set(r, r, r);
      joint.castShadow = true;
      this.robotJoints.push(joint);
      this.scene.add(joint);
    }

    // Single understated status LED collar on wrist (like a real cobot)
    const wristRing = new THREE.Mesh(
      new THREE.TorusGeometry(0.042, 0.006, 12, 28),
      this.statusMat
    );
    this.scene.add(wristRing);

    // Parallel gripper
    const palm = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.026, 0.052), jointMat);
    this.gripperGroup.add(palm);

    const fingerGeo = new THREE.BoxGeometry(0.015, 0.068, 0.03);
    const fingerMat = new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.6, roughness: 0.32 });
    const fL = new THREE.Mesh(fingerGeo, fingerMat);
    fL.position.set(-0.042, -0.042, 0);
    const fR = new THREE.Mesh(fingerGeo, fingerMat);
    fR.position.set(0.042, -0.042, 0);
    this.gripperGroup.add(fL, fR);
    this.scene.add(this.gripperGroup);

    return wristRing;
  }

  private buildGhostRobot() {
    const ghostMat = new THREE.MeshBasicMaterial({
      color: 0xd97706,
      transparent: true,
      opacity: 0.22,
      wireframe: true,
      depthWrite: false,
    });
    const cylGeo = new THREE.CylinderGeometry(1, 1, 1, 10);
    const sphGeo = new THREE.SphereGeometry(1, 10, 8);
    for (let i = 0; i < 5; i++) {
      const link = new THREE.Mesh(cylGeo, ghostMat);
      this.ghostLinks.push(link);
      this.ghostGroup.add(link);

      const joint = new THREE.Mesh(sphGeo, ghostMat);
      const r = LINK_RADII[i] * 1.02;
      joint.scale.set(r, r, r);
      this.ghostJoints.push(joint);
      this.ghostGroup.add(joint);
    }
  }

  private buildHuman() {
    // Muted, natural workwear palette
    const shirtMat = new THREE.MeshStandardMaterial({ color: 0x3b4e66, roughness: 0.78, metalness: 0.04 });
    const trouserMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.82, metalness: 0.04 });
    const skinMat = new THREE.MeshStandardMaterial({ color: 0xd6b8a0, roughness: 0.62 });

    const torso = new THREE.Mesh(new THREE.CylinderGeometry(0.155, 0.138, 0.56, 18), shirtMat);
    torso.castShadow = true;
    this.scene.add(torso);

    const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.052, 0.14, 14), skinMat);
    neck.castShadow = true;
    this.scene.add(neck);
    this.humanLimbs.push(neck);

    const head = new THREE.Mesh(new THREE.SphereGeometry(0.102, 18, 16), skinMat);
    head.castShadow = true;
    this.scene.add(head);

    const cylGeo = new THREE.CylinderGeometry(1, 1, 1, 14);
    for (let i = 0; i < 6; i++) {
      const limb = new THREE.Mesh(cylGeo, i >= 4 ? trouserMat : shirtMat);
      limb.castShadow = true;
      this.humanLimbs.push(limb);
      this.scene.add(limb);
    }
    const sphGeo = new THREE.SphereGeometry(1, 12, 10);
    for (let i = 0; i < 6; i++) {
      const j = new THREE.Mesh(sphGeo, i >= 4 ? shirtMat : skinMat);
      const r = i >= 4 ? 0.054 : 0.038;
      j.scale.set(r, r, r);
      this.humanJoints.push(j);
      this.scene.add(j);
    }

    // Minimal subtle tracking ring on right hand
    const handMarker = new THREE.Mesh(
      new THREE.TorusGeometry(0.052, 0.004, 10, 24),
      new THREE.MeshBasicMaterial({ color: 0x0284c7, transparent: true, opacity: 0.55 })
    );
    handMarker.rotation.x = Math.PI / 2;
    this.scene.add(handMarker);

    // Spoofed perception marker (hidden unless spoof fault active)
    const spoofMarker = new THREE.Mesh(
      new THREE.OctahedronGeometry(0.072, 0),
      new THREE.MeshBasicMaterial({ color: 0xdc2626, wireframe: true, transparent: true, opacity: 0.85 })
    );
    spoofMarker.visible = false;
    this.scene.add(spoofMarker);

    const spoofLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0xdc2626, transparent: true, opacity: 0.7 })
    );
    spoofLine.visible = false;
    this.scene.add(spoofLine);

    return { torso, head, handMarker, spoofMarker, spoofLine };
  }

  public update(snapshot: SimSnapshot, config: SimConfig) {
    const stateColor = STATE_COLORS[snapshot.metrics.safetyState];
    this.statusMat.color.setHex(stateColor);
    this.statusMat.emissive.setHex(stateColor);
    this.statusBaseRingMat.color.setHex(stateColor);

    // Update cobot pose
    const pts = snapshot.robot.positions;
    for (let i = 0; i < 5; i++) {
      placeCylinderBetween(this.robotLinks[i], pts[i], pts[i + 1], LINK_RADII[i] * 0.72);
      this.robotJoints[i].position.set(pts[i].x, pts[i].y, pts[i].z);
    }

    // Subtle status ring at wrist4
    const tcp = pts[5];
    const wrist = pts[4];
    const dir = new THREE.Vector3(tcp.x - wrist.x, tcp.y - wrist.y, tcp.z - wrist.z).normalize();
    this.wristRing.position.set(wrist.x, wrist.y, wrist.z);
    this.wristRing.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir);

    this.gripperGroup.position.set(tcp.x, tcp.y, tcp.z);
    this.gripperGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), dir);

    // Payload cube
    this.payloadMesh.position.set(
      snapshot.payloadWorldPos.x,
      snapshot.payloadWorldPos.y,
      snapshot.payloadWorldPos.z
    );
    const pScale = 0.85 + config.payloadKg * 0.08;
    this.payloadMesh.scale.set(pScale, pScale, pScale);

    // Ghost Legacy Robot
    const showGhost = config.showGhostLegacy || config.mode === 'compare';
    this.ghostGroup.visible = showGhost;
    if (showGhost) {
      const gPts = snapshot.ghostRobot.positions;
      for (let i = 0; i < 5; i++) {
        placeCylinderBetween(this.ghostLinks[i], gPts[i], gPts[i + 1], LINK_RADII[i] * 0.68);
        this.ghostJoints[i].position.set(gPts[i].x, gPts[i].y, gPts[i].z);
      }
    }

    // Update Human Operator
    const h = snapshot.human;
    this.humanTorso.position.set(h.torsoPos.x, h.torsoPos.y + 0.07, h.torsoPos.z);
    this.humanTorso.rotation.y = h.torsoFacing;
    this.humanHead.position.set(h.headPos.x, h.headPos.y, h.headPos.z);
    // Neck sits at index 0 of humanLimbs
    placeCylinderBetween(
      this.humanLimbs[0],
      { x: h.torsoPos.x, y: h.torsoPos.y + 0.34, z: h.torsoPos.z },
      { x: h.headPos.x, y: h.headPos.y - 0.06, z: h.headPos.z },
      0.046
    );

    placeCylinderBetween(this.humanLimbs[1], h.rightShoulder, h.rightElbow, 0.044);
    placeCylinderBetween(this.humanLimbs[2], h.rightElbow, h.rightHand, 0.035);
    placeCylinderBetween(this.humanLimbs[3], h.leftShoulder, h.leftElbow, 0.044);
    placeCylinderBetween(this.humanLimbs[4], h.leftElbow, h.leftHand, 0.035);
    const hipR: Vec3 = { x: h.torsoPos.x + 0.09, y: 0.84, z: h.torsoPos.z };
    const hipL: Vec3 = { x: h.torsoPos.x - 0.09, y: 0.84, z: h.torsoPos.z };
    placeCylinderBetween(this.humanLimbs[5], hipR, h.rightFoot, 0.056);
    placeCylinderBetween(this.humanLimbs[6], hipL, h.leftFoot, 0.056);

    this.humanJoints[0].position.set(h.rightElbow.x, h.rightElbow.y, h.rightElbow.z);
    this.humanJoints[1].position.set(h.leftElbow.x, h.leftElbow.y, h.leftElbow.z);
    this.humanJoints[2].position.set(h.rightHand.x, h.rightHand.y, h.rightHand.z);
    this.humanJoints[3].position.set(h.leftHand.x, h.leftHand.y, h.leftHand.z);
    this.humanJoints[4].position.set(h.rightShoulder.x, h.rightShoulder.y, h.rightShoulder.z);
    this.humanJoints[5].position.set(h.leftShoulder.x, h.leftShoulder.y, h.leftShoulder.z);

    this.humanHandMarker.position.set(h.rightHand.x, h.rightHand.y, h.rightHand.z);

    // Spoofed perception ghost
    this.spoofMarker.visible = h.spoofActive;
    this.spoofLine.visible = h.spoofActive;
    if (h.spoofActive) {
      this.spoofMarker.position.set(h.spoofedHandPos.x, h.spoofedHandPos.y, h.spoofedHandPos.z);
      this.spoofLine.geometry.setFromPoints([
        new THREE.Vector3(h.rightHand.x, h.rightHand.y, h.rightHand.z),
        new THREE.Vector3(h.spoofedHandPos.x, h.spoofedHandPos.y, h.spoofedHandPos.z),
      ]);
    }

    // Subtle Conformal Uncertainty Cone
    this.conformalGroup.visible = config.showConformalCone;
    if (config.showConformalCone) {
      const coneColor = h.spoofActive ? 0xdc2626 : h.isOccluded ? 0xd97706 : 0x0284c7;
      h.conformalCone.forEach((pt, idx) => {
        const mesh = this.conformalMeshes[idx];
        if (!mesh) return;
        mesh.position.set(pt.center.x, pt.center.y, pt.center.z);
        mesh.scale.set(pt.radius, pt.radius, pt.radius);
        const mat = mesh.material as THREE.MeshBasicMaterial;
        mat.color.setHex(coneColor);
        mat.opacity = (h.isOccluded || h.spoofActive ? 0.18 : 0.12) * (1 - idx * 0.15);
      });
    }

    // Subtle CAD-style safety bubble
    this.riskFieldGroup.visible = config.showRiskField;
    if (config.showRiskField) {
      const intensity = snapshot.metrics.riskFieldIntensity;
      const rTcp = 0.16 + snapshot.metrics.requiredAiDistM * 0.24 + intensity * 0.06;
      this.riskHaloTcp.position.set(tcp.x, tcp.y, tcp.z);
      this.riskHaloTcp.scale.set(rTcp, rTcp, rTcp);
      this.riskTcpMat.color.setHex(stateColor);
      this.riskTcpMat.opacity = 0.08 + intensity * 0.06;

      const midForearm = {
        x: (pts[2].x + pts[3].x) * 0.5,
        y: (pts[2].y + pts[3].y) * 0.5,
        z: (pts[2].z + pts[3].z) * 0.5,
      };
      this.riskHaloForearm.position.set(midForearm.x, midForearm.y, midForearm.z);
      const rf = 0.14 + intensity * 0.05;
      this.riskHaloForearm.scale.set(rf, rf, rf);
      this.riskForearmMat.color.setHex(stateColor);
    }

    // Minimum separation connector
    this.minSepMat.color.setHex(stateColor);
    this.minSepLine.geometry.setFromPoints([
      new THREE.Vector3(
        snapshot.metrics.closestRobotPt.x,
        snapshot.metrics.closestRobotPt.y,
        snapshot.metrics.closestRobotPt.z
      ),
      new THREE.Vector3(
        snapshot.metrics.closestHumanPt.x,
        snapshot.metrics.closestHumanPt.y,
        snapshot.metrics.closestHumanPt.z
      ),
    ]);

    // Deflection vector
    const dMag = snapshot.metrics.deflectionMagnitudeM;
    this.deflectionLine.visible = dMag > 0.015;
    if (this.deflectionLine.visible) {
      this.deflectionLine.geometry.setFromPoints([
        new THREE.Vector3(tcp.x, tcp.y, tcp.z),
        new THREE.Vector3(
          tcp.x + snapshot.aiDeflectionVec.x * 1.4,
          tcp.y + snapshot.aiDeflectionVec.y * 1.4,
          tcp.z + snapshot.aiDeflectionVec.z * 1.4
        ),
      ]);
    }

    // Static zones visibility
    this.staticZonesGroup.visible = config.showStaticZones || config.mode === 'legacy_ssm';

    // Subtle LiDAR rays
    const lidarColor = h.spoofActive ? 0xdc2626 : h.isOccluded ? 0xd97706 : 0x64748b;
    this.lidarBeaconMat.color.setHex(lidarColor);
    this.lidarBeaconMat.emissive.setHex(lidarColor);
    const lidarTargets = [h.headPos, h.torsoPos, h.rightHand, h.leftHand];
    this.lidarRayLines.forEach((line, i) => {
      line.visible = config.showLidarBeams;
      if (!config.showLidarBeams) return;
      const mat = line.material as THREE.LineBasicMaterial;
      mat.color.setHex(lidarColor);
      mat.opacity = h.isOccluded ? 0.14 : 0.24;
      const tgt = lidarTargets[i];
      line.geometry.setFromPoints([
        new THREE.Vector3(LIDAR_POS.x, LIDAR_POS.y - 0.03, LIDAR_POS.z),
        new THREE.Vector3(tgt.x, tgt.y, tgt.z),
      ]);
    });

    // Subtle TCP motion trail
    if (!config.paused) {
      const n = this.tcpTrailPositions.length / 3;
      for (let i = 0; i < n - 1; i++) {
        this.tcpTrailPositions[i * 3] = this.tcpTrailPositions[(i + 1) * 3];
        this.tcpTrailPositions[i * 3 + 1] = this.tcpTrailPositions[(i + 1) * 3 + 1];
        this.tcpTrailPositions[i * 3 + 2] = this.tcpTrailPositions[(i + 1) * 3 + 2];
      }
      this.tcpTrailPositions[(n - 1) * 3] = tcp.x;
      this.tcpTrailPositions[(n - 1) * 3 + 1] = tcp.y;
      this.tcpTrailPositions[(n - 1) * 3 + 2] = tcp.z;
      this.tcpTrailIdx += 1;
      if (this.tcpTrailIdx > 2) {
        this.tcpTrailLine.geometry.attributes.position.needsUpdate = true;
      }
    }

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  public resetCamera() {
    this.camera.position.set(-2.05, 1.92, 2.55);
    this.controls.target.set(0.05, 1.04, 0.18);
    this.controls.update();
  }

  private handleResize() {
    const w = this.container.clientWidth;
    const h = Math.max(1, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  public dispose() {
    this.resizeObserver.disconnect();
    this.controls.dispose();
    this.renderer.dispose();
    if (this.renderer.domElement.parentNode === this.container) {
      this.container.removeChild(this.renderer.domElement);
    }
  }
}
