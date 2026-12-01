import React, { useEffect, useMemo, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { buildWallSegments, robotTransform, type OccupancyGrid } from '../../../../packages/wow-core/src/mazeMesh.js';

interface Pose { row: number; col: number; heading: number }
interface Props { rows: number; cols: number; pitchM: number; walls: OccupancyGrid | null; pose: Pose; visible: boolean }
const cssColor = (name: string) => getComputedStyle(document.documentElement).getPropertyValue(name).trim() || getComputedStyle(document.body).color;
const disposeObject = (object: THREE.Object3D) => {
  object.traverse(node => {
    const mesh = node as THREE.Mesh;
    mesh.geometry?.dispose?.();
    if (Array.isArray(mesh.material)) mesh.material.forEach(material => material.dispose());
    else mesh.material?.dispose();
  });
};

export default function Maze3DView({ rows, cols, pitchM, walls, pose, visible }: Props) {
  const host = useRef<HTMLDivElement | null>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);
  const wallRoot = useRef<THREE.Group | null>(null);
  const robotRef = useRef<THREE.Group | null>(null);
  const resetCameraRef = useRef<() => void>(() => {});
  const segments = useMemo(
    () => buildWallSegments(rows, cols, walls, pitchM),
    [rows, cols, pitchM, walls?.width, walls?.height, walls?.resolution, walls?.data],
  );

  useEffect(() => {
    const element = host.current;
    if (!element) return;
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(cssColor('--color-bg-base'));
    const camera = new THREE.PerspectiveCamera(45, 1, 0.01, Math.max(30, rows * pitchM * 8));
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    element.appendChild(renderer.domElement);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    const center = new THREE.Vector3(cols * pitchM / 2, 0, -rows * pitchM / 2);
    controls.target.copy(center);

    const group = new THREE.Group();
    scene.add(group); wallRoot.current = group;
    const robot = new THREE.Group();
    const robotColor = new THREE.Color(cssColor('--color-success'));
    const body = new THREE.Mesh(new THREE.BoxGeometry(pitchM * 0.48, pitchM * 0.16, pitchM * 0.48), new THREE.MeshBasicMaterial({ color: robotColor }));
    body.position.y = pitchM * 0.13;
    robot.add(body);
    const arrowColor = cssColor('--color-accent') || cssColor('--color-primary');
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, pitchM * 0.25, 0), pitchM * 0.55, new THREE.Color(arrowColor));
    robot.add(arrow);
    scene.add(robot); robotRef.current = robot;

    const resize = () => {
      const rect = element.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return;
      camera.aspect = rect.width / rect.height;
      camera.updateProjectionMatrix();
      renderer.setSize(rect.width, rect.height, false);
    };
    const observer = new ResizeObserver(resize);
    observer.observe(element); resize();
    const setDefaultCamera = () => {
      camera.position.set(center.x + cols * pitchM * 0.95, Math.max(rows, cols) * pitchM * 1.35, center.z + rows * pitchM * 0.95);
      camera.lookAt(center); controls.target.copy(center); controls.update();
    };
    setDefaultCamera(); resetCameraRef.current = setDefaultCamera;
    sceneRef.current = scene; rendererRef.current = renderer; cameraRef.current = camera; controlsRef.current = controls;

    return () => {
      observer.disconnect(); controls.dispose();
      disposeObject(scene);
      renderer.dispose(); renderer.domElement.remove();
      sceneRef.current = null; rendererRef.current = null; cameraRef.current = null;
      controlsRef.current = null; wallRoot.current = null; robotRef.current = null;
    };
  }, [rows, cols, pitchM]);

  useEffect(() => {
    const root = wallRoot.current, scene = sceneRef.current;
    if (!root || !scene) return;
    for (const child of [...root.children]) { root.remove(child); disposeObject(child); }
    const wallMaterial = new THREE.MeshBasicMaterial({ color: new THREE.Color(cssColor('--color-primary')) });
    const unknownMaterial = new THREE.MeshBasicMaterial({ color: new THREE.Color(cssColor('--color-text-muted')), transparent: true, opacity: 0.22, depthWrite: false });
    const wallHeight = pitchM * 0.16, thickness = pitchM * 0.035;
    for (const segment of segments) {
      const geometry = new THREE.BoxGeometry(segment.len, wallHeight, thickness);
      const mesh = new THREE.Mesh(geometry, segment.state === 'WALL' ? wallMaterial : unknownMaterial);
      mesh.position.set(segment.x, wallHeight / 2, segment.z);
      mesh.rotation.y = segment.rotY;
      root.add(mesh);
    }
    // One reusable ground grid gives scale without competing with the live occupancy walls.
    const grid = new THREE.GridHelper(Math.max(rows, cols) * pitchM, Math.max(rows, cols), new THREE.Color(cssColor('--color-border-subtle')), new THREE.Color(cssColor('--color-border-subtle')));
    grid.position.set(cols * pitchM / 2, -0.005, -rows * pitchM / 2);
    const gridMaterials = Array.isArray(grid.material) ? grid.material : [grid.material];
    gridMaterials.forEach(material => { const line = material as THREE.LineBasicMaterial; line.transparent = true; line.opacity = 0.28; });
    root.add(grid);
    return () => { for (const child of [...root.children]) { root.remove(child); disposeObject(child); } };
  }, [segments, rows, cols, pitchM]);

  useEffect(() => {
    const robot = robotRef.current;
    if (!robot) return;
    const transform = robotTransform(pose, pitchM);
    robot.position.set(transform.x, 0, transform.z);
    robot.rotation.y = transform.rotY;
  }, [pose.row, pose.col, pose.heading, pitchM]);

  useEffect(() => {
    if (!visible) return;
    let frame = 0;
    const draw = () => {
      if (!visible) return;
      controlsRef.current?.update();
      const scene = sceneRef.current, camera = cameraRef.current, renderer = rendererRef.current;
      if (scene && camera && renderer) renderer.render(scene, camera);
      frame = requestAnimationFrame(draw);
    };
    frame = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(frame);
  }, [visible]);

  return <div style={styles.shell}>
    <div ref={host} data-testid="maze-3d-view" style={styles.canvas} />
    <button type="button" onClick={() => resetCameraRef.current()} style={styles.reset}>Reset camera</button>
  </div>;
}

const styles: Record<string, React.CSSProperties> = {
  shell:{position:'relative',width:'100%',height:'clamp(300px, 62vw, 520px)',minHeight:300,overflow:'hidden',borderRadius:'var(--radius-sm)',border:'1px solid var(--color-border-subtle)',background:'var(--color-bg-base)'},
  canvas:{width:'100%',height:'100%'},
  reset:{position:'absolute',right:10,top:10,minHeight:38,padding:'6px 10px',borderRadius:'var(--radius-sm)',border:'1px solid var(--color-border-subtle)',background:'var(--color-bg-card)',color:'var(--color-text-main)',fontWeight:700,cursor:'pointer'},
};
