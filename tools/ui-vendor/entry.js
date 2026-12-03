// Only what the admin UI's VRM view needs; esbuild tree-shakes the rest.
export {
  AmbientLight, BufferGeometry, Clock, Color, DirectionalLight, GridHelper, Group, Line, LineBasicMaterial,
  LineSegments, Matrix4, Mesh, MeshBasicMaterial, Object3D, PerspectiveCamera, Points, PointsMaterial,
  Quaternion, Scene, SphereGeometry, SRGBColorSpace, Vector3, WebGLRenderer, Float32BufferAttribute,
  AxesHelper, Euler,
} from 'three';
export { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
export { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
export { VRMLoaderPlugin, VRMUtils, VRMHumanBoneName } from '@pixiv/three-vrm';
