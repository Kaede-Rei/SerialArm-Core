import * as THREE from './vendor/three/build/three.module.js';
import {Line2} from './vendor/three/jsm/lines/Line2.js';
import {LineGeometry} from './vendor/three/jsm/lines/LineGeometry.js';
import {LineMaterial} from './vendor/three/jsm/lines/LineMaterial.js';
import {OrbitControls} from './vendor/three/jsm/controls/OrbitControls.js';
import {GLTFLoader} from './vendor/three/jsm/loaders/GLTFLoader.js';
import {SmoothModelZoom} from './model-camera-zoom.mjs';
import {ModelCameraTransition} from './model-camera-transition.mjs';
import {bindTcpGimbal} from './model-tcp-gimbal.mjs';
import {gravityComMarkers} from './gravity-com-geometry.mjs';

// URDF RPY is a fixed-axis rotation Rz(yaw) * Ry(pitch) * Rx(roll)
const originQuaternion = rpy => {
  const [roll, pitch, yaw] = rpy || [0, 0, 0];
  return new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw)
    .multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), pitch))
    .multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), roll));
};
const originMatrix = origin => new THREE.Matrix4().compose(
  new THREE.Vector3(...(origin?.xyz || [0, 0, 0])),
  originQuaternion(origin?.rpy),
  new THREE.Vector3(1, 1, 1),
);
const frameMatrix = frame => new THREE.Matrix4().compose(
  new THREE.Vector3(...(frame?.position || [0, 0, 0])),
  new THREE.Quaternion(...(frame?.quaternion || [0, 0, 0, 1])),
  new THREE.Vector3(1, 1, 1),
);

function jacobiEigen(matrix) {
  const a = matrix.map(row => row.slice());
  const v = [[1,0,0],[0,1,0],[0,0,1]];
  for (let iter = 0; iter < 32; ++iter) {
    let p = 0, q = 1, max = Math.abs(a[0][1]);
    for (const [i,j] of [[0,2],[1,2]]) if (Math.abs(a[i][j]) > max) { p=i; q=j; max=Math.abs(a[i][j]); }
    if (max < 1e-12) break;
    const phi = 0.5 * Math.atan2(2 * a[p][q], a[q][q] - a[p][p]);
    const c = Math.cos(phi), s = Math.sin(phi);
    for (let k = 0; k < 3; ++k) {
      const apk = a[p][k], aqk = a[q][k];
      a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk;
    }
    for (let k = 0; k < 3; ++k) {
      const akp = a[k][p], akq = a[k][q];
      a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq;
      const vkp = v[k][p], vkq = v[k][q];
      v[k][p] = c * vkp - s * vkq; v[k][q] = s * vkp + c * vkq;
    }
  }
  return {values:[a[0][0],a[1][1],a[2][2]], vectors:v};
}

function inertiaShape(inertial) {
  if (!inertial?.valid || !(inertial.mass > 0)) return null;
  const {values, vectors} = jacobiEigen(inertial.inertia);
  const [ix, iy, iz] = values;
  const m = inertial.mass;
  const squares = [5 * (iy + iz - ix) / (2*m), 5 * (ix + iz - iy) / (2*m), 5 * (ix + iy - iz) / (2*m)];
  if (squares.some(v => !Number.isFinite(v) || v <= 0)) return null;
  const rotation = new THREE.Matrix4().set(
    vectors[0][0], vectors[0][1], vectors[0][2], 0,
    vectors[1][0], vectors[1][1], vectors[1][2], 0,
    vectors[2][0], vectors[2][1], vectors[2][2], 0,
    0, 0, 0, 1,
  );
  return {radii:squares.map(Math.sqrt), rotation};
}

function material(rgba, collision=false) {
  const c = rgba || (collision ? [0.1,0.65,1,0.25] : [0.67,0.69,0.74,1]);
  return new THREE.MeshStandardMaterial({
    color:new THREE.Color(c[0], c[1], c[2]), transparent:c[3] < 0.999 || collision,
    opacity:collision ? Math.min(c[3] ?? 1, 0.28) : c[3], wireframe:collision,
    roughness:0.68, metalness:0.08, side:THREE.DoubleSide,
  });
}

function disposeObject(object, {geometry = true, textures = true, materials:disposeMaterials = true} = {}) {
  const geometries = new Set(), materials = new Set(), images = new Set();
  object?.traverse(node => {
    if (geometry && node.geometry) geometries.add(node.geometry);
    for (const item of (Array.isArray(node.material) ? node.material : [node.material])) {
      if (!item) continue;
      materials.add(item);
      if (textures) for (const value of Object.values(item)) if (value?.isTexture) images.add(value);
    }
    if (textures && node.userData?.texture) images.add(node.userData.texture);
  });
  for (const value of geometries) value.dispose();
  if(disposeMaterials)for (const value of materials) value.dispose();
  for (const value of images) value.dispose();
}

function contextDiagnostics(gl) {
  const debug = gl.getExtension('WEBGL_debug_renderer_info');
  return {
    webgl2: typeof WebGL2RenderingContext !== 'undefined' && gl instanceof WebGL2RenderingContext,
    vendor: gl.getParameter(gl.VENDOR), renderer: gl.getParameter(gl.RENDERER),
    unmaskedVendor: debug ? gl.getParameter(debug.UNMASKED_VENDOR_WEBGL) : null,
    unmaskedRenderer: debug ? gl.getParameter(debug.UNMASKED_RENDERER_WEBGL) : null,
    version: gl.getParameter(gl.VERSION), shadingLanguageVersion: gl.getParameter(gl.SHADING_LANGUAGE_VERSION),
    attributes: gl.getContextAttributes(), maxTextureSize: gl.getParameter(gl.MAX_TEXTURE_SIZE),
  };
}

export class SerialArmModelView {
  constructor(container, resourceReader, language = 'zh', {mode = 'normal', onStatus} = {}) {
    this.container = container;
    this.resourceReader = resourceReader;
    this.language = language;
    this.mode = mode === 'compatibility' ? 'compatibility' : 'normal';
    this.onStatus = onStatus;
    this.disposed = false; this.running = true; this.paused = false; this.needsRender = true;
    this.modelGeneration = 0; this.drawCount = 0; this.modelLoaded = false;
    this.modelStatus = 'empty'; this.modelErrors = []; this.modelError = null;
    this.ghostLinkGroups = new Map();
    this.meshGeometryCache = new Map(); this.ghostEdges = new Map(); this.dragMeshes = new Map();
    this.geometryJobs = new Map(); this.geometryJobSerial = 0;
    this.poseFrames = null; this.totalComVisual = null;
    this.status = 'initializing'; this.error = null; this.suspended = false;
    this.diagnostics = {threeRevision: THREE.REVISION, mode: this.mode, creationErrors: []};
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.002, 100);
    // URDF and the robot workspace use Z-up; OrbitControls defaults to Y-up
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(1.2, -0.9, 0.8);
    this.canvas = document.createElement('canvas');
    this.onCreationError = event => this.diagnostics.creationErrors.push(String(event.statusMessage || 'WebGL context creation failed'));
    this.onContextLost = event => {
      event.preventDefault();
      if (!this.disposed) this.failGraphics(new Error(event.statusMessage || 'WebGL context lost'), 'context', 'lost');
    };
    this.canvas.addEventListener('webglcontextcreationerror', this.onCreationError);
    this.canvas.addEventListener('webglcontextlost', this.onContextLost);
    try {
      const attributes = {antialias: this.mode !== 'compatibility', alpha: true};
      this.diagnostics.requestedAttributes = attributes;
      // One explicit WebGL2 request records the browser's creation error and avoids
      // Three.js trying a second context with different attributes after failure
      this.gl = this.canvas.getContext('webgl2', attributes);
      if (!this.gl) throw new Error('WebGL2 context creation failed');
      Object.assign(this.diagnostics, contextDiagnostics(this.gl));
      this.renderer = new THREE.WebGLRenderer({canvas: this.canvas, context: this.gl, ...attributes});
      this.pixelRatio = Math.min(globalThis.devicePixelRatio || 1, this.mode === 'compatibility' ? 1 : 2);
      this.renderer.setPixelRatio(this.pixelRatio);
      this.renderer.outputColorSpace = THREE.SRGBColorSpace;
      Object.assign(this.renderer.domElement.style,{display:'block',width:'100%',height:'100%',maxWidth:'100%',maxHeight:'100%'});
      container.replaceChildren(this.renderer.domElement);
      this.controls = new OrbitControls(this.camera, this.renderer.domElement);
      this.controls.enableDamping = true;
      this.controls.dampingFactor = 0.09;
      this.controls.enableRotate = true;
      this.controls.enablePan = true;
      this.controls.enableZoom = true;
      this.controls.screenSpacePanning = true;
      this.controls.zoomToCursor = true;
      this.controls.minPolarAngle = 0.001;
      this.controls.maxPolarAngle = Math.PI - 0.001;
      this.controls.mouseButtons.LEFT = THREE.MOUSE.ROTATE;
      this.controls.mouseButtons.MIDDLE = THREE.MOUSE.PAN;
      this.controls.mouseButtons.RIGHT = THREE.MOUSE.PAN;
      this.controls.target.set(0,0,0.2);
      const preference = globalThis.serialArmStudio?.motionPreference;
      this.smoothZoom = new SmoothModelZoom(this.controls, preference);
      this.cameraTransition = new ModelCameraTransition(this.controls, preference);
      this.installCameraTools();
      this.root = new THREE.Group();
      this.scene.add(this.root);
      this.scene.add(new THREE.HemisphereLight(0xffffff, 0x29313a, 2.3));
      const key = new THREE.DirectionalLight(0xffffff, 2.2); key.position.set(2,2,3); this.scene.add(key);
      this.grid = new THREE.GridHelper(2.5, 25); this.grid.rotateX(Math.PI/2); this.scene.add(this.grid);
      this.linkGroups = new Map(); this.frameHelpers = new Map(); this.jointAxes = []; this.labels=[]; this.effectiveGroups=[]; this.comparisonGroups=[]; this.objectVisibility={links:new Map(),linkFrames:new Map(),joints:new Map()};
      this.comGroup = new THREE.Group(); this.root.add(this.comGroup);
      this.layers = {visual:true, collision:false, linkFrames:false, jointAxes:true, com:false, inertia:false, labels:false};
      this.inertiaSource = 'urdf';
      this.applyTheme();
      this.resizeObserver = new ResizeObserver(() => this.resize()); this.resizeObserver.observe(container);
      this.onControlsChange = event => {
        if (event.type === 'start') {
          this.lastFrameTime = undefined;
          this.orbiting = true;
        }
        if (event.type === 'end') this.orbiting = false;
        this.requestRender();
      };
      this.controls.addEventListener('change', this.onControlsChange);
      this.controls.addEventListener('start', this.onControlsChange);
      this.controls.addEventListener('end', this.onControlsChange);
      this.controls.addEventListener('zoom-input', this.onControlsChange);
      this.onVisibilityChange = () => {
        if (document.hidden) this.stopScheduledDraw();
        else this.lastFrameTime = undefined;
        this.requestRender();
      };
      document.addEventListener('visibilitychange', this.onVisibilityChange);
      if (globalThis.IntersectionObserver) {
        this.intersectionObserver = new IntersectionObserver(entries => {
          this.offscreen = !entries[0]?.isIntersecting;
          if (this.offscreen) this.stopScheduledDraw();
          this.requestRender();
        });
        this.intersectionObserver.observe(container);
      }
      this.resize();
    } catch (cause) {
      const failure = new Error(cause?.message || String(cause), {cause});
      failure.name = 'GraphicsError'; failure.category = 'graphics'; failure.code = 'GRAPHICS_INITIALIZATION_FAILED';
      this.failGraphics(failure, 'initialization');
      failure.diagnostics = structuredClone(this.diagnostics);
      this.releaseResources();
      throw failure;
    }
  }

  getRenderState() {
    let meshCount = 0;
    this.root?.traverse(node => { if (node.isMesh && node.userData.layer === 'visual') meshCount++; });
    return {status: this.status, mode: this.mode, drawCount: this.drawCount, modelLoaded: this.modelLoaded,
      modelStatus: this.modelStatus, modelError: this.modelError ? {...this.modelError} : null,
      modelErrors: this.modelErrors.map(error => ({...error})),
      meshCount, renderCalls: this.renderer?.info.render.calls || 0, triangles: this.renderer?.info.render.triangles || 0,
      suspended: this.suspended, paused: this.paused, error: this.error ? {...this.error} : null,
      diagnostics: structuredClone(this.diagnostics)};
  }

  emitStatus() {
    try { this.onStatus?.(this.getRenderState()); }
    catch (error) { console.error('Model view status handler failed', error); }
  }

  pause() {
    if (this.disposed) return;
    this.paused = true; this.suspended = true;
    this.orbiting = false;
    this.stopScheduledDraw();
    if (this.controls) this.controls.enabled = false;
    this.smoothZoom?.cancel(); this.cameraTransition?.cancel();
  }

  attach(container, language = this.language) {
    if (this.disposed || !container) return false;
    this.pause();
    this.referenceDisplay?.detach();
    this.resizeObserver?.disconnect(); this.intersectionObserver?.disconnect();
    this.container = container; this.offscreen = false;
    if (language !== this.language) {
      this.language = language; this.cameraTools?.remove(); this.cameraHint?.remove();
      this.installCameraTools();
    }
    container.replaceChildren(this.canvas, this.cameraTools, this.cameraHint);
    this.resizeObserver?.observe(container); this.intersectionObserver?.observe(container);
    return true;
  }

  resume() {
    if (this.disposed || !this.running) return false;
    this.paused = false; this.lastFrameTime = undefined;
    if (this.controls) this.controls.enabled = true;
    this.resize(); this.requestRender();
    return true;
  }

  failGraphics(error, phase = 'render', status = 'failed') {
    if (this.disposed || ['failed', 'lost'].includes(this.status)) return;
    this.status = status; this.running = false;
    this.error = {name: error?.name || 'GraphicsError', message: error?.message || String(error),
      category: 'graphics', code: phase === 'initialization' ? 'GRAPHICS_INITIALIZATION_FAILED' : status === 'lost' ? 'GRAPHICS_CONTEXT_LOST' : 'GRAPHICS_RENDER_FAILED', phase};
    this.stopScheduledDraw();
    if (this.controls) this.controls.enabled = false;
    this.smoothZoom?.cancel(); this.cameraTransition?.cancel();
    this.emitStatus();
  }

  captureViewState() {
    if (!this.camera || !this.controls) return null;
    return {camera: {position: this.camera.position.toArray(), quaternion: this.camera.quaternion.toArray(),
      up: this.camera.up.toArray(), near: this.camera.near, far: this.camera.far, fov: this.camera.fov, zoom: this.camera.zoom},
      target: this.controls.target.toArray(), minDistance: this.controls.minDistance, maxDistance: this.controls.maxDistance,
      layers: {...this.layers}, objectVisibility: Object.fromEntries(Object.entries(this.objectVisibility).map(([key, values]) => [key, [...values]])),
      inertiaSource: this.inertiaSource, selection: this.selection || '', hasFramedModel: !!this.hasFramedModel};
  }

  restoreViewState(state) {
    if (!state || this.disposed || !this.controls) return;
    const vector = (value, size) => Array.isArray(value) && value.length === size && value.every(Number.isFinite);
    this.smoothZoom.cancel(); this.cameraTransition.cancel();
    const damping = this.controls.enableDamping;
    this.controls.enableDamping = false; this.controls.update(); this.controls.enableDamping = damping;
    if (vector(state.camera?.position, 3)) this.camera.position.fromArray(state.camera.position);
    if (vector(state.camera?.up, 3)) this.camera.up.fromArray(state.camera.up);
    if (vector(state.target, 3)) this.controls.target.fromArray(state.target);
    for (const key of ['near', 'far', 'fov', 'zoom']) if (Number.isFinite(state.camera?.[key]) && state.camera[key] > 0) this.camera[key] = state.camera[key];
    for (const key of ['minDistance', 'maxDistance']) if (Number.isFinite(state[key]) && state[key] > 0) this.controls[key] = state[key];
    this.camera.updateProjectionMatrix(); this.controls.update();
    if (vector(state.camera?.quaternion, 4)) this.camera.quaternion.fromArray(state.camera.quaternion);
    if (state.layers) this.layers = {...this.layers, ...state.layers};
    for (const values of Object.values(this.objectVisibility)) values.clear();
    for (const [kind, values] of Object.entries(state.objectVisibility || {})) {
      if (!this.objectVisibility[kind] || !Array.isArray(values)) continue;
      for (const item of values) if (Array.isArray(item) && typeof item[0] === 'string') this.objectVisibility[kind].set(item[0], item[1] !== false);
    }
    if (['urdf', 'core'].includes(state.inertiaSource)) this.inertiaSource = state.inertiaSource;
    this.hasFramedModel = state.hasFramedModel === true;
    this.select(state.selection || '');
    this.camera.updateMatrixWorld(); this.requestRender();
  }

  applyTheme() {
    if (this.disposed || !this.renderer) return;
    const style=getComputedStyle(document.documentElement);
    const token=(name,fallback)=>style.getPropertyValue(name).trim()||fallback;
    const colors={canvas:token('--viz-canvas','#fffbf7'),grid:token('--viz-grid','rgba(145,79,53,.11)'),
      label:token('--card-bg','#fffdf9'),ink:token('--text-primary','#38232f'),
      reference:token('--viz-reference','#6254a5'),estimated:token('--viz-estimated','#14756d')};
    const signature=JSON.stringify(colors);
    if(signature===this.themeSignature)return;
    this.themeColors=colors;this.themeSignature=signature;
    if (this.teachTrace) {
      const data=this.teachTrace.data;
      this.setTeachTrace(null); this.setTeachTrace(data);
    }
    this.renderer.setClearColor(colors.canvas,this.referenceDisplay?0:1);
    // CSS grid tokens include alpha; keep it on the existing material rather
    // than letting Three discard the alpha while parsing a Color.
    const rgba=colors.grid.match(/^rgba?\(\s*([\d.]+)[,\s]+([\d.]+)[,\s]+([\d.]+)(?:\s*[,/]\s*([\d.]+))?\s*\)$/);
    const gridColor=rgba?new THREE.Color(`rgb(${rgba[1]},${rgba[2]},${rgba[3]})`):new THREE.Color(colors.grid);
    this.grid.visible=document.documentElement.dataset.showGrid!=='false';
    const gridColors=this.grid.geometry.getAttribute('color');
    for(let i=0;i<gridColors.count;i++)gridColors.setXYZ(i,gridColor.r,gridColor.g,gridColor.b);
    gridColors.needsUpdate=true;
    this.grid.material.transparent=true;this.grid.material.opacity=rgba?.[4]===undefined?1:Number(rgba[4]);
    if(this.ghostMaterials)for(const material of Object.values(this.ghostMaterials))material.color.set(colors.reference);
    this.root.traverse(node=>{
      for(const material of Array.isArray(node.material)?node.material:[node.material]){
        const role=material?.userData?.themeRole;
        if(role&&colors[role])material.color.set(colors[role]);
      }
      const label=node.userData?.themeLabel;
      if(label){this.paintLabel(label.canvas,label.text,label.comparison);node.userData.texture.needsUpdate=true;}
    });
    // requestRender respects retained/paused views and never restarts a hidden loop.
    this.requestRender();
  }

  paintLabel(canvas,text,comparison=false) {
    const context=canvas.getContext('2d');context.clearRect(0,0,canvas.width,canvas.height);
    context.font=`${comparison?'600 32px':'500 34px'} "SerialArm Maple Italic",sans-serif`;
    const width=comparison?canvas.width:Math.min(context.measureText(text).width+36,500);
    context.fillStyle=this.themeColors.label;context.fillRect(0,comparison?4:8,width,comparison?94:64);
    if(comparison){context.fillStyle=this.themeColors.estimated;context.fillRect(0,4,7,94);}
    context.fillStyle=this.themeColors.ink;context.fillText(text,comparison?22:18,comparison?66:52);
    return width;
  }

  makeLabel(text, position=[0,0,0], layers=['labels']) {
    const canvas=document.createElement('canvas'); canvas.width=512; canvas.height=96;
    const width=this.paintLabel(canvas,text);
    const texture=new THREE.CanvasTexture(canvas); texture.colorSpace=THREE.SRGBColorSpace;
    const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,transparent:true,depthTest:false}));
    sprite.position.set(...position); sprite.scale.set(Math.max(width/1450,0.085),0.045,1); sprite.userData.layers=layers.slice(); sprite.userData.texture=texture;
    sprite.userData.themeLabel={canvas,text,comparison:false};
    this.labels.push(sprite); return sprite;
  }

  geometryJob(data, transfer=[]) {
    if(!this.geometryWorker) {
      const worker=new Worker(new URL('./model-geometry-worker.mjs',import.meta.url),{type:'module'});
      this.geometryWorker=worker;
      worker.onmessage=({data:result})=>{
        const job=this.geometryJobs.get(result.id);if(!job)return;
        this.geometryJobs.delete(result.id);
        result.error?job.reject(new Error(result.error)):job.resolve(result);
      };
      worker.onerror=event=>{
        const error=new Error(event.message||'Model geometry preparation failed');
        for(const job of this.geometryJobs.values())job.reject(error);
        this.geometryJobs.clear();worker.terminate();
        if(this.geometryWorker===worker)this.geometryWorker=null;
      };
    }
    return new Promise((resolve,reject)=>{
      const id=++this.geometryJobSerial;this.geometryJobs.set(id,{resolve,reject});
      try{this.geometryWorker.postMessage({...data,id},transfer);}
      catch(error){this.geometryJobs.delete(id);reject(error);}
    });
  }

  async meshResource(file,generation,outline) {
    if(!this.meshGeometryCache.has(file)) {
      const pending=(async()=>{
        const resource=await this.resourceReader(file);
        if(this.disposed || generation!==this.modelGeneration || resource.extension!=='.stl')return {resource};
        const bytes=resource.data;
        const prepared=await this.geometryJob({kind:'stl',resource:bytes,outline},[bytes]);
        if(this.disposed || generation!==this.modelGeneration)return {resource};
        const geometry=new THREE.BufferGeometry();
        for(const [name,attribute] of Object.entries(prepared.geometry.attributes))
          geometry.setAttribute(name,new THREE.BufferAttribute(attribute.array,attribute.itemSize,attribute.normalized));
        if(prepared.geometry.index)geometry.setIndex(new THREE.BufferAttribute(prepared.geometry.index.array,1));
        // Collision-only meshes need no outline. A later visual using the
        // same STL can still prepare its edges through prepareGhostEdges
        if(prepared.edges) {
          const edges=new THREE.BufferGeometry();edges.setAttribute('position',new THREE.BufferAttribute(prepared.edges,3));
          this.ghostEdges.set(geometry,edges);
        }
        let drag;
        if (prepared.drag) {
          drag=new THREE.BufferGeometry();
          drag.setAttribute('position',new THREE.BufferAttribute(prepared.drag.points,3));
          drag.setAttribute('normal',new THREE.BufferAttribute(prepared.drag.normals,3));
        }
        return {resource:{extension:resource.extension},geometry,drag};
      })();
      this.meshGeometryCache.set(file,pending);
    }
    return this.meshGeometryCache.get(file);
  }

  async prepareGhostEdges(object,generation) {
    const geometries=new Set();object.traverse(node=>{if(node.isMesh && node.geometry)geometries.add(node.geometry);});
    for(const geometry of geometries) {
      if(this.ghostEdges.has(geometry))continue;
      // Transfer copies: the measured model retains its full original buffers.
      const position=geometry.getAttribute('position'),index=geometry.index;
      const vertices=new Float32Array(position.count*3);
      for(let i=0;i<position.count;++i){vertices[3*i]=position.getX(i);vertices[3*i+1]=position.getY(i);vertices[3*i+2]=position.getZ(i);}
      const data={attributes:{position:{array:vertices,itemSize:3,normalized:false}},index:index?{array:index.array.slice()}:null};
      const transfer=[data.attributes.position.array.buffer];if(data.index)transfer.push(data.index.array.buffer);
      const prepared=await this.geometryJob({kind:'edges',geometry:data},transfer);
      if(this.disposed || generation!==this.modelGeneration)return;
      const edges=new THREE.BufferGeometry();edges.setAttribute('position',new THREE.BufferAttribute(prepared.edges,3));
      this.ghostEdges.set(geometry,edges);
    }
  }

  ghostLinkGroup(name,original) {
    this.ghostMaterials ||= {
      fill:new THREE.MeshBasicMaterial({color:this.themeColors.reference,transparent:true,opacity:0.16,depthTest:false,depthWrite:false,side:THREE.DoubleSide}),
      line:new THREE.LineDashedMaterial({color:this.themeColors.reference,dashSize:0.012,gapSize:0.016,transparent:true,opacity:0.9,depthTest:false,depthWrite:false})};
    const group=new THREE.Group();group.name=name;group.matrixAutoUpdate=false;
    for(const holder of original.children) {
      if(holder.userData?.layer!=='visual')continue;
      const copy=holder.clone(true),outlines=[];
      copy.traverse(child=>{
        if(!child.isMesh || !child.geometry)return;
        const edges=this.ghostEdges.get(child.geometry);if(!edges)throw new Error('Reference outline geometry is not prepared');
        child.material=this.ghostMaterials.fill;child.renderOrder=24;
        const outline=new THREE.LineSegments(edges,this.ghostMaterials.line);
        outline.computeLineDistances();
        outline.renderOrder=25;outline.raycast=()=>{};outlines.push([child,outline]);
      });
      for(const [mesh,outline] of outlines)mesh.add(outline);
      group.add(copy);
    }
    this.ghostLinkGroups.set(name,group);this.ghostRoot.add(group);return group;
  }

  async prepareGhostPose(generation) {
    this.ghostRoot=new THREE.Group();this.ghostRoot.name='reference-start-ghost';this.ghostRoot.visible=false;
    this.scene.add(this.ghostRoot);
    for(const [name,original] of this.linkGroups)this.ghostLinkGroup(name,original);
    // Hidden geometry has no target pose yet. Compile its unchanged overlay
    // materials ahead of the first user preview, without drawing a fake pose.
    await this.renderer.compileAsync(this.ghostRoot,this.camera,this.scene);
    return !this.disposed && generation===this.modelGeneration;
  }

  disposeGeometryPreparation() {
    this.geometryWorker?.terminate();this.geometryWorker=null;
    for(const job of this.geometryJobs.values())job.reject(new Error('Model geometry preparation was cancelled'));
    this.geometryJobs.clear();this.meshGeometryCache.clear();
    for (const mesh of new Set([...this.dragMeshes.values()].map(item=>item.drag))) mesh.dispose();
    this.dragMeshes.clear();
    for(const edges of this.ghostEdges.values())edges.dispose();this.ghostEdges.clear();
    if(this.ghostMaterials){this.ghostMaterials.fill.dispose();this.ghostMaterials.line.dispose();this.ghostMaterials=null;}
  }

  async setModel(payload) {
    if (this.disposed || !this.running) return false;
    this.disposeRoot();
    const generation = this.modelGeneration;
    this.payload = payload;
    this.hiddenModels = new Set();
    this.hiddenStationLinks = new Set();
    this.jointLinks = new Map((payload.model?.joints || []).map(joint => [joint.name, joint.child]));
    this.modelLoaded = false; this.modelStatus = 'loading'; this.modelErrors = []; this.modelError = null;
    this.emitStatus();
    const frames = new Map((payload.native?.state?.frames || []).map(x => [x.name, x]));
    for (const link of payload.model?.links || []) {
      const group = new THREE.Group(); group.name = link.name; group.userData.kind='link'; group.userData.name=link.name; group.userData.ownerKind='links'; group.userData.ownerName=link.name; group.userData.instance=link.instance; this.objectVisibility.links.set(link.name,true);
      const frame = frames.get(link.name); if (frame) group.matrix.copy(frameMatrix(frame));
      group.matrixAutoUpdate = false; this.root.add(group); this.linkGroups.set(link.name, group);
      for (const item of link.visuals || []) {
        await this.addGeometry(group, item, false, generation);
        if (this.disposed || !this.running || generation !== this.modelGeneration) return false;
      }
      for (const item of link.collisions || []) {
        await this.addGeometry(group, item, true, generation);
        if (this.disposed || !this.running || generation !== this.modelGeneration) return false;
      }
      if (link.inertial?.valid) this.addInertia(group, link.inertial);
      const linkLabel=this.makeLabel(link.display_name || link.name,[0,0,0.045]); linkLabel.userData.ownerKind='links'; linkLabel.userData.ownerName=link.name; group.add(linkLabel);
    }
    // Link Frame 图层只显示 URDF Link 对应的 Frame
    // Core/Pinocchio 的 state.frames 还可能包含 Joint 或内部 Frame，它们不能混入 Link Frame 图层
    for (const link of payload.model?.links || []) {
      const frame = frames.get(link.name);
      if (frame) this.addFrame(frame, payload.native?.config?.base_frame === link.name ? 0.16 : 0.08);
    }
    for (const joint of payload.model?.joints || []) this.addJointAxis(joint, frames);
    this.addEffectiveInertias(payload, frames);
    this.updateCenterOfMass(payload.native);
    this.setLayers(this.layers); this.refreshVisibility();
    this.resetView({immediate: !this.hasFramedModel}); this.hasFramedModel = true;
    if(this.modelErrors.length===0 && !await this.prepareGhostPose(generation))return false;
    if(this.modelErrors.length===0)await this.renderer.compileAsync(this.scene,this.camera);
    if(this.disposed || !this.running || generation!==this.modelGeneration)return false;
    this.modelLoaded = this.modelErrors.length === 0;
    this.modelStatus = this.modelLoaded ? 'ready' : 'failed';
    if (!this.modelLoaded) this.modelError = {category: 'model', code: 'MODEL_RESOURCE_LOAD_FAILED',
      message: this.modelErrors.map(error => `${error.link} / ${error.name || error.layer}: ${error.message}`).join('\n')};
    this.modelStatusPending = true; this.requestRender(); this.emitStatus();
    return this.modelLoaded;
  }

  async addGeometry(group, item, collision, generation = this.modelGeneration) {
    const current = () => !this.disposed && this.running && generation === this.modelGeneration;
    if (!current()) return;
    let object;
    try {
      if (item.error) throw new Error(item.error.message || String(item.error));
      if (!item.geometry) throw new Error('Missing URDF geometry');
      const holder = new THREE.Group(); holder.userData.layer = collision ? 'collision' : 'visual'; holder.matrix.copy(originMatrix(item.origin)); holder.matrixAutoUpdate=false;
      const g = item.geometry;
      if (g.type === 'box') object = new THREE.Mesh(new THREE.BoxGeometry(...g.size), material(item.rgba, collision));
      else if (g.type === 'cylinder') object = new THREE.Mesh(new THREE.CylinderGeometry(g.radius, g.radius, g.length, 32), material(item.rgba, collision));
      else if (g.type === 'sphere') object = new THREE.Mesh(new THREE.SphereGeometry(g.radius, 32, 18), material(item.rgba, collision));
      else if (g.type === 'mesh') {
        const loaded=await this.meshResource(g.path,generation,!collision),resource=loaded.resource;
        if (!current()) return;
        if (resource.extension === '.stl') {
          object = new THREE.Mesh(loaded.geometry, material(item.rgba, collision));
          if (!collision && loaded.drag) this.dragMeshes.set(object,{original:loaded.geometry,drag:loaded.drag});
        } else if (resource.extension === '.glb') {
          const data = resource.data;
          const gltf = await new Promise((resolve,reject)=>new GLTFLoader().parse(data, '', resolve, reject)); object = gltf.scene;
          if (!current()) { disposeObject(object); return; }
          // The URDF material owns the display appearance; release the imported
          // materials/textures before replacing them instead of retaining them
          disposeObject(object, {geometry: false});
          object.traverse(node => { if (node.isMesh) node.material = material(item.rgba, collision); });
        } else throw new Error(`Unsupported model resource type: ${resource.extension}`);
        object.scale.set(...(g.scale || [1,1,1]));
      } else throw new Error(`Unsupported URDF geometry: ${g.type}`);
      if (!current()) { disposeObject(object); return; }
      let renderable = false;
      object.traverse(node => { if (node.isMesh && node.geometry?.getAttribute('position')?.count >= 3) renderable = true; });
      if (!renderable) throw new Error('Model resource contains no renderable geometry');
      if(!collision)await this.prepareGhostEdges(object,generation);
      if(!current()){disposeObject(object);return;}
      const layer=collision?'collision':'visual'; holder.userData.ownerKind='links'; holder.userData.ownerName=group.name; object.traverse(node=>{if(node.isMesh){node.userData.layer=layer;node.userData.ownerKind='links';node.userData.ownerName=group.name;}}); object.userData.layer=layer; holder.add(object); group.add(holder);
    } catch (error) {
      disposeObject(object);
      if (current()) this.modelErrors.push({link: group.name, name: item.name || '', layer: collision ? 'collision' : 'visual',
        resource: item.geometry?.path || item.geometry?.source || '', message: error?.message || String(error)});
    }
  }

  addFrame(frame, size) {
    // Pinocchio 可能为同名 URDF 对象暴露多个内部 Frame
    // Link Frame 图层对每个 URDF Link 只允许存在一个 helper，避免出现无法单独关闭的重叠副本
    if (this.frameHelpers.has(frame.name)) return;
    const length=Math.max(size,0.13);
    const holder=new THREE.Group(); holder.userData.layer='linkFrames'; holder.userData.ownerKind='linkFrames'; holder.userData.ownerName=frame.name;
    holder.matrix.copy(frameMatrix(frame)); holder.matrixAutoUpdate=false;
    this.objectVisibility.linkFrames.set(frame.name,true);
    const addArrow=(direction,color)=>{
      const arrow=new THREE.ArrowHelper(direction,new THREE.Vector3(),length,color,Math.min(length*0.28,0.04),Math.min(length*0.13,0.018));
      arrow.userData.layer='linkFrames';
      arrow.traverse(node=>{if(node.material){node.material.depthTest=false;node.material.depthWrite=false;}node.renderOrder=40;});
      holder.add(arrow);
    };
    addArrow(new THREE.Vector3(1,0,0),0xef4444);
    addArrow(new THREE.Vector3(0,1,0),0x22c55e);
    addArrow(new THREE.Vector3(0,0,1),0x3b82f6);
    const outer=new THREE.Mesh(new THREE.SphereGeometry(Math.max(length*0.085,0.011),18,12),new THREE.MeshBasicMaterial({color:0x111827,depthTest:false,depthWrite:false})); outer.userData.layer='linkFrames'; outer.renderOrder=41; holder.add(outer);
    const origin=new THREE.Mesh(new THREE.SphereGeometry(Math.max(length*0.052,0.007),18,12),new THREE.MeshBasicMaterial({color:0xffffff,depthTest:false,depthWrite:false})); origin.userData.layer='linkFrames'; origin.renderOrder=42; holder.add(origin);
    this.root.add(holder); this.frameHelpers.set(frame.name,holder);
  }

  addJointAxis(joint, frames) {
    this.objectVisibility.joints.set(joint.name,true);
    const transform=this.jointTransform(joint,frames); if(!transform)return;
    const movable=['revolute','continuous','prismatic'].includes(joint.type);
    const position=new THREE.Vector3().setFromMatrixPosition(transform);
    let arrow=null;
    if(movable){
      const axis=new THREE.Vector3(...(joint.axis||[1,0,0])).normalize().transformDirection(transform);
      arrow=new THREE.ArrowHelper(axis,position,joint.controlled?0.16:0.11,joint.controlled?0xff9f1a:0xb1755e,0.045,0.025);
      arrow.userData.layer='jointAxes'; arrow.userData.ownerKind='joints'; arrow.userData.ownerName=joint.name; this.root.add(arrow);
    }
    const color=joint.controlled?0xff9f1a:(movable?0xb1755e:0xd3a48b);
    const origin=new THREE.Mesh(new THREE.SphereGeometry(movable?0.008:0.006,14,10),new THREE.MeshBasicMaterial({color,depthTest:false})); origin.position.copy(position); origin.userData.layer='jointAxes'; origin.userData.ownerKind='joints'; origin.userData.ownerName=joint.name; this.root.add(origin);
    const label=this.makeLabel(joint.name,[0,0,0]); label.userData.ownerKind='joints'; label.userData.ownerName=joint.name; label.position.copy(position).add(new THREE.Vector3(0.025,0.025,0.025)); this.root.add(label); this.jointAxes.push({joint,arrow,origin,label});
  }

  jointTransform(joint, frames) {
    // In URDF the child link frame coincides with its joint frame after motion
    // A static parent * joint origin transform loses revolute and prismatic motion
    const child = frames.get(joint.child);
    if (child) return frameMatrix(child);
    const jointFrame = frames.get(joint.name);
    if (jointFrame) return frameMatrix(jointFrame);
    // Without live frame data, never misplace an inertial body on a moving joint
    if (['revolute', 'continuous', 'prismatic', 'planar', 'floating'].includes(joint.type)) return null;
    const parent = frames.get(joint.parent);
    if (!parent && joint.parent) return null;
    return (parent ? frameMatrix(parent) : new THREE.Matrix4()).multiply(originMatrix(joint.origin));
  }

  addInertia(group, inertial) {
    const xyz=inertial.origin?.xyz||[0,0,0];
    const lineGeometry=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3(...xyz)]);
    const line=new THREE.Line(lineGeometry,new THREE.LineBasicMaterial({color:0xff4f87,transparent:true,opacity:0.95,depthTest:false})); line.userData.layer='com'; line.userData.inertiaKind='raw'; group.add(line);
    const local=new THREE.Group(); local.userData.inertiaKind='raw'; local.matrix.copy(originMatrix(inertial.origin)); local.matrixAutoUpdate=false;
    const point=new THREE.Mesh(new THREE.SphereGeometry(0.009,20,14),new THREE.MeshBasicMaterial({color:0xff4f87,depthTest:false})); point.userData.layer='com'; local.add(point);
    const halo=new THREE.Mesh(new THREE.RingGeometry(0.012,0.015,24),new THREE.MeshBasicMaterial({color:0xff4f87,side:THREE.DoubleSide,transparent:true,opacity:0.9,depthTest:false})); halo.userData.layer='com'; local.add(halo);
    const shape=inertiaShape(inertial);
    if(shape){
      const ellipsoid=new THREE.Mesh(new THREE.SphereGeometry(1,24,16),new THREE.MeshBasicMaterial({color:0xff4f87,wireframe:true,transparent:true,opacity:0.52,depthTest:false}));
      ellipsoid.scale.set(...shape.radii); ellipsoid.applyMatrix4(shape.rotation); ellipsoid.userData.layer='inertia'; local.add(ellipsoid);
    }
    group.add(local);
  }

  addEffectiveInertias(payload,frames){
    const joints=new Map((payload.model?.joints||[]).map(j=>[j.name,j]));
    for(const item of payload.native?.info?.effective_inertias||[]){
      const joint=joints.get(item.joint_name); if(!joint)continue; const transform=this.jointTransform(joint,frames); if(!transform)continue;
      const holder=new THREE.Group(); holder.userData.inertiaKind='effective'; holder.userData.ownerKind='links'; holder.userData.ownerName=joint.child; holder.matrix.copy(transform); holder.matrixAutoUpdate=false;
      const local=new THREE.Group(); local.position.set(...(item.center_of_mass||[0,0,0]));
      const point=new THREE.Mesh(new THREE.SphereGeometry(0.013,16,12),new THREE.MeshBasicMaterial({color:0xffb02e,depthTest:false})); point.userData.layer='com'; local.add(point);
      const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3(...(item.center_of_mass||[0,0,0]))]),new THREE.LineBasicMaterial({color:0xffb02e,transparent:true,opacity:0.9,depthTest:false})); line.userData.layer='com'; holder.add(line);
      const shape=inertiaShape({valid:true,mass:item.mass,inertia:item.inertia});
      if(shape){const ellipsoid=new THREE.Mesh(new THREE.SphereGeometry(1,20,14),new THREE.MeshBasicMaterial({color:0xffa928,wireframe:true,transparent:true,opacity:0.5,depthTest:false}));ellipsoid.scale.set(...shape.radii);ellipsoid.applyMatrix4(shape.rotation);ellipsoid.userData.layer='inertia';local.add(ellipsoid);}
      holder.add(local); this.root.add(holder); this.effectiveGroups.push({joint,holder});
    }
  }

  updateCenterOfMass(native){
    const local=native?.state?.center_of_mass,previous=this.totalComVisual;
    const com = Array.isArray(local) && this.payload?.activeMount
      ? new THREE.Vector3(...local).applyMatrix4(originMatrix(this.payload.activeMount)).toArray() : local;
    if(!Array.isArray(com)||com.length!==3){
      if(!previous)return false;
      while(this.comGroup.children.length){const child=this.comGroup.children[0];this.comGroup.remove(child);disposeObject(child);const index=this.labels.indexOf(child);if(index>=0)this.labels.splice(index,1);}
      this.totalComVisual=null;this.requestRender();return true;
    }
    if(previous&&previous.coordinates.every((value,index)=>value===com[index]))return false;
    if(!previous){
      const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3(...com)]),new THREE.LineBasicMaterial({color:0x22d3a6,transparent:true,opacity:0.95,depthTest:false}));line.userData.layer='com';this.comGroup.add(line);
      const point=new THREE.Mesh(new THREE.SphereGeometry(0.014,16,12),new THREE.MeshBasicMaterial({color:0x22d3a6,depthTest:false}));point.position.set(...com);point.userData.layer='com';this.comGroup.add(point);
      const label=this.makeLabel('Total COM',[com[0]+0.025,com[1]+0.025,com[2]+0.025],['com','labels']);this.comGroup.add(label);
      this.totalComVisual={line,point,label,coordinates:com.slice()};this.refreshVisibility();
    }else{
      previous.line.geometry.getAttribute('position').setXYZ(1,...com);previous.line.geometry.getAttribute('position').needsUpdate=true;
      previous.line.geometry.computeBoundingSphere();previous.point.position.set(...com);
      previous.label.position.set(com[0]+0.025,com[1]+0.025,com[2]+0.025);
      previous.coordinates=com.slice();this.requestRender();
    }
    return true;
  }

  // Geometry is created once per reviewed plan. The cursor shares the exact
  // tool frame used by the ghost, including the optional tool and station mount.
  setTeachTrace(trace) {
    if (this.teachTrace?.data === trace) return;
    if (this.teachTrace) {
      const {group} = this.teachTrace;
      group.removeFromParent();
      disposeObject(group);
      this.teachTrace = null;
      this.requestRender();
    }
    if (!trace || this.disposed || !this.modelLoaded || !trace.points.length) return;
    const group = new THREE.Group();
    group.name = 'teach-tcp-path';
    if (this.payload?.activeMount) group.applyMatrix4(originMatrix(this.payload.activeMount));
    const color = this.themeColors.reference;
    const positions = [];
    for (const [,x,y,z] of trace.points) {
      const i = positions.length;
      if (!i || x!==positions[i-3] || y!==positions[i-2] || z!==positions[i-1]) positions.push(x,y,z);
    }
    if (positions.length >= 6) {
      const geometry = new LineGeometry().setPositions(positions);
      const pen = new LineMaterial({color,linewidth:2,dashed:true,transparent:true,depthTest:false,depthWrite:false});
      const path = new Line2(geometry,pen);
      path.computeLineDistances();
      geometry.computeBoundingSphere();
      const unit = THREE.MathUtils.clamp(geometry.boundingSphere.radius/105,.00015,.01);
      pen.dashSize=6*unit; pen.gapSize=4*unit;
      path.renderOrder=30;
      group.add(path);
    }
    const bead = new THREE.SphereGeometry(.0045,12,10);
    const fill = new THREE.MeshBasicMaterial({color,transparent:true,depthTest:false,depthWrite:false});
    const cursor = new THREE.Mesh(bead,fill);
    cursor.name='teach-tcp-cursor'; cursor.renderOrder=33; cursor.visible=false;
    group.add(cursor);
    const markers = new Map();
    let index=0;
    for (const visit of trace.visits || []) {
      // The trace serializes fewer digits than the plan. Both lists run in
      // playback order, including reverse passes and repeated visits.
      const time=visit.time_s, epsilon=1e-11*Math.max(1,time);
      while (index<trace.points.length && trace.points[index][0]<time-epsilon) ++index;
      if (index===trace.points.length || Math.abs(trace.points[index][0]-time)>epsilon) continue;
      const xyz=trace.points[index].slice(1);
      const key=xyz.map(n=>Math.round(n*1e5)).join(',');
      if (!markers.has(key)) markers.set(key,{xyz,labels:[]});
      const i=visit.source_index;
      markers.get(key).labels.push(i<26?String.fromCharCode(65+i):String(i+1));
    }
    for (const {xyz,labels} of markers.values()) {
      const mark = new THREE.Mesh(bead,fill);
      mark.scale.setScalar(.63); mark.position.set(...xyz); mark.renderOrder=31;
      group.add(mark);
      // Bound texture allocation for large imported sequences.
      if (markers.size>64) continue;
      const canvas=document.createElement('canvas');
      const label=labels.length>4 ? labels.slice(0,3).join('·')+'…' : labels.join('·');
      canvas.width=24+label.length*23; canvas.height=54;
      const ctx=canvas.getContext('2d');
      ctx.fillStyle=color; ctx.beginPath(); ctx.roundRect(0,0,canvas.width,54,15); ctx.fill();
      ctx.font='bold 32px sans-serif'; ctx.textAlign='center'; ctx.textBaseline='middle';
      ctx.fillStyle=this.themeColors.canvas; ctx.fillText(label,canvas.width/2,28);
      const map=new THREE.CanvasTexture(canvas);
      map.colorSpace=THREE.SRGBColorSpace;
      const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map,depthTest:false,depthWrite:false,sizeAttenuation:false}));
      sprite.position.set(...xyz); sprite.center.set(.5,-.28);
      sprite.scale.set(.029*canvas.width/54,.029,1); sprite.renderOrder=32;
      group.add(sprite);
    }
    this.teachTrace={data:trace,group,cursor};
    this.scene.add(group);
    this.updateTeachCursor(this.ghostToolFrames);
    this.requestRender();
  }

  updateTeachCursor(frames) {
    if (!this.teachTrace) return;
    const {cursor,data}=this.teachTrace;
    const tool=frames?.get(data.tool_frame);
    cursor.visible=!!tool;
    if (tool) cursor.position.fromArray(data.offset_m).applyMatrix4(frameMatrix(tool));
  }

  // Keep recent measured segments separate from the immutable planned curve.
  // No segment is inferred through a gap in the feedback stream.
  appendMeasuredTcp(frames, time) {
    const trace=this.teachTrace;
    if (!trace?.data.session || !Number.isFinite(time)) return;
    const tool=frames?.find(frame=>frame.name===trace.data.tool_frame);
    if (!tool?.position?.every(Number.isFinite) || tool.position.length!==3) {
      trace.last=null; return;
    }
    if (trace.last && time<=trace.last.time) return;
    const p=new THREE.Vector3().fromArray(trace.data.offset_m).applyMatrix4(frameMatrix(tool));
    const last=trace.last;
    trace.last={time,p};
    if (!last || time-last.time>.5 || last.p.distanceToSquared(p)<1e-14) return;
    if (!trace.measured) {
      const geometry=new THREE.BufferGeometry();
      geometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(8192*6),3).setUsage(THREE.DynamicDrawUsage));
      const pen=new THREE.LineBasicMaterial({color:this.themeColors.estimated,transparent:true,depthTest:false,depthWrite:false});
      const line=new THREE.LineSegments(geometry,pen);
      line.frustumCulled=false; line.renderOrder=29;
      trace.group.add(line);
      trace.measured=geometry; trace.written=0;
    }
    const coords=trace.measured.attributes.position;
    const start=trace.written%coords.count;
    last.p.toArray(coords.array,start*3);
    p.toArray(coords.array,start*3+3);
    coords.addUpdateRange(start*3,6); coords.needsUpdate=true;
    trace.written+=2;
    trace.measured.setDrawRange(0,Math.min(trace.written,coords.count));
    this.requestRender();
  }

  // Independent reference pose overlay; never changes the measured robot pose
  clearGhostPose() {
    this.ghostToolFrames=null; this.updateTeachCursor(null);
    this.ghostLinkGroups.clear();
    if(!this.ghostRoot)return;
    this.scene.remove(this.ghostRoot);
    // Immutable buffers and both overlay materials belong to the loaded model,
    // so clearing a target never rebuilds outlines or destroys shared resources.
    disposeObject(this.ghostRoot, {geometry:false, textures:false, materials:false});
    this.ghostRoot=null;
    this.requestRender();
  }

  // Visual prediction for a standalone serial chain only. Reuse the probe's
  // reference transforms (including fixed tools and locked passive joints).
  // Never report this approximation as a checked target or measured feedback.
  createTargetProjector({model, native}) {
    const {joint_names:names, tool_frame:tool} = native.config;
    const {positions, frames} = native.state;
    const reference = new Map(frames.map(frame => [frame.name, frameMatrix(frame)]));
    const children = new Map(), driven = new Map(names.map((name, i) => [name, i]));
    for (const joint of model.joints) {
      if (joint.mimic && driven.has(joint.mimic.joint)) return null;
      if (!children.has(joint.parent)) children.set(joint.parent, []);
      children.get(joint.parent).push(joint);
    }
    const base = model.joints.find(j => j.name === names[0])?.parent;
    if (!reference.has(base) || !reference.has(tool)) return null;
    const chain = [], pending = [base];
    while (pending.length) {
      const parent = pending.pop();
      for (const joint of children.get(parent) || []) {
        const {child, type} = joint, index = driven.get(joint.name);
        if (!reference.has(child)) return null;
        const local = reference.get(parent).clone().invert().multiply(reference.get(child));
        let axis;
        if (index !== undefined) {
          if (!['revolute','continuous','prismatic'].includes(type) ||
              !joint.axis?.every(Number.isFinite) || joint.axis.length !== 3) return null;
          axis = new THREE.Vector3(...joint.axis).normalize();
          if (!axis.lengthSq()) return null;
        }
        chain.push({parent, child, index, local, axis, type});
        pending.push(child);
      }
    }
    const ancestry = new Set([tool]);
    for (const {parent, child} of [...chain].reverse()) if (ancestry.has(child)) ancestry.add(parent);
    if (chain.filter(j => j.axis && ancestry.has(j.child)).length !== names.length) return null;
    return q => {
      const world = new Map([[base, reference.get(base)]]), output = [], axes = [];
      for (const {parent, child, index, local, axis, type} of chain) {
        const matrix = world.get(parent).clone().multiply(local);
        if (axis) {
          const delta = q[index] - positions[index], linear = type === 'prismatic';
          const direction = axis.clone().transformDirection(matrix);
          axes[index] = {linear, direction, origin:new THREE.Vector3().setFromMatrixPosition(matrix)};
          if (linear) matrix.setPosition(axes[index].origin.clone().addScaledVector(direction, delta));
          else matrix.multiply(new THREE.Matrix4().makeRotationAxis(axis, delta));
        }
        world.set(child, matrix);
        output.push({name:child, position:new THREE.Vector3().setFromMatrixPosition(matrix).toArray(),
          quaternion:new THREE.Quaternion().setFromRotationMatrix(matrix).toArray()});
      }
      const tcp = new THREE.Vector3().setFromMatrixPosition(world.get(tool));
      const columns = axes.map(({linear, direction, origin}) => linear
        ? [...direction.toArray(), 0, 0, 0]
        : [...direction.clone().cross(tcp.clone().sub(origin)).toArray(), ...direction.toArray()]);
      const jacobian = Array.from({length:6}, (_, i) => columns.map(column => column[i]));
      return {state:{frames:output, positions:q.slice(), tool_jacobian:jacobian}};
    };
  }

  setGhostPose(native, mount = null) {
    if (this.disposed || !this.running) return;
    const frames=new Map((native?.state?.frames||[]).map(x=>[x.name,x]));
    if(!this.modelLoaded && frames.size)throw new Error('Reference preview model is still loading');
    if(!this.ghostRoot && !frames.size)return;
    if(!this.ghostRoot){
      this.ghostRoot=new THREE.Group();this.ghostRoot.name='reference-start-ghost';
      this.scene.add(this.ghostRoot);
    }
    let visible=0;
    const placement = mount ? originMatrix(mount) : null;
    for(const [name,original] of this.linkGroups){
      const frame=frames.get(name);
      let group=this.ghostLinkGroups.get(name);
      if(!group && frame)group=this.ghostLinkGroup(name,original);
      if(!group)continue;
      group.visible=!!frame;
      if(frame){group.matrix.copy(frameMatrix(frame));if(placement)group.matrix.premultiply(placement);visible++;}
    }
    this.ghostRoot.visible=visible>0;
    this.ghostToolFrames=frames; this.updateTeachCursor(frames);
    this.refreshVisibility();
  }

  updatePose(native) {
    if (this.disposed || !this.running) return;
    const input=native?.state?.frames||[];
    const unchanged=this.poseFrames?.size===input.length&&input.every(frame=>{
      const previous=this.poseFrames.get(frame.name),position=frame.position||[0,0,0],quaternion=frame.quaternion||[0,0,0,1];
      return previous&&previous.position.every((value,index)=>value===position[index])&&previous.quaternion.every((value,index)=>value===quaternion[index]);
    });
    if(unchanged)return this.updateCenterOfMass(native);
    const frames=new Map(input.map(frame=>[frame.name,frame]));
    this.poseFrames=new Map(input.map(frame=>[frame.name,{position:(frame.position||[0,0,0]).slice(),quaternion:(frame.quaternion||[0,0,0,1]).slice()}]));
    for(const [name,group] of this.linkGroups){const frame=frames.get(name);if(frame)group.matrix.copy(frameMatrix(frame));}
    for(const [name,helper] of this.frameHelpers){const frame=frames.get(name);if(frame)helper.matrix.copy(frameMatrix(frame));}
    for(const entry of this.jointAxes){const transform=this.jointTransform(entry.joint,frames);if(!transform)continue;const position=new THREE.Vector3().setFromMatrixPosition(transform);if(entry.arrow){entry.arrow.position.copy(position);entry.arrow.setDirection(new THREE.Vector3(...(entry.joint.axis||[1,0,0])).normalize().transformDirection(transform));}entry.origin.position.copy(position);entry.label.position.copy(position).add(new THREE.Vector3(0.02,0.02,0.02));}
    for(const entry of this.effectiveGroups){const transform=this.jointTransform(entry.joint,frames);if(transform)entry.holder.matrix.copy(transform);}
    this.updateCenterOfMass(native);this.requestRender();return true;
  }

  // Picking and indicators share the same calibrated model and camera as the viewport
  pickVisibleLink(clientX, clientY) {
    const rect=this.canvas.getBoundingClientRect();
    if(!rect.width||!rect.height)return '';
    const ray=new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(2*(clientX-rect.left)/rect.width-1,1-2*(clientY-rect.top)/rect.height),this.camera);
    const meshes=[], owners=new Map();
    for(const [name,group] of this.linkGroups)group.traverseVisible(node=>{
      if(node.isMesh&&['visual','collision'].includes(node.userData.layer)){meshes.push(node);owners.set(node,name);}
    });
    return owners.get(ray.intersectObjects(meshes,false)[0]?.object)||'';
  }

  bindTcpGimbal(options) {
    return bindTcpGimbal(this,options);
  }

  projectReference(position) {
    const point=new THREE.Vector3(...position).project(this.camera);
    if(!(Math.max(Math.abs(point.x),Math.abs(point.y),Math.abs(point.z))<=1))return null;
    return [(1+point.x)*50,(1-point.y)*50];
  }

  // Independent from the trajectory and control target ghost, sharing only immutable buffers
  pinReference(frames) {
    if(this.referenceRoot){
      this.scene.remove(this.referenceRoot);
      this.referenceMaterial.dispose();
      this.referenceRoot=null;
    }
    if(frames){
      this.referenceRoot=new THREE.Group();
      this.referenceMaterial=new THREE.MeshBasicMaterial({color:0x2c9c7e,transparent:true,opacity:.28,depthWrite:false});
      for(const {name,position,quaternion} of frames){
        const original=this.linkGroups.get(name);
        if(!original)continue;
        const group=new THREE.Group();
        group.matrixAutoUpdate=false;
        group.matrix.copy(frameMatrix({position,quaternion}));
        this.referenceRoot.add(group);
        original.updateWorldMatrix(true,true);
        const inverse=original.matrixWorld.clone().invert();
        original.traverse(node=>{
          if(!node.isMesh || node.userData.layer!=='visual')return;
          const mesh=new THREE.Mesh(node.geometry,this.referenceMaterial);
          mesh.matrixAutoUpdate=false;
          mesh.matrix.multiplyMatrices(inverse,node.matrixWorld);
          group.add(mesh);
        });
      }
      this.scene.add(this.referenceRoot);
    }
    this.requestRender();
  }

  setInterferenceLinks(current, target) {
    const next = new Map(target.map(name => [name, 0xd78332]));
    for (const name of current) next.set(name, 0xdb374d);
    const previous = this.interferenceLinks || new Map();
    for (const name of new Set([...previous.keys(), ...next.keys()])) {
      const color = next.get(name);
      if (previous.get(name) === color) continue;
      this.linkGroups.get(name)?.traverse(node => {
        if (!node.isMesh || !['visual', 'collision'].includes(node.userData.layer)) return;
        const materials = Array.isArray(node.material) ? node.material : [node.material];
        for (const material of materials) material.emissive?.setHex(color || 0);
      });
    }
    this.interferenceLinks = next;
    this.requestRender();
  }

  clearGravityComparison() {
    for (const group of this.comparisonGroups) {
      group.parent?.remove(group);
      disposeObject(group);
    }
    this.comparisonGroups=[];
    this.requestRender();
  }

  makeComparisonLabel(text, position) {
    const canvas=document.createElement('canvas');
    const ctx=canvas.getContext('2d');ctx.font='600 32px sans-serif';
    const width=Math.min(620,Math.ceil(ctx.measureText(text).width+44));
    canvas.width=width;canvas.height=104;
    this.paintLabel(canvas,text,true);
    const texture=new THREE.CanvasTexture(canvas);texture.colorSpace=THREE.SRGBColorSpace;
    const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,transparent:true,depthTest:false,depthWrite:false}));
    sprite.position.set(...position);sprite.scale.set(Math.max(width/1700,0.11),0.035,1);
    sprite.renderOrder=75;sprite.userData.layer='candidate';sprite.userData.texture=texture;
    sprite.userData.themeLabel={canvas,text,comparison:true};
    return sprite;
  }

  setGravityComparison(result, options = {}) {
    if (this.disposed || !this.running) return;
    this.clearGravityComparison();
    if (!this.payload || !result?.first_moments?.length) return;
    const scale=options.displayScale??1;
    const markers=gravityComMarkers(this.payload.model?.links,result.first_moments,scale,options.showUnchanged===true,options.sourceInertials??null,options.candidateMasses??null);
    let index=0;
    for(const item of markers){
      const holder=this.linkGroups.get(item.linkName);
      if(!holder)continue;
      const group=new THREE.Group();group.userData.layer='candidate';group.userData.ownerKind='links';group.userData.ownerName=item.linkName;
      const pink=0xff4f87,estimated=this.themeColors.estimated;
      const original=new THREE.Vector3(...item.originalCom),candidate=new THREE.Vector3(...item.displayCom);
      const originalPoint=new THREE.Mesh(new THREE.SphereGeometry(0.009,18,14),new THREE.MeshBasicMaterial({color:pink,depthTest:false,depthWrite:false}));
      originalPoint.position.copy(original);originalPoint.renderOrder=66;group.add(originalPoint);
      const originalHalo=new THREE.Mesh(new THREE.SphereGeometry(0.015,16,12),new THREE.MeshBasicMaterial({color:pink,transparent:true,opacity:0.24,depthTest:false,depthWrite:false}));
      originalHalo.position.copy(original);originalHalo.renderOrder=65;group.add(originalHalo);
      const candidatePoint=new THREE.Mesh(new THREE.SphereGeometry(0.009,18,14),new THREE.MeshBasicMaterial({color:estimated,depthTest:false,depthWrite:false}));
      candidatePoint.material.userData.themeRole='estimated';
      candidatePoint.position.copy(candidate);candidatePoint.renderOrder=69;group.add(candidatePoint);
      // Line and visible markers use the same visualization scale; the label always reports the true displacement
      const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints([original,candidate]),new THREE.LineBasicMaterial({color:estimated,transparent:true,opacity:0.9,depthTest:false,depthWrite:false}));
      line.material.userData.themeRole='estimated';
      line.renderOrder=67;group.add(line);
      const labelOffset=new THREE.Vector3(0.063,(index%2?-.052:.052),0.025);
      const anchor=candidate.clone().add(labelOffset);
      const leaderEnd=anchor.clone().add(new THREE.Vector3(-0.04,0,0));
      const leader=new THREE.Line(new THREE.BufferGeometry().setFromPoints([candidate,leaderEnd]),new THREE.LineBasicMaterial({color:estimated,transparent:true,opacity:0.6,depthTest:false,depthWrite:false}));
      leader.material.userData.themeRole='estimated';
      leader.renderOrder=68;group.add(leader);
      const label=this.makeComparisonLabel(`${item.linkName}  Δ${item.offsetMm.toFixed(2)} mm`,anchor.toArray());
      group.add(label);
      holder.add(group);this.comparisonGroups.push(group);index++;
    }
    this.refreshVisibility();
  }

  setLayers(layers) {
    this.layers = {...this.layers, ...layers};
    this.refreshVisibility();
  }

  setInertiaSource(source) {
    if (!['urdf', 'core'].includes(source)) return;
    this.inertiaSource = source;
    this.refreshVisibility();
  }

  setObjectVisible(kind,name,visible) {
    if(kind==='linkFrames') { this.setLinkFrameVisible(name,visible); return; }
    if(!this.objectVisibility[kind])return;
    this.objectVisibility[kind].set(name,visible!==false);
    this.refreshVisibility();
  }

  setLinkFrameVisible(name,visible) {
    const next=visible!==false;
    this.objectVisibility.linkFrames.set(name,next);
    const helper=this.frameHelpers.get(name);
    if(helper)helper.visible=!!this.layers.linkFrames&&next&&this.modelObjectShown('links',name);
    this.requestRender();
  }

  setStationVisibility(models, links) {
    this.hiddenModels = new Set(models);
    this.hiddenStationLinks = new Set(links);
    this.refreshVisibility();
  }

  modelObjectShown(kind, name) {
    const link = kind === 'joints' ? this.jointLinks?.get(name) : name;
    const model = this.linkGroups.get(link)?.userData.instance;
    return !this.hiddenModels?.has(model) && !this.hiddenStationLinks?.has(link);
  }

  refreshVisibility() {
    if (this.disposed || !this.root) return;
    const updateNode = node => {
      const requiredLayers=Array.isArray(node.userData?.layers) ? node.userData.layers : (node.userData?.layer ? [node.userData.layer] : []);
      let visible=requiredLayers.every(layer => !(layer in this.layers) || !!this.layers[layer]);
      const inertiaKind=node.userData?.inertiaKind;
      if(inertiaKind==='raw') visible=visible && this.inertiaSource==='urdf';
      if(inertiaKind==='effective') visible=visible && this.inertiaSource==='core';
      const kind=node.userData?.ownerKind,name=node.userData?.ownerName;
      if(kind&&name&&this.objectVisibility[kind])visible=visible&&this.objectVisibility[kind].get(name)!==false&&this.modelObjectShown(kind,name);
      node.visible=visible;
    };
    this.root.traverse(updateNode);
    // Cached visual holders follow layer/object visibility without changing
    // the frame-presence visibility of their containing ghost Link groups
    this.ghostRoot?.traverse(node => {if(node.userData?.layer)updateNode(node);});
    this.comGroup.visible = !this.hiddenModels?.has(this.payload?.activeModel);
    for(const [name,helper] of this.frameHelpers)helper.visible=!!this.layers.linkFrames&&this.objectVisibility.linkFrames.get(name)!==false&&this.modelObjectShown('links',name);
    this.requestRender();
  }

  select(name) {
    if (this.disposed) return;
    this.selection=name||'';
    const selectedJoint=(this.payload?.model?.joints||[]).find(j=>j.name===name);
    const selectedLinks=new Set(selectedJoint?[selectedJoint.parent,selectedJoint.child]:[name]);
    for(const [linkName,group] of this.linkGroups){
      const selected=selectedLinks.has(linkName);
      const dim = name && (!this.payload?.activeModel || group.userData.instance === this.payload.activeModel);
      group.traverse(node=>{
        if(!node.isMesh||!node.material||!['visual','collision'].includes(node.userData?.layer))return;
        const materials=Array.isArray(node.material)?node.material:[node.material];
        for(const m of materials){
          if(m.userData.baseOpacity===undefined)m.userData.baseOpacity=m.opacity;
          if(m.userData.baseTransparent===undefined)m.userData.baseTransparent=m.transparent;
          if('emissive' in m&&m.userData.baseEmissive===undefined)m.userData.baseEmissive=m.emissive.getHex();
          if(dim&&this.referenceDisplay){m.transparent=m.userData.baseTransparent;m.opacity=m.userData.baseOpacity;}else if(dim){m.transparent=true;m.opacity=selected?m.userData.baseOpacity:Math.min(m.userData.baseOpacity,0.22);}else{m.transparent=m.userData.baseTransparent;m.opacity=m.userData.baseOpacity;}
          if('emissive' in m)m.emissive.setHex(selected?(this.referenceDisplay?0x70213b:0x5a3200):m.userData.baseEmissive||0);
          m.needsUpdate=true;
        }
      });
    }
    for(const entry of this.jointAxes){const selected=entry.joint.name===name;if(entry.arrow){entry.arrow.setColor(new THREE.Color(selected?0xffd166:(entry.joint.controlled?0xff9f1a:0xb1755e)));entry.arrow.setLength(selected?0.21:(entry.joint.controlled?0.16:0.11),selected?0.055:0.045,selected?0.032:0.025);}entry.origin.scale.setScalar(selected?1.6:1);}
    this.refreshVisibility();
  }

  installCameraTools() {
    const en = this.language === 'en';
    const buttons = [
      ['fit', en ? 'Fit' : '适应', en ? 'Fit model to view' : '自动适应模型'],
      ['front', en ? 'Front' : '前', en ? 'View along +Y' : '前视　沿 +Y 方向'],
      ['back', en ? 'Back' : '后', en ? 'View along -Y' : '后视　沿 -Y 方向'],
      ['left', en ? 'Left' : '左', en ? 'View along +X' : '左视　沿 +X 方向'],
      ['right', en ? 'Right' : '右', en ? 'View along -X' : '右视　沿 -X 方向'],
      ['top', en ? 'Top' : '顶', en ? 'View along -Z' : '顶视　沿 -Z 方向'],
      ['bottom', en ? 'Bottom' : '底', en ? 'View along +Z' : '底视　沿 +Z 方向'],
    ];
    this.cameraTools = document.createElement('div');
    this.cameraTools.className = 'model-camera-tools';
    this.cameraTools.setAttribute('role', 'group');
    this.cameraTools.setAttribute('aria-label', en ? 'Camera views' : '相机视角');
    for (const [view, label, title] of buttons) {
      const button = document.createElement('button');
      button.type = 'button';
      button.dataset.cameraView = view;
      button.textContent = label;
      button.title = title;
      button.setAttribute('aria-label', title);
      button.addEventListener('click', () => {
        if (view === 'fit') this.resetView();
        else this.setCameraView(view);
      });
      this.cameraTools.appendChild(button);
    }
    this.container.appendChild(this.cameraTools);
    const hint = document.createElement('div');
    hint.className = 'model-camera-hint';
    hint.textContent = en
      ? 'Left: orbit　Right / Shift: pan　Wheel: zoom'
      : '左键旋转　右键 / Shift 平移　滚轮缩放';
    this.cameraHint = hint;
    this.container.appendChild(hint);
  }

  setCameraView(view, distance = null, {target = this.controls.target, immediate = false} = {}) {
    if (this.disposed || !this.running) return;
    const directions = {
      isometric: [1.25, -1.35, 0.95],
      front: [0, -1, 0], back: [0, 1, 0],
      left: [-1, 0, 0], right: [1, 0, 0],
      // A tiny tilt avoids an undefined roll when looking exactly along Z-up
      top: [0, -0.001, 1], bottom: [0, 0.001, -1],
    };
    const direction = directions[view];
    if (!direction) return;
    this.smoothZoom.cancel();
    const current = this.camera.position.distanceTo(target);
    const length = Number.isFinite(distance) && distance > 0 ? distance : Math.max(current, 0.05);
    this.cameraTransition.move(new THREE.Vector3(...direction), length, target, immediate);
    this.requestRender();
  }

  // The dock and the short task preview share a camera. Only refit an untouched
  // default view, and leave user changes made in either host alone.
  fitTaskPreview() {
    const matches = frame => {
      if (!frame || this.disposed || this.orbiting || this.cameraTransition.active || this.smoothZoom.active) return false;
      const same = (a,b) => a.every((v,i) => Math.abs(v - b[i]) < 1e-7);
      return same(this.camera.position.toArray(), frame.camera.position) &&
        same(this.controls.target.toArray(), frame.target) && this.camera.zoom === frame.camera.zoom;
    };
    if (!matches(this.defaultViewState)) return;
    const {camera, target, minDistance, maxDistance} = this.captureViewState();
    this.resetView({immediate:true});
    const fitted = this.captureViewState();
    return () => {
      if (matches(fitted)) this.restoreViewState({...this.captureViewState(), camera, target, minDistance, maxDistance});
    };
  }

  resetView({immediate = false} = {}) {
    if (this.disposed || !this.running) return;
    this.root.updateMatrixWorld(true);
    const box = new THREE.Box3();
    this.root.traverse(node => {
      if (!node.isMesh || node.userData?.layer !== 'visual' || !node.geometry) return;
      if (!this.modelObjectShown('links', node.userData.ownerName)) return;
      node.geometry.computeBoundingBox?.();
      if (node.geometry.boundingBox) box.union(node.geometry.boundingBox.clone().applyMatrix4(node.matrixWorld));
    });
    if (box.isEmpty() && !this.hiddenModels?.size && !this.hiddenStationLinks?.size) box.setFromObject(this.root);
    if (box.isEmpty()) box.set(new THREE.Vector3(-0.2, -0.2, 0), new THREE.Vector3(0.2, 0.2, 0.4));
    const size = box.getSize(new THREE.Vector3());
    const center = box.getCenter(new THREE.Vector3());
    const radius = Math.max(size.length() * 0.5, 0.12);
    const vfov = THREE.MathUtils.degToRad(this.camera.fov);
    const hfov = 2 * Math.atan(Math.tan(vfov / 2) * Math.max(this.camera.aspect, 0.1));
    const distance = radius / Math.sin(Math.min(vfov, hfov) / 2) * 1.18;
    this.controls.minDistance = Math.max(radius * 0.04, 0.005);
    this.controls.maxDistance = Math.max(distance * 35, 15);
    this.camera.near = Math.max(radius / 2000, 0.0005);
    this.camera.far = Math.max(this.controls.maxDistance * 1.5, 40);
    this.camera.updateProjectionMatrix();
    this.setCameraView('isometric', distance, {target: center, immediate});
  }

  resize() {
    if (this.disposed || !this.running || this.paused || !this.renderer) return;
    this.smoothZoom.cancel();
    const width=this.container.clientWidth, height=this.container.clientHeight;
    if (width <= 0 || height <= 0) { this.suspended = true; this.stopScheduledDraw(); return; }
    try {
      if (width !== this.viewportWidth || height !== this.viewportHeight) {
        // setSize clears the WebGL buffer. Commit the latest size with its
        // draw so a disclosure spring cannot present an empty canvas.
        this.resizePending = true;
        this.viewportWidth = width; this.viewportHeight = height;
        // Chromium can drop the last WebGL frame while replacing the window surface
        // Redraw once after a resize burst, including when orbit controls are idle
        if (this.drawCount > 0) {
          clearTimeout(this.resizeTimer);
          this.resizeTimer = setTimeout(() => {
            this.resizeTimer = null;
            this.requestRender();
          }, 90);
        }
      }
      this.camera.aspect=width/height; this.camera.updateProjectionMatrix();
      // A dock transition may start before the next RAF. Finish a visible
      // resize now so the spring begins with the correct backing dimensions.
      if (this.resizePending && this.drawCount > 0 && !this.drawing && this.renderOnce()) return;
      this.requestRender();
    } catch (error) { this.failGraphics(error, 'resize'); }
  }

  stopScheduledDraw() {
    if (this.animationFrame != null) cancelAnimationFrame(this.animationFrame);
    if (this.frameTimer != null) clearTimeout(this.frameTimer);
    clearTimeout(this.resizeTimer);
    this.animationFrame = null; this.frameTimer = null; this.resizeTimer = null;
    this.lastFrameTime = undefined;
  }

  drawable() {
    return !this.paused && !document.hidden && !this.offscreen && this.container.isConnected &&
      this.container.clientWidth > 0 && this.container.clientHeight > 0;
  }

  requestRender() {
    if (this.disposed || !this.running || this.paused) return;
    this.needsRender = true;
    // OrbitControls may emit several changes in one frame. Do not force
    // layout after each event when the next draw is already scheduled.
    if (this.animationFrame != null || this.frameTimer != null || this.drawing) return;
    this.suspended = !this.drawable();
    if (this.suspended) return;
    this.animationFrame = requestAnimationFrame(next => this.animate(next));
  }

  drawScene(interactive = false) {
    if (this.gl.isContextLost()) throw new Error('WebGL context lost');
    // Limit fill cost on large, high-DPI model stages during a gesture.
    // Keep CSS coordinates and the camera unchanged. Resize and redraw in
    // the same frame, including the full-detail frame on release or export.
    let ratio = this.pixelRatio;
    const fast = interactive && this.container.id === 'model-viewport' &&
      this.viewportWidth * this.viewportHeight * ratio * ratio > 800000;
    if (fast) {
      const software = /swiftshader|llvmpipe/i.test(this.diagnostics.unmaskedRenderer);
      const budget = software ? 620000 : 1200000;
      ratio = Math.min(ratio, Math.sqrt(budget / (this.viewportWidth * this.viewportHeight)));
    }
    if (ratio !== this.renderer.getPixelRatio()) {
      this.renderer.setDrawingBufferSize(this.viewportWidth, this.viewportHeight, ratio);
      this.resizePending = false;
    } else if (this.resizePending) {
      this.renderer.setSize(this.viewportWidth,this.viewportHeight,false);
      this.resizePending = false;
    }
    // Swap only for this draw. Picking, bounding boxes, exports and settled
    // frames must always see the full mesh, even if the renderer throws.
    if (fast) for (const [mesh,item] of this.dragMeshes) mesh.geometry=item.drag;
    try { this.renderer.render(this.scene, this.camera); }
    finally { if (fast) for (const [mesh,item] of this.dragMeshes) mesh.geometry=item.original; }
    this.referenceDisplay?.draw();
    if (this.gl.isContextLost()) throw new Error('WebGL context lost during drawing');
    this.drawCount++; this.needsRender = false;
    if (this.status !== 'ready' || this.modelStatusPending) {
      this.status = 'ready'; this.modelStatusPending = false;
      this.diagnostics.pixelRatio = this.renderer.getPixelRatio();
      this.diagnostics.drawingBuffer = [this.canvas.width, this.canvas.height];
      this.emitStatus();
    }
    return true;
  }

  renderOnce() {
    if (this.disposed || !this.running || !this.drawable()) return false;
    try { return this.drawScene(); }
    catch (error) {
      this.failGraphics(error, 'render', this.gl?.isContextLost() ? 'lost' : 'failed');
      return false;
    }
  }

  animate(time = performance.now()) {
    this.animationFrame = null;
    if (this.disposed || !this.running || this.paused) return;
    if (!this.drawable()) { this.suspended = true; this.lastFrameTime = undefined; return; }
    this.suspended = false;
    const interval = this.mode === 'compatibility' ? 1000 / 30 : 0;
    const elapsed = this.lastFrameTime === undefined ? interval : time - this.lastFrameTime;
    if (elapsed + 0.1 < interval) {
      this.frameTimer = setTimeout(() => { this.frameTimer = null; this.requestRender(); }, interval - elapsed);
      return;
    }
    const seconds = this.lastFrameTime === undefined ? 1 / 60 : Math.max(0, Math.min(0.1, elapsed / 1000));
    this.lastFrameTime = time;
    this.drawing = true;
    try {
      // OrbitControls damps per update, even when passed delta time. Catch up
      // after a slow frame without changing the normal 60 Hz pointer response.
      const damping = this.controls.dampingFactor;
      if (this.container.id === 'model-viewport' && seconds > 1/60)
        this.controls.dampingFactor = 1 - (1-damping) ** (seconds*60);
      let changed = this.controls.update(seconds);
      this.controls.dampingFactor = damping;
      // Camera springs follow the same stall policy as desktop UI springs;
      // direct orbit/pan input above keeps its own elapsed-time handling.
      const springSeconds = Math.min(.04, seconds);
      changed = this.cameraTransition.update(springSeconds) || changed;
      changed = this.smoothZoom.update(springSeconds) || changed;
      const interactive = this.orbiting || this.referenceDisplay?.predicting;
      if (this.needsRender || changed) this.drawScene(interactive);
      this.drawing = false;
      // A change event wakes the next frame until OrbitControls' damping is
      // settled; an unchanged scene has no permanently running animation loop
      if (changed || this.cameraTransition.active || this.smoothZoom.active || this.needsRender) this.requestRender();
    } catch (error) {
      this.drawing = false;
      this.failGraphics(error, 'render', this.gl?.isContextLost() ? 'lost' : 'failed');
    }
  }

  disposeRoot() {
    this.referenceDisplay?.detach();
    this.modelGeneration++;
    this.poseFrames=null;this.totalComVisual=null;this.interferenceLinks=null;
    this.setTeachTrace(null); this.clearGhostPose();
    this.disposeGeometryPreparation();
    disposeObject(this.root);
    this.scene.remove(this.root); this.root=new THREE.Group(); this.scene.add(this.root); this.linkGroups.clear(); this.frameHelpers.clear(); this.jointAxes=[]; this.effectiveGroups=[]; this.labels=[]; this.comparisonGroups=[]; this.objectVisibility={links:new Map(),linkFrames:new Map(),joints:new Map()}; this.comGroup=new THREE.Group(); this.root.add(this.comGroup);
  }

  releaseResources() {
    this.referenceDisplay?.detach();
    this.stopScheduledDraw(); this.modelGeneration++;
    this.poseFrames=null;this.totalComVisual=null;
    this.resizeObserver?.disconnect(); this.intersectionObserver?.disconnect();
    if (this.onVisibilityChange) document.removeEventListener('visibilitychange', this.onVisibilityChange);
    this.smoothZoom?.dispose(); this.cameraTransition?.dispose();
    if (this.controls && this.onControlsChange) for (const event of ['change','start','end','zoom-input']) this.controls.removeEventListener(event, this.onControlsChange);
    this.controls?.dispose(); this.cameraTools?.remove(); this.cameraHint?.remove();
    this.canvas?.removeEventListener('webglcontextcreationerror', this.onCreationError);
    this.canvas?.removeEventListener('webglcontextlost', this.onContextLost);
    this.setTeachTrace(null); this.clearGhostPose(); this.disposeGeometryPreparation(); disposeObject(this.scene); this.scene?.clear();
    this.root?.clear(); this.linkGroups?.clear(); this.frameHelpers?.clear();
    this.jointAxes = []; this.effectiveGroups = []; this.labels = []; this.comparisonGroups = [];
    this.modelLoaded = false; this.modelStatus = 'empty'; this.modelErrors = []; this.modelError = null; this.payload = null;
    this.renderer?.dispose();
    // Detaching the canvas does not release its context immediately. Release
    // it explicitly so repeated retry/navigation cannot exhaust WebGL contexts
    this.gl?.getExtension('WEBGL_lose_context')?.loseContext();
    this.canvas?.remove();
  }

  dispose() {
    if (this.disposed) return;
    this.running = false; this.disposed = true; this.status = 'disposed';
    this.releaseResources();
  }
}
