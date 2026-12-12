import * as THREE from './vendor/three/build/three.module.js';
import {STLLoader} from './vendor/three/jsm/loaders/STLLoader.js';

// Parsing and exact 25-degree edge extraction can scan millions of STL
// vertices. Keep that immutable preparation off the interaction thread.
const unpack=data=>{
  const geometry=new THREE.BufferGeometry();
  for(const [name,attribute] of Object.entries(data.attributes))
    geometry.setAttribute(name,new THREE.BufferAttribute(attribute.array,attribute.itemSize,attribute.normalized));
  if(data.index)geometry.setIndex(new THREE.BufferAttribute(data.index.array,1));
  return geometry;
};
const pack=geometry=>({attributes:Object.fromEntries(Object.entries(geometry.attributes).map(([name,attribute])=>
  [name,{array:attribute.array,itemSize:attribute.itemSize,normalized:attribute.normalized}])),
  index:geometry.index?{array:geometry.index.array}:null});

// Match Three.js EdgesGeometry's four-decimal welding, 25° crease rule and
// boundary order, interning the vertices once to avoid per-edge string keys
function outlinePositions(geometry) {
  const position = geometry.getAttribute('position'), index = geometry.getIndex();
  const stride = position.count, count = index ? index.count : stride;
  const vertex = index ? i => index.getX(i) : i => i;
  if (!Number.isSafeInteger(stride * stride))
    return new THREE.EdgesGeometry(geometry,25).getAttribute('position').array;
  const vertices = new Map(), edges = new Map(), lines = [];
  const triangle = new THREE.Triangle(), normal = new THREE.Vector3();
  const ids = [0, 0, 0];
  const threshold = Math.cos(THREE.MathUtils.DEG2RAD * 25);
  const vertexId = v => {
    const x = Math.round(v.x * 1e4), y = Math.round(v.y * 1e4), z = Math.round(v.z * 1e4);
    // Three signed 17-bit coordinates fit exactly in a JS number. Preserve
    // the full integer coordinates for larger meshes and non-metric models
    const key = Math.max(Math.abs(x), Math.abs(y), Math.abs(z)) < 65536
      ? (x * 131072 + y) * 131072 + z : `${x},${y},${z}`;
    let id = vertices.get(key);
    if (id === undefined) { id = vertices.size; vertices.set(key, id); }
    return id;
  };
  const append = corner => {
    const i = vertex(corner), j = vertex(corner % 3 === 2 ? corner - 2 : corner + 1);
    lines.push(position.getX(i), position.getY(i), position.getZ(i),
               position.getX(j), position.getY(j), position.getZ(j));
  };
  for (let i = 0; i < count; i += 3) {
    triangle.setFromAttributeAndIndices(position, vertex(i), vertex(i+1), vertex(i+2));
    ids[0] = vertexId(triangle.a); ids[1] = vertexId(triangle.b); ids[2] = vertexId(triangle.c);
    if (ids[0] === ids[1] || ids[1] === ids[2] || ids[2] === ids[0]) continue;
    triangle.getNormal(normal);
    for (let k = 0; k < 3; ++k) {
      const a = ids[k], b = ids[(k+1)%3];
      const reverse = b * stride + a;
      const other = edges.get(reverse);
      if (other) {
        if (normal.dot(other.normal) <= threshold) append(i+k);
        edges.set(reverse, null);
      } else if (!edges.has(a * stride + b)) {
        edges.set(a * stride + b, {index:i+k, normal:normal.clone()});
      }
    }
  }
  for (const edge of edges.values()) if (edge) append(edge.index);
  return new Float32Array(lines);
}

self.onmessage=({data})=>{
  try{
    const result = {id:data.id};
    const transfers = new Set();
    if (data.kind === 'stl') {
      const geometry = new STLLoader().parse(data.resource);
      if (data.outline) result.edges = outlinePositions(geometry);
      result.geometry = pack(geometry);
      for (const attribute of Object.values(result.geometry.attributes)) transfers.add(attribute.array.buffer);
      if (result.geometry.index) transfers.add(result.geometry.index.array.buffer);
    } else {
      result.edges = outlinePositions(unpack(data.geometry));
    }
    if (result.edges) transfers.add(result.edges.buffer);
    self.postMessage(result,[...transfers]);
  }catch(error){self.postMessage({id:data.id,error:error?.message||String(error)});}
};
