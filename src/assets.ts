import { InstancedMesh, Line, LoadingManager, Material, Mesh, Object3D, Points, Texture } from "three";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { DRACOLoader, DRACO_GLTF_CONFIG } from "three/addons/loaders/DRACOLoader.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { MTLLoader } from "three/addons/loaders/MTLLoader.js";
import { OBJLoader } from "three/addons/loaders/OBJLoader.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import URDFLoader from "urdf-loader";
import { errorMessage } from "./bridge";

type FetchAsset = (uri: string) => Promise<Uint8Array>;
const text = new TextDecoder();
const blank = "data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+jRZkAAAAASUVORK5CYII=";

function relativeTo(uri: string, base: string) {
  return new URL(uri.replaceAll("\\", "/"), base).href;
}

// Three resolves secondary resources synchronously. Pre-fetch only the named
// dependencies via the bridge, then hand Three local URLs scoped to this load.
class Resources {
  readonly errors = new Set<string>();
  readonly draco = new DRACOLoader().setDecoderPath(DRACO_GLTF_CONFIG).setWorkerLimit(2);
  private urls = new Map<string, string>();

  constructor(readonly fetchAsset: FetchAsset) {}

  async prepare(base: string, references: string[]) {
    for (const ref of new Set(references)) {
      if (!ref || ref.startsWith("data:")) {
        continue;
      }
      const uri = relativeTo(ref, base);
      if (!this.urls.has(uri)) {
        try {
          const bytes = await this.fetchAsset(uri);
          this.urls.set(uri, URL.createObjectURL(new Blob([bytes.slice().buffer])));
        } catch (error) {
          this.errors.add(uri + " — " + errorMessage(error));
          this.urls.set(uri, blank);
        }
      }
    }
  }

  manager(base: string) {
    const manager = new LoadingManager();
    manager.setURLModifier((ref) => {
      if (/^(data|blob):/.test(ref)) {
        return ref;
      }
      const uri = relativeTo(ref, base);
      const url = this.urls.get(uri);
      if (!url) {
        this.errors.add("Unresolved resource " + uri);
      }
      return url ?? blank;
    });
    manager.onError = (url) => {
      const uri = [...this.urls].find(([, value]) => value === url)?.[0];
      this.errors.add("Could not decode " + (uri ?? base));
    };
    return manager;
  }

  dispose() {
    this.draco.dispose();
    for (const url of this.urls.values()) {
      if (url.startsWith("blob:")) {
        URL.revokeObjectURL(url);
      }
    }
  }
}

function gltfReferences(buffer: ArrayBuffer, binary: boolean) {
  const json = binary ? new Uint8Array(buffer, 20, new DataView(buffer).getUint32(12, true)) : buffer;
  const data = JSON.parse(text.decode(json)) as { images?: { uri?: string }[]; buffers?: { uri?: string }[] };
  return [...data.buffers ?? [], ...data.images ?? []].flatMap((entry) => entry.uri ? [entry.uri] : []);
}

async function loadMesh(uri: string, material: Material, resources: Resources): Promise<Object3D> {
  const format = uri.split(".").pop()?.toLowerCase();
  const bytes = await resources.fetchAsset(uri);
  if (format === "stl") {
    return new Mesh(new STLLoader().parse(bytes.slice().buffer), material);
  }
  const manager = resources.manager(uri);
  if (format === "glb" || format === "gltf") {
    const buffer = bytes.slice().buffer;
    await resources.prepare(uri, gltfReferences(buffer, format === "glb"));
    const loader = new GLTFLoader(manager).setDRACOLoader(resources.draco);
    return (await loader.parseAsync(buffer, "")).scene;
  }

  const source = text.decode(bytes);
  // COLLADA and OBJ return before their textures finish decoding.
  const complete = new Promise<void>((resolve) => { manager.onLoad = resolve; });
  manager.itemStart(uri);
  let model: Object3D;
  if (format === "dae") {
    const xml = new DOMParser().parseFromString(source, "application/xml");
    const images = Array.from(xml.querySelectorAll("image > init_from"), (el) => el.textContent?.trim() ?? "");
    await resources.prepare(uri, images);
    const dae = new ColladaLoader(manager).parse(source, "");
    if (!dae) throw new Error("Invalid COLLADA document");
    model = dae.scene;
  } else if (format === "obj") {
    const loader = new OBJLoader(manager);
    const library = /^mtllib\s+(.+)$/m.exec(source)?.[1]?.trim();
    if (library) {
      const mtl = relativeTo(library, uri);
      try {
        const data = text.decode(await resources.fetchAsset(mtl));
        const creator = new MTLLoader(manager).parse(data, new URL(".", mtl).href);
        const maps = Object.values(creator.materialsInfo).flatMap((info) =>
          Object.entries(info).flatMap(([key, value]) => /^(map_|bump|norm|disp)/.test(key) && typeof value === "string"
            ? [creator.getTextureParams(value, {}).url] : []));
        await resources.prepare(mtl, maps);
        loader.setMaterials(creator);
      } catch (error) {
        resources.errors.add(mtl + " — " + errorMessage(error));
      }
    }
    model = loader.parse(source);
    if (!loader.materials) {
      model.traverse((node) => { if (node instanceof Mesh) node.material = material; });
    }
  } else {
    throw new Error("Unsupported mesh format");
  }
  manager.itemEnd(uri);
  await complete;
  return model;
}

export async function loadRobot(xml: string, fetchAsset: FetchAsset, signal?: AbortSignal) {
  const doc = new DOMParser().parseFromString(xml, "application/xml");
  const root = doc.documentElement;
  if (root.nodeName !== "robot" || !root.querySelector(":scope > link")) {
    throw new Error("Expected a URDF robot with at least one link");
  }
  const resources = new Resources((uri) => {
    signal?.throwIfAborted();
    return fetchAsset(uri);
  });
  const manager = resources.manager("package://urdf/");
  const loader = new URDFLoader(manager);
  loader.packages = (pkg) => "package://" + pkg;
  const meshes: Array<() => Promise<void>> = [];
  const cache = new Map<string, Object3D>();
  loader.loadMeshCb = (uri, _manager, material, done) => {
    meshes.push(async () => {
      try {
        const cached = cache.get(uri);
        const mesh = cached ? cached.clone() : await loadMesh(uri, material, resources);
        if (/\.(dae|gltf|glb)$/i.test(uri)) {
          cache.set(uri, mesh);
        }
        done(mesh);
      } catch (error) {
        resources.errors.add(uri + " — " + errorMessage(error));
      }
    });
  };

  try {
    const textures = Array.from(root.querySelectorAll("material > texture[filename]"),
      (el) => el.getAttribute("filename")!);
    await resources.prepare("package://urdf/", textures);
    signal?.throwIfAborted();
    const complete = new Promise<void>((resolve) => { manager.onLoad = resolve; });
    manager.itemStart("urdf");
    const robot = loader.parse(root);
    manager.itemEnd("urdf");
    await complete;
    try {
      // Sequence large asset replies to stay within the bridge send buffer.
      for (const load of meshes) {
        signal?.throwIfAborted();
        await load();
      }
      signal?.throwIfAborted();
      return { robot, errors: [...resources.errors] };
    } catch (error) {
      disposeObject(robot);
      throw error;
    }
  } finally {
    resources.dispose();
  }
}

export function createModelOpacity(root: Object3D) {
  const originals = new Map<Material, Pick<Material, "opacity" | "transparent" | "depthWrite" | "alphaTest">>();
  root.traverse((node) => {
    if (node instanceof Mesh || node instanceof Line || node instanceof Points) {
      for (const material of [node.material].flat()) {
        const { opacity, transparent, depthWrite, alphaTest } = material;
        originals.set(material, { opacity, transparent, depthWrite, alphaTest });
      }
    }
  });

  let previous = 1;
  return (opacity: number) => {
    if (opacity === previous) return;
    previous = opacity;
    for (const [material, original] of originals) {
      const transparent = original.transparent || opacity < 1;
      const changed = material.transparent !== transparent;
      material.opacity = original.opacity * opacity;
      material.transparent = transparent;
      material.depthWrite = opacity === 1 && original.depthWrite;
      // Keep the authored cutout threshold relative to the faded alpha.
      material.alphaTest = original.alphaTest * opacity;
      if (changed) material.needsUpdate = true;
    }
  };
}

export function disposeObject(root: Object3D) {
  root.removeFromParent();
  const materials = new Set<Material>();
  const textures = new Set<Texture>();
  const geometries = new Set<Mesh["geometry"]>();
  root.traverse((node) => {
    if (node instanceof Mesh || node instanceof Line || node instanceof Points) {
      geometries.add(node.geometry);
      for (const material of [node.material].flat()) {
        materials.add(material);
      }
      if (node instanceof InstancedMesh) node.dispose();
    }
  });
  for (const geometry of geometries) geometry.dispose();
  for (const material of materials) {
    for (const value of Object.values(material)) {
      if (value instanceof Texture) textures.add(value);
    }
    material.dispose();
  }
  for (const texture of textures) {
    texture.dispose();
    if (typeof ImageBitmap !== "undefined" && texture.image instanceof ImageBitmap) texture.image.close();
  }
}
