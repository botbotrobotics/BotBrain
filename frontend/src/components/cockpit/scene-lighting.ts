import * as THREE from 'three';

export interface SceneLighting {
  dispose(): void;
}

/**
 * The viewer's light rig: a hemisphere fill plus a key light, identical in
 * every mode.
 *
 * It used to sit *on top of* a separate Ambient+Directional pair in the viewer,
 * so map mode ran at roughly twice the intended exposure and washed the robot
 * out. One rig means that cannot happen again — and the hemisphere's sky/ground
 * split gives the robot volume that a flat AmbientLight never did.
 *
 * Deliberately stateless: no shadows, no fog, nothing that depends on which
 * mode the viewer is in. Shadow maps cost a 2048² render every frame on a
 * board that already shares its GPU with perception, and had to be switched
 * off above 4000 walls anyway; fog hides exactly the distant geometry an
 * operator is trying to read. Both were also the only reason the rig needed to
 * know about map bounds.
 *
 * A DirectionalLight is infinite — only its direction matters, not its
 * distance — so this lights the robot correctly wherever odometry has carried
 * it, with no target to keep aimed.
 */
export function createSceneLighting(scene: THREE.Scene): SceneLighting {
  const group = new THREE.Group();
  group.name = 'SceneLighting';

  const hemi = new THREE.HemisphereLight(0xdfe7f5, 0x42474f, 0.7);
  hemi.position.set(0, 0, 30);
  group.add(hemi);

  const dir = new THREE.DirectionalLight(0xfff6e8, 1.15);
  dir.position.set(8, 8, 16);
  group.add(dir);

  scene.add(group);

  function dispose() {
    scene.remove(group);
    hemi.dispose();
    dir.dispose();
  }

  return { dispose };
}
