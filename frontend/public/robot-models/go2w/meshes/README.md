# Go2-W meshes — local divergence from upstream

These meshes come from Unitree's `unitree_ros`
(`robots/go2w_description/dae/`). Every file here is byte-identical to upstream
**except `left_wheel.dae` and `right_wheel.dae`**, which are patched locally.

## What was removed, and why

Both wheel files are raw Blender exports that still carry the default scene's
camera and light:

```xml
<library_lights>
  <light id="Light-light" name="Light"><technique_common><point>
    <color sid="color">1000 1000 1000</color>
    <quadratic_attenuation>0.00111109</quadratic_attenuation>
```

three.js's `ColladaLoader` instantiates that for real — `new PointLight()` with
an unclamped `color.copy()`, giving roughly 1000x the scene's authored lighting,
with a ~30 m radius. The URDF puts each wheel on two feet, so four of these end
up parented to the robot and travelling with it. Every surface clips to white.

It survived in upstream (and in every fork that copies it) because **RViz and
Gazebo use Assimp**, which imports geometry and materials only and silently
drops `<library_lights>` / `<library_cameras>`. three.js is one of the few
loaders that honours them, so the defect only shows in the web viewer.

Removed from each of the two files:

| Block | Note |
|---|---|
| `<library_cameras>` … `</library_cameras>` | whole library |
| `<library_lights>` … `</library_lights>` | whole library |
| `<node id="Camera" …>` … `</node>` | inside `<library_visual_scenes>` |
| `<node id="Light" …>` … `</node>` | inside `<library_visual_scenes>` |

`<library_geometries>` is untouched and verified bit-identical to upstream; only
the wheel's own node (`FL_wheel` / `FR_wheel`) remains in the visual scene.
About 3.4 KB comes off each file.

## If these meshes are re-pulled from upstream

The lights come back silently — nothing errors, the robot just goes white again.
Re-apply by deleting the four blocks above. To check the current state:

```sh
grep -c '<library_lights>\|<library_cameras>' left_wheel.dae right_wheel.dae   # want 0
grep -c '<library_geometries>' left_wheel.dae right_wheel.dae                  # want 1
```

## Scope

Only this copy (the frontend's) is patched.
`botbrain_ws/src/go2w_pkg/meshes/` is deliberately left identical to upstream:
its consumers go through Assimp, which was never affected.

The sibling `../robot.urdf` also carries a local colour fix — the calf STLs
declared `rgba="1 1 1 1"`, which renders flat white because STL is the one path
where urdf-loader applies the URDF material over whatever the viewer had set.
