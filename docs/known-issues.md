# Known issues

Problems in Rerun (0.37) that affect what the bridge shows, with workarounds. Each is in
Rerun's mesh importers, which the bridge uses for URDF meshes and `MESH_RESOURCE` markers.

## Some COLLADA (`.dae`) meshes load empty

Rerun's DAE importer fails on some COLLADA files and draws nothing for them, logging
`<instance_geometry> references unknown geometry <id>` in the viewer. The visual meshes of
`ur_description`'s UR robots are among them, so a UR arm shows only the links with other mesh
formats.

The bridge hides `<collision>` geometry by default (`robot_collision: false`), so a link whose
visual mesh fails to load is missing instead of being drawn from its collision mesh. Setting
`robot_collision: true` brings the collision meshes back as a stand-in.

Workaround: convert the meshes to glTF binary (`.glb`), for example with
[trimesh](https://trimesh.org) and pycollada, and point the URDF at the `.glb` files:

```python
import pathlib, trimesh

for dae in pathlib.Path('meshes/ur5e/visual').glob('*.dae'):
    trimesh.load(dae, force='scene').export(dae.with_suffix('.glb'))
```

## glTF scenes without `nodes` fail to load

A glTF file with a scene that has no `nodes` field fails with ``missing field `nodes` ``, and
nothing in the file is drawn. The glTF specification makes the field optional.

Workaround: give every scene a `nodes` array, empty if need be.

## Every glTF scene is drawn, not only the default one

Rerun draws the nodes of all scenes in a glTF file instead of only those of the default scene
(the top-level `scene`). Assets that keep collider or helper geometry in a second scene show
those shapes over the visual mesh.

Workaround: remove the extra scenes, or empty their `nodes`.
