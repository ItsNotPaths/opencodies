# Scene standard (draft, 2026-12-02)

One way to store and draw a game's world, shared by rb-rowser, openwavu and opencodies (gravl.party).
It has three parts:

1. **Asset files**: what an importer writes. glTF 2.0 and DDS.
2. **Level**: what a sim reads. Triangles, surface data and the route.
3. **Frame scene**: what a presenter sends to a renderer each frame. Plain data, the whole scene every time.

The renderer keeps no game state: only loaded assets, and the last two scenes for blending. The same
frame scene drives the native host (openwavu, the raylib demo) and the web host (three.js).

## 1. Asset files

- `.glb`, glTF 2.0. Metres, Y up, right handed. A car faces +Z.
- Game frames become glTF's at import. RBR: its render space (Y up, left handed) by negating z; the sim's
  frame (Z up, a car's front at -Y) by (x, z, -y).
- Code finds a glb node by its **name**, never by its index. Names are unique in a file. Re-exports
  keep names, so code keeps working.
- Textures are `textures/<owner>/<name>.dds`, paths lowercased: a DDS as the game stores it; a TGA converted
  to an uncompressed 32 bit DDS. `<name>` keeps
  the set folders a stage's textures come in (`dry/new/road.dds`). A material points at its DDS
  through `MSFT_texture_dds` with a relative uri (as openwavu does now). The web build adds a KTX2 copy
  of each through `KHR_texture_basisu`; the importer never writes KTX2.
- Texture sets (RBR's dry, damp and wet): `KHR_materials_variants`. One variant per set, by name.
- Vertex colours: `COLOR_0`; values can pass 1. Lightmap or second UV: `TEXCOORD_1`.
- Objects that repeat (trees, poles, stones): `EXT_mesh_gpu_instancing`.
- Nodes that start hidden (broken props, alternates): `KHR_node_visibility`. This replaces openwavu's
  `_DRWOFF_` name rule.
- Game data the standard has no field for: `extras.<game>` on the node or material
  (openwavu's `extras.tk5_passes` fits this).
- The same input gives the same bytes.

### Car

One glb per car. The root is `car`, the frame the car's physics files use (RBR: the vehicle frame). The sim's
car frame starts at the centre of gravity, so a host places `car` at the sim's pose times a move by minus
`centre-of-gravity` (the car's surface `.forms`). The sim's view drives these nodes by name:

| node | moved by |
| --- | --- |
| `body` | the car's pose (the root) |
| `wheel_front_left`, `wheel_front_right`, `wheel_rear_left`, `wheel_rear_right` | wheel travel, steer, spin |
| `steering_wheel` | steering |
| `e_door_l`, `e_door_r`, `e_bonnet`, `e_exhaust` | the sim's hinges (`Door_Left`, `Door_Right`, `Bonnet`, `Exhaust`): bind pose while latched, then turned about the hinge; the node's pivot is the hinge point |
| `e_bumper_f`, `e_bumper_b`, `e_wing` | the sim's mounts (`Front_Bumper`, `Rear_Bumper`, `Wing`): bind pose while fixed, then moved by the mount's offset |
| a torn off or gone part's node and everything under it (a door takes its glass and mirrors) | hidden; the game never drew a detached part (guess, not seen in a run) |

Every mesh node carries `extras.rbr.view`: `exterior` for the chase view, `interior` for the cockpit views. The
interior ones are hidden; a host in a cockpit view shows them and hides the exterior ones.

Dents: a mesh the game bends with damage has one morph target, each vertex's move at full damage, and two custom
vertex attributes: `_DENT_ZONES` (4 x u8, damage zones) and `_DENT_WEIGHTS` (4 x f32, each zone's share). With
`dents[zone]` from the sim's damage state (0 to 1), a vertex moves by `min(1, sum of share x dents[zone])` of its
target; normals stay. That is per vertex, which glTF's per mesh morph weights cannot say, so a host applies it
itself (a vertex shader, or the vertex buffer rewritten when the dents change, as the game did). A plain viewer
shows the car undented.

Scrapes and dirt: a material whose shader blends them carries `extras.rbr.scrape_texture` and
`extras.rbr.dirt_texture` (texture indexes; both on the same uv as the base colour). With `amount` the vertex's dent
amount above (0 on meshes with no dent) and `lit` the vertex lighting:

```
dirt     = saturate(dirt_texture.a * dirt_amount)          every dirt mask; the game scaled only CarPaint's, the rest drew whole
diffuse  = lerp(base_colour, dirt_colour, dirt)
shine    = reflection and specular * (1 - dirt) * base_colour.a
painted  = diffuse * lit + shine
scraped  = scrape_texture.rgb * lit                         no shine on bare metal
colour   = lerp(painted, scraped, saturate(amount * scrape_texture.a))
```

Cracks: every window mesh carries `extras.rbr.window` (`windscreen`, `right_front`, `right_back`, `left_front`,
`left_back`, `rear`) and two uv sets, `_CRACK_UV_LEFT` and `_CRACK_UV_RIGHT`, one per half of the crack texture
(`extras.rbr.crack_texture` on `car`). For each half in the sim's `cracks[window]` the host draws the window mesh again
over its glass with the crack texture on that half's uvs. The game mirrored the windscreen's and rear window's u at
random per car (u to 1 - u), and drew a side window's one crack from either half at random.

Lamps: the sim's `broken_lamps` name switch boxes (`Light_Left_Front` is `light_lf`, `Brake_Middle_Back` is
`brake_m`, ...). A broken lamp's switch box shows its `off` mesh for good, and its `lightglass` twin (`lightglass_lf`)
hides. With `lamps_dead` (an engine fire) no lamp lights.

`dirt_amount` (0 to 0.9) is the sim's `Car_State.dirt`: it grows while the tyres spin in soft ground, never shrinks. `dirt_colour` is on the root
`car` node, `extras.rbr.dirt_colour` (rgb 0 to 1): the game's default brown, as the colour it drew with was never set.

### Stage

A stage is too big for one file (RBR's `.lbs` is about 26 MB). It is split the way the game splits it,
one glb per piece, with an index that lists the pieces and their bounds:

```
stages/<stage>/index.json        pieces: name, file, bounds; markers
stages/<stage>/<piece>.glb
stages/<stage>/collision.glb     the level (below), with surfaces.forms and route.forms
```

## 2. Level

What a sim needs from a stage. The sim never reads files: the host reads the level and hands the sim
plain arrays (`load_level(corners, codes)`, as opencodies' `sim_load_mesh`).

- `collision.glb`: triangles only, in glTF's frame like every asset. When a triangle is one surface, each
  primitive's material name is a 4 byte surface code (`GRVL`), the same codes as opencodies.
- A game whose ground varies inside a triangle keeps its own data in custom vertex attributes (glTF's `_NAME`
  rule), every triangle with three corners of its own. RBR's: `_SURFACE` (u8 map A, map B, the blend from A's
  surface to B's, 0..31, and a weight only the rigid body's ray down reads; bit 7 of those two is the game's
  flag beside each) and `_SURFACE_UV` (u8 u, v on map A, then on map B, 0..15). The maps are in
  `surfaces.forms`: the stage's surface names, then per wetness and wear the
  16 x 16 maps as indexes into them, the cell at (16 u, 16 v), clamped. The importer stores them as the game
  read them (it read only each map's diagonal) and adds an all-`Undefined` map for triangles that named none.
- `route.forms`, in the sim's frame (RBR: metres, Z up): the road's spline, the timing lines as distances
  along it (a missing one is `none`), and the brake walls as quads.
- Surfaces: one table per game, name or code to parameters. The sim reads it with the car.

A level made by hand or by a tool (`rbr-levelgen`) is one standard glb, with no files beside it:

- Every triangle in the scene is ground; nodes may use a matrix or translation, rotation and scale, meshes may be
  indexed or not. Each primitive's material name is a surface's base name (`Gravel_Fine_Shallow`): the host picks the
  conditions, and the loader takes `<base>_<wetness>`, or the base itself for a surface with none (`Snowwall`). A name
  that carries a wetness is refused.
- A node with `extras.rbr.prop` (a body in `prop_bodies.forms`, `PIG`) is a prop: its mesh's corners, each once, are
  the shape's convex hull, its world transform the placement and scale. Bodies that never move join the ground.
- The node with `extras.rbr.route` is the road. Its translation animation is the spline: keys at metres along the road,
  `CUBICSPLINE` as written (glTF's tangents are per metre; each key's in and out tangent must make one tangent per key),
  `LINEAR` keys with tangents through their neighbours. `extras.rbr.route` holds the timing lines: `start`, `finish`
  and `splits`, metres along it. Its parent's transform applies.
- Not yet: brake walls and soft volumes; a `.gltf` with its own files.

## 3. Frame scene

Plain data in one block (`scene/scene.odin`). It builds on openwavu's `ow_scene.h` (version 2), with three changes:
it uses glTF's names and units, it finds parts by name, and no 0 or empty value stands for something else.

- **Header**: version, then the size of each struct as the sender built it. Fields are only ever added at
  the end of a struct, so a renderer reads old and new senders alike.
- **Camera**: a transform (it looks down its -Z, as a glTF camera node), vertical field of view, near and
  far distance.
- **Lights**: `KHR_lights_punctual` kinds: directional, point, spot. Colour, intensity, a range kind
  (unlimited or limited) and a range.
- **Fog**: a kind (none or linear), colour, start, end.
- **Nodes**: an identifier that matches the node across frames, an asset, a transform, a variant
  (the asset's default or a named one), a pose (rest or bones), a clip (none or playing, with its time),
  flags and a class (gameplay or scenery).
- **Part overrides**: per node, a list of (glb node name, visibility, transform). The visibility is the
  asset's default, shown or hidden. The transform is the asset's default or a local one. Wheels, doors
  and broken props use these.

Assets come and go with their own verbs: `asset_load(path) -> identifier`, `asset_release(identifier)`,
`asset_state(identifier) -> loading | ready | failed`. A node whose asset is not ready draws nothing.

Blending (openwavu's rule): the renderer blends the newest two scenes by node identifier. Transforms,
bones, camera and clip times blend. A node with the `No_Blend` flag snaps.

Not in version 1, added when openwavu moves over: material overrides (tint, texture swap, shader) and
effects. Both come over from `ow_scene.h` as they are.

## Open questions

- Does three.js load `KHR_node_visibility` and `KHR_materials_variants` from a glb, or do we add the plugin?
- How RBR splits a stage inside `.lbs` and `.trk`. That split decides the pieces.
- The surface table's file format. openwavu keeps numbers in SQLite, opencodies in ZON; rb-rowser writes forms.
