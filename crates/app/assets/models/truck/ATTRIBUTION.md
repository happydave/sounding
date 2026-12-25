# Truck part attribution

The `*.glb` files here are the parts of a military 4x4, and `truck.json` says where each one mounts. Both are copies
from the **engine-spikes** repository's `truck/godot` at `3f91c4d`, which holds the source: scripts that build the parts in
Blender (`truck/blender/build_gear.py`, `build_panels.py`), with the colours, roughness and normals baked from materials the
scripts make. The app draws them in `-- truck` (WI 3623).

`kit_seat.glb` is from asset-harness's mechanical kit: Blender geometry with a Z-Image surface (Apache-2.0). The steering
wheel is the same kit's, in `../parts/`.

License: Apache-2.0 / MIT. No generated mesh is among these files. The truck's own project also has a generated cab, front end
and bed, which are not cleared to ship: do not copy `cab.glb`, `front.glb` or `bed.glb` here.
