# Use an imported rocket model

The animation works with the procedural model by default. An imported mesh is optional. Obtain a model under terms that permit your intended use and preserve its creator credit. No third-party model files are included here.

## General OBJ/STL workflow with Blender

1. Import your OBJ or STL through Blender's File > Import menu. Remove the default cube and unrelated mesh objects. Keep only the vehicle geometry; the script exports every mesh object in the scene.
2. Rotate the vehicle so its nose points along world +X, its length runs along X, and its thrust axis passes through the center of the Y/Z bounds. Apply object transforms if needed and visually check the orientation. The exporter uses world coordinates and evaluated modifiers.
3. Reduce excessive geometry with Blender's Decimate modifier if necessary. Assign material viewport colors if desired. This export preserves approximate solid material colors, not image textures, UV maps, or full shader appearance. STL has no material colors and uses a neutral default.
4. Save the prepared scene as `rocket.blend`. From the repository root, run:

```text
blender --background rocket.blend --python plotting/export_rocket_mesh.py -- outputs/rocket_mesh.json
```

Use the path to your Blender executable if `blender` is not on your shell's path. Alternatively, open the exporter in Blender's Scripting workspace and run it; the default output is `rocket_mesh.json` in Blender's current working directory.

5. In MATLAB, convert the JSON to the optional model file:

```matlab
addpath("plotting")
buildRocketModel("outputs/rocket_mesh.json")
```

This writes `plotting/rocket_model.mat`. `rocket3dModel` loads it automatically on the next render. Move that MAT file out of `plotting/` to return to the procedural model.

The exporter normalizes the vehicle length to 42 display units, centers the Y/Z bounds, and places its aft X bound at -14 so the illustrative plume aligns with the existing renderer. This changes visual geometry only, not mass, inertia, thrust, or the optimization model. For a different nozzle location or vehicle configuration, adjust `plumeShape.nozzle` and dimensions in `plotting/rocket3dModel.m` and keep the physical `problem.r_T` consistent with the intended vehicle.

Inspect the converted model before rendering a full video:

```matlab
figure; ax = axes; rocket3dModel(ax);
axis equal; view(3); grid on
```

Then run an entry script and call `generate_landing_animation(rocket)` to export the solved trajectory. Use the FFmpeg command below to convert the video to a README GIF. Generated JSON, MAT, and original model assets are ignored by Git.

## Original reference-asset converter

`convert_saturn_asset.cjs` is the original specialized Node.js converter, adapted to accept explicit paths:

```text
node plotting/convert_saturn_asset.cjs model.fbx model.blend plotting/rocket_model.mat
```

It expects the reference Saturn V asset's FBX 7.4 geometry/material layout and the packed body-paint PNG in its Blender file. It uses Node.js built-ins and does not launch Blender or MATLAB. It is not a general OBJ/STL converter; use the Blender workflow above for other models. Other material colors are approximations. Both source files are required; they are not distributed with this repository.

The general Blender exporter and specialized reference converter are alternative routes to the same optional MATLAB model. Credit and license obligations for your chosen asset apply to the model and rendered media.

## README GIF conversion

From the repository root, run:

```text
ffmpeg -i outputs/landing_animation.mp4 -filter_complex "[0:v]fps=10,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" -loop 0 -y media/landing_animation.gif
```
