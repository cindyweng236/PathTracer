# Monte Carlo Path Tracer

A Monte Carlo path tracer developed in C/C++ for CSCD18: Computer Graphics at the University of Toronto.

This project explores physically based rendering by simulating the transport of light through recursive ray tracing and stochastic sampling. The renderer supports complex geometric objects, realistic material interactions, global illumination, and spatial acceleration for rendering computationally expensive scenes.

## Features

### Physically Based Rendering

- Monte Carlo path tracing
- Global illumination and indirect lighting
- Diffuse reflection
- Specular and rough reflection
- Refraction and Fresnel reflection
- Nested dielectric media
- Russian roulette path termination
- Colour bleeding, soft shadows, and caustics

### Sampling Techniques

- **Importance Sampling (IS):** Uses cosine-weighted hemisphere sampling to improve convergence for diffuse surfaces.
- **Explicit Light Sampling (ES):** Directly samples area light sources to reduce variance in lighting estimation.
- **Stochastic Sampling:** Generates multiple samples per pixel to approximate the rendering equation.

### Optical Dispersion

Simulates wavelength-dependent refraction to produce chromatic dispersion through transparent materials.

The renderer samples wavelengths and uses a wavelength-dependent refractive index to determine how light is refracted through a material.

### Spatial Acceleration

An R-tree-based spatial acceleration structure is integrated at two levels:

- **Scene-level acceleration:** Organizes object bounding boxes to reduce unnecessary ray-object intersection tests.
- **Mesh-level acceleration:** Organizes individual triangle bounding boxes to reduce unnecessary ray-triangle intersection tests.

Ray marching is also accelerated by restricting the marching interval to the object's bounding box.

### Geometry

The renderer supports:

- Spheres
- Planes
- Cylinders
- Triangle meshes loaded from OBJ files
- Implicit surfaces
- Affine geometric transformations

### Implicit Surface Rendering

Complex implicit surfaces are rendered using numerical ray marching instead of closed-form ray-surface intersection equations.

A custom ribbed oblate spheroid is implemented as a demonstration of implicit surface modelling. Surface intersections are detected through ray marching and refined using bisection, while surface normals are calculated from the gradient of the implicit function.

### Performance

- Hierarchical spatial acceleration
- Bounding-box intersection testing
- Closest-intersection pruning
- Configurable R-tree node capacity
- Optional Intel Open Image Denoise (OIDN) integration

## Technical Overview

Each ray carries two RGB quantities throughout the recursive path tracing process:

- **Throughput:** Accumulates material attenuation and Monte Carlo sampling weights along the ray path.
- **Accumulated radiance:** Stores the weighted contributions from light sources encountered or explicitly sampled along the path.

Throughput is updated at each surface interaction according to the material properties and sampling distribution. Light contributions are weighted by the current throughput before being added to the accumulated radiance.

This approach enables global illumination effects to emerge naturally through the simulation of light transport.

## Project Structure

| File / Directory | Description |
|---|---|
| `PathTracer.c` | Core path tracing and light transport algorithms |
| `PathTracer.h` | Renderer declarations and configuration |
| `utils_path.c` | Geometry, intersections, transformations, and image utilities |
| `utils_path.h` | Utility declarations and data structures |
| `rtree.c` | R-tree spatial acceleration library |
| `svdDynamic.c` | Singular value decomposition utilities |
| `scenes/` | Scene definitions |
| `assets/` | Meshes, spectral colour maps, and other rendering assets |
| `compile/` | Compilation and demonstration scripts |
| `rendered_images/` | Rendered output images |

## Building and Running

### Requirements

- GCC
- G++
- OpenMP
- Linux or a compatible Unix environment
- Intel Open Image Denoise (optional)

### Compilation

Compile the R-tree library:

```bash
gcc -std=c11 -O3 -DRTREE_DIMS=3 -DRTREE_MAXITEMS=10 \
    -c rtree.c -o rtree.o
```

Compile the path tracer:

```bash
g++ -O3 -g -fopenmp -DDIMS=3 \
    -D__USE_IS -D__USE_ES \
    svdDynamic.c PathTracer.c utils_path.c rtree.o \
    -lm -o PathTracer
```

### Rendering

```bash
./PathTracer <resolution> <maximum_depth> <samples> <output_file>
```

For example:

```bash
./PathTracer 512 7 1000 rendered_images/output.ppm
```

This renders a 512 × 512 image with a maximum recursion depth of 7 and 1000 samples per pixel.

### Compiler Configuration

| Compiler flag | Description |
|---|---|
| `-D__USE_IS` | Enables importance sampling |
| `-D__USE_ES` | Enables explicit light sampling |
| `-D__DISPERSION` | Enables optical dispersion |
| `-D__USE_OIDN` | Enables optional image denoising, with OIDN installed and linked |
| `-DRTREE_MAXITEMS=10` | Configures the R-tree node capacity when compiling the R-tree library |
| `-D__SCENE_FILE` | Selects the scene definition file |
| `-fopenmp` | Enables parallel rendering |

## Demonstrations

| Demonstration | Compilation Script | Output Image |
|---|---|---|
| Cornell Box | `compile/cornell_IS_ES.sh` | `Cornell_IS_ES.ppm` |
| Optical Dispersion | `compile/dispersion.sh` | `dispersion.ppm` |
| Spatial Acceleration | `compile/acceleration.sh` | `acceleration.ppm` |
| Implicit Surface / Ray Marching | `compile/pumpkin.sh` | `pumpkin.ppm` |

The spatial acceleration demonstration renders a scene containing 100 Stanford bunny meshes.

To run a demonstration:

```bash
sh compile/acceleration.sh
```

## Limitations

- Ray marching is computationally expensive compared with analytical intersection methods.
- Implicit surfaces currently do not support texture mapping or use as area light sources.
- Rendering quality and convergence depend on the number of samples, recursion depth, scene complexity, and sampling techniques.
- Optical dispersion uses an RGB approximation of wavelength-dependent light transport.

## Acknowledgements

- CSCD18: Computer Graphics, University of Toronto — course materials and starter code.
- [tidwall/rtree.c](https://github.com/tidwall/rtree.c) — R-tree spatial indexing library.
- [Intel Open Image Denoise](https://www.openimagedenoise.org/) — optional image denoising.
- Stanford Bunny — Stanford Computer Graphics Laboratory.

## Topics

Computer Graphics · Physically Based Rendering · Monte Carlo Integration · Path Tracing · Ray Marching · Spatial Acceleration · Computational Geometry · Parallel Computing
