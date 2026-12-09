#!/bin/sh
set -e

gcc -std=c11 -O3 -DRTREE_DIMS=3 -DRTREE_MAXITEMS=20 -c rtree.c -o rtree.o

# Set OIDN_ROOT to an Open Image Denoise install prefix to enable denoising.
if [ -n "${OIDN_ROOT:-}" ]; then
  if [ ! -f "$OIDN_ROOT/include/OpenImageDenoise/oidn.h" ] ||
     [ ! -d "$OIDN_ROOT/lib" ]; then
    echo "OIDN_ROOT must contain include/OpenImageDenoise/oidn.h and lib/" >&2
    exit 1
  fi
  g++ -O3 -g -fopenmp -D__DISPERSION -D__USE_IS -D__USE_ES -DDIMS=3 \
    -D__SCENE_FILE=\"scenes/acceleration.c\" \
    -D__USE_OIDN "-I$OIDN_ROOT/include" \
    svdDynamic.c PathTracer.c utils_path.c rtree.o -lm \
    "-L$OIDN_ROOT/lib" "-Wl,-rpath,$OIDN_ROOT/lib" -lOpenImageDenoise \
    -o PathTracer
else
  g++ -O3 -g -fopenmp \
  -D__SCENE_FILE=\"scenes/acceleration.c\" \
  -D__DISPERSION -D__USE_IS -D__USE_ES -DDIMS=3 \
    svdDynamic.c PathTracer.c utils_path.c rtree.o -lm -o PathTracer
fi

# Use this command to compile single-threaded for developing and debugging your code
#g++ -O3 -g -D__USE_IS svdDynamic.c PathTracer.c utils_path.c -lm -o PathTracer
#g++ -O3 -g -DDIMS=3 -DRTREE_MAXITEMS=64 svdDynamic.c PathTracer.c utils_path.c rtree.o -lm -o PathTracer

#export OMP_NUM_THREADS=12

# Use this command to compile multi-threaded so you can quickly render complex images
# once your code is working
#g++ -O3 -g -fopenmp svdDynamic.c PathTracer.c utils_path.c -lm -o PathTracer

./PathTracer 512 5 1000 rendered_images/acceleration.ppm

 