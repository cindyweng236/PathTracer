/*
  CSC D18 - Path Tracer code.

  Derived from the ray tracer starter code. Most function
  names are identical, though in practice the implementation
  should be much simpler!

  You only need to modify or add code in sections
  clearly marked "TO DO" - remember to check what
  functionality is actually needed for the corresponding
  assignment!

  Last updated: Aug. 2017   - F.J.E.
*/

/*****************************************************************************
 * COMPLETE THIS TEXT BOX:
 *
 * 1) Student Name:
 * 2) Student Name:
 *
 * 1) Student number:
 * 2) Student number:
 *
 * 1) UtorID
 * 2) UtorID
 *
 * We hereby certify that the work contained here is our own
 *
 * ____________________             _____________________
 * (sign with your name)            (sign with your name)
 ********************************************************************************/

#include "utils_path.h" // <-- This includes PathTracer.h
// #define __USE_IS			// Use importance sampling for diffuse materials
// #define __USE_ES			// Use explicit light sampling
// #define __DEBUG			// <-- Use this to turn on/off debugging output

#ifdef __USE_OIDN
#include <stdint.h>

static int reportOIDNError(OIDNDevice device, const char *stage)
{
  const char *message = NULL;
  OIDNError error = oidnGetDeviceError(device, &message);
  if (error == OIDN_ERROR_NONE)
    return 0;

  fprintf(stderr, "OIDN %s failed (error %d): %s\n", stage, error,
          message != NULL ? message : "no error message");
  return 1;
}

static int denoiseImage(double *rgb, int width, int height)
{
  size_t pixelCount;
  size_t valueCount;
  float *input = NULL;
  float *output = NULL;
  OIDNDevice device = NULL;
  OIDNFilter filter = NULL;
  int result = EXIT_FAILURE;

  if (rgb == NULL || width <= 0 || height <= 0)
  {
    fprintf(stderr, "OIDN cannot denoise an invalid image\n");
    return EXIT_FAILURE;
  }

  if ((size_t)width > SIZE_MAX / (size_t)height)
  {
    fprintf(stderr, "OIDN image dimensions are too large\n");
    return EXIT_FAILURE;
  }
  pixelCount = (size_t)width * (size_t)height;
  if (pixelCount > SIZE_MAX / (3 * sizeof(float)))
  {
    fprintf(stderr, "OIDN image dimensions are too large\n");
    return EXIT_FAILURE;
  }
  valueCount = pixelCount * 3;

  input = (float *)malloc(valueCount * sizeof(float));
  output = (float *)malloc(valueCount * sizeof(float));
  if (input == NULL || output == NULL)
  {
    fprintf(stderr, "Unable to allocate OIDN image buffers\n");
    goto cleanup;
  }

  for (size_t i = 0; i < valueCount; i++)
    input[i] = (float)rgb[i];

  if (!oidnIsCPUDeviceSupported())
  {
    fprintf(stderr, "OIDN CPU device is not supported on this system\n");
    goto cleanup;
  }

  device = oidnNewDevice(OIDN_DEVICE_TYPE_CPU);
  if (device == NULL)
  {
    if (!reportOIDNError(NULL, "device creation"))
      fprintf(stderr, "OIDN device creation returned no device\n");
    goto cleanup;
  }
  if (reportOIDNError(device, "device creation"))
    goto cleanup;

  oidnCommitDevice(device);
  if (reportOIDNError(device, "device commit"))
    goto cleanup;

  filter = oidnNewFilter(device, "RT");
  if (filter == NULL)
  {
    if (!reportOIDNError(device, "filter creation"))
      fprintf(stderr, "OIDN filter creation returned no filter\n");
    goto cleanup;
  }
  if (reportOIDNError(device, "filter creation"))
    goto cleanup;

  oidnSetSharedFilterImage(filter, "color", input, OIDN_FORMAT_FLOAT3,
                           (size_t)width, (size_t)height, 0,
                           3 * sizeof(float), (size_t)width * 3 * sizeof(float));
  oidnSetSharedFilterImage(filter, "output", output, OIDN_FORMAT_FLOAT3,
                           (size_t)width, (size_t)height, 0,
                           3 * sizeof(float), (size_t)width * 3 * sizeof(float));
  oidnSetFilterBool(filter, "hdr", true);
  oidnCommitFilter(filter);
  if (reportOIDNError(device, "filter configuration"))
    goto cleanup;

  fprintf(stderr, "Denoising image with Intel Open Image Denoise...\n");
  oidnExecuteFilter(filter);
  if (reportOIDNError(device, "filter execution"))
    goto cleanup;

  for (size_t i = 0; i < valueCount; i++)
    rgb[i] = (double)output[i];
  result = EXIT_SUCCESS;

cleanup:
  if (filter != NULL)
    oidnReleaseFilter(filter);
  if (device != NULL)
    oidnReleaseDevice(device);
  free(input);
  free(output);
  return result;
}
#endif

const double eps = 1e-7;

// A couple of global structures and data: An object list, a light list, and the
// maximum recursion depth
struct object3D *object_list;
struct textureNode *texture_list;
unsigned long int NUM_RAYS;
int MAX_DEPTH;
double RRSurvivalProbability = 1;
double MIN_WAVELEN = 380;
double MAX_WAVELEN = 780;
struct image *spectrum_img = NULL;
struct colourRGB spectrumMean = {0, 0, 0};

#ifdef __DISPERSION
int DISPERSION_ON = 1;
#else
int DISPERSION_ON = 0;
#endif

#ifdef __USE_IS
int IS_ON = 1;
#else
int IS_ON = 0;
#endif
#ifdef __USE_ES
int ES_ON = 1;
#else
int ES_ON = 0;
#endif

//#include "scenes/buildScene.c" // Import scene definition
//  #include "100AccBenchmark.c"
// #include "dispersionTesting.c"
//#include "scenes/pumpkin.c"
//#include "scenes/test.c"

#ifdef __SCENE_FILE
  #include __SCENE_FILE
#endif

double sampleWavelength()
{
  double randomizer = drand48();
  return randomizer * (MAX_WAVELEN - MIN_WAVELEN) + MIN_WAVELEN;
}

int calculateSampledDispersionRGB(struct colourRGB *dispersionRGB, struct image *spectrum, double wavelen)
{
  if (spectrum == NULL)
  {
    return 0;
  }
  double u = (wavelen - MIN_WAVELEN) / (MAX_WAVELEN - MIN_WAVELEN);
  double v = 0.5;

  texMap(spectrum, u, v, &dispersionRGB->R, &dispersionRGB->G, &dispersionRGB->B);
  if (spectrumMean.R > 0)
    dispersionRGB->R /= spectrumMean.R;
  if (spectrumMean.G > 0)
    dispersionRGB->G /= spectrumMean.G;
  if (spectrumMean.B > 0)
    dispersionRGB->B /= spectrumMean.B;

  return 1;
}

void calculateSpectrumMean(struct image *spectrum)
{
  int numSamples = 10000;

  spectrumMean.R = 0;
  spectrumMean.G = 0;
  spectrumMean.B = 0;

  for (int i = 0; i < numSamples; i++)
  {
    double u = (i + 0.5) / numSamples;

    double R, G, B;

    texMap(spectrum, u, 0.5, &R, &G, &B);

    spectrumMean.R += R;
    spectrumMean.G += G;
    spectrumMean.B += B;
  }

  spectrumMean.R /= numSamples;
  spectrumMean.G /= numSamples;
  spectrumMean.B /= numSamples;
}

void getTriangleBounds(struct mesh *m, struct triangle *tri, double min[3], double max[3])
{
  struct point3D *V0 = &m->vertices[tri->vertexIndices[0]];
  struct point3D *V1 = &m->vertices[tri->vertexIndices[1]];
  struct point3D *V2 = &m->vertices[tri->vertexIndices[2]];

  min[0] = fmin(V0->px, fmin(V1->px, V2->px));
  min[1] = fmin(V0->py, fmin(V1->py, V2->py));
  min[2] = fmin(V0->pz, fmin(V1->pz, V2->pz));

  max[0] = fmax(V0->px, fmax(V1->px, V2->px));
  max[1] = fmax(V0->py, fmax(V1->py, V2->py));
  max[2] = fmax(V0->pz, fmax(V1->pz, V2->pz));
}

void getBoxBounds(struct object3D *obj, double min[3], double max[3])
{
  for (int i = 0; i < 3; i++)
  {
    min[i] = INFINITY;
    max[i] = -INFINITY;
  }

  bool isSphere = obj->intersect == sphereIntersect;
  bool isCylinder = obj->intersect == cylIntersect;
  bool isPlane = obj->intersect == planeIntersect;
  bool isPumpkin = obj->implicitFunction == pumpkinImplicit;
  bool isMesh = obj->meshData != NULL;
  struct point3D corners[8];

  for (int i = 0; i < 8; i++)
  {
    corners[i].px = (i % 2) ? 1 : -1;
    corners[i].py = ((i / 2) % 2) ? 1 : -1;
    if (isPlane)
    {
      corners[i].pz = 0;
    }
    else if (isSphere || isCylinder)
    {
      corners[i].pz = (i / 4) % 2 ? 1 : -1;
    }
    else if (isPumpkin)
    {
      corners[i].px = (i % 2) ? 1.56 : -1.56;
      corners[i].py = ((i / 2) % 2) ? 1.56 : -1.56;
      corners[i].pz = ((i / 4) % 2) ? 1 : -1;
    }
    else if (isMesh)
    {
      struct mesh *m = obj->meshData;
      corners[i].px = (i % 2) ? m->max[0] : m->min[0];
      corners[i].py = ((i / 2) % 2) ? m->max[1] : m->min[1];
      corners[i].pz = ((i / 4) % 2) ? m->max[2] : m->min[2];
    }
    corners[i].pw = 1;
    matVecMult(obj->T, &corners[i]);

    if (corners[i].px < min[0])
      min[0] = corners[i].px;
    if (corners[i].py < min[1])
      min[1] = corners[i].py;
    if (corners[i].pz < min[2])
      min[2] = corners[i].pz;
    if (corners[i].px > max[0])
      max[0] = corners[i].px;
    if (corners[i].py > max[1])
      max[1] = corners[i].py;
    if (corners[i].pz > max[2])
      max[2] = corners[i].pz;
  }
}

struct rtree *buildRTree(struct object3D *objs)
{
  struct rtree *tree = rtree_new();
  struct object3D *currObj = objs;

  // axis order: x, y, z
  while (currObj != NULL)
  {
    double min[3];
    double max[3];

    getBoxBounds(currObj, min, max);
    if (rtree_insert(tree, min, max, currObj) == false)
    {
      printf("unable to insert node: out of memory\n");
    }

    currObj = currObj->next;
  }
  return tree;
}

struct rtree *buildMeshTree(struct mesh *m)
{
  struct rtree *tree = rtree_new();

  int numTrig = m->numTriangles;
  for (int i = 0; i < numTrig; i++)
  {
    double min[3];
    double max[3];

    struct triangle *tri = &m->triangles[i];
    getTriangleBounds(m, &m->triangles[i], min, max);
    if (!rtree_insert(tree, min, max, tri))
    {
      rtree_free(tree);
      return NULL;
    }
  }

  return tree;
}

int rayBoxIntersection(struct ray3D *ray, double min[3], double max[3], double *enterLambda, double *exitLambda)
{
  double p0[3] = {ray->p0.px, ray->p0.py, ray->p0.pz};
  double dir[3] = {ray->d.px, ray->d.py, ray->d.pz};
  double enter = 0;
  double exit = INFINITY;
  for (int i = 0; i < 3; i++)
  {
    // parallel
    if (dir[i] == 0)
    {
      // origin not in box
      if (p0[i] < min[i] || p0[i] > max[i])
        return 0;
      continue;
    }

    double lambda1 = (min[i] - p0[i]) / dir[i];
    double lambda2 = (max[i] - p0[i]) / dir[i];

    double axisEnter = fmin(lambda1, lambda2);
    double axisExit = fmax(lambda1, lambda2);

    enter = fmax(enter, axisEnter);
    exit = fmin(exit, axisExit);

    // no overlap intersection interval
    if (enter > exit)
    {
      return 0;
    }
  }

  if (exit <= 0)
  {
    return 0;
  }
  *enterLambda = enter;
  *exitLambda = exit;
  return 1;
}

void testObjectIntersection(struct ray3D *ray, struct object3D *currObj, double *lambda, struct object3D **obj, struct point3D *p, struct point3D *n, double *a, double *b, double enterLambda, double exitLambda)
{
  if (currObj == NULL || (currObj->intersect == NULL && currObj->marchRay == NULL))
    return;

  struct ray3D transformedRay;
  struct point3D candidateP;
  struct point3D candidateN;

  double candidateLambda = -1.0;
  double candidateA = 0;
  double candidateB = 0;

  if (currObj->intersect != NULL)
  {
    rayTransform(ray, &transformedRay, currObj);
    currObj->intersect(
        currObj, &transformedRay,
        &candidateLambda,
        &candidateP, &candidateN,
        &candidateA, &candidateB);
  }
  else
  {
    currObj->marchRay(
        currObj, ray,
        &candidateLambda,
        &candidateP, &candidateN,
        &candidateA, &candidateB,
        enterLambda, exitLambda);
  }

  if (candidateLambda > 0 &&
      (*lambda < 0 || candidateLambda < *lambda))
  {
    *lambda = candidateLambda;
    *obj = currObj;
    *a = candidateA;
    *b = candidateB;

    ray->rayPos(ray, *lambda, p);
    normalTransform(&candidateN, n, currObj);
  }
}

void traverse_tree(struct node *n, struct ray3D *ray, double *lambda, struct object3D **hitObj, struct point3D *p, struct point3D *normal, double *a, double *b)
{
  if (n == NULL)
  {
    return;
  }

  int numNodes = get_node_count(n);
  // traverse through children
  for (int i = 0; i < numNodes; i++)
  {
    // if not intersection with the child, no need to check grandchildren
    double *min = get_node_min(n, i);
    double *max = get_node_max(n, i);

    double enterLambda, exitLambda;
    int intersected = rayBoxIntersection(ray, min, max, &enterLambda, &exitLambda);
    if (!intersected || (*lambda > 0 && enterLambda > *lambda))
    {
      continue;
    }

    // do ray obj intersection checks
    if (get_node_kind(n) == LEAF)
    {
      struct object3D *currObj = (struct object3D *)get_node_data(n, i);
      if (*lambda > 0)
      {
        exitLambda = fmin(exitLambda, *lambda);
      }
      testObjectIntersection(ray, currObj, lambda, hitObj, p, normal, a, b, enterLambda, exitLambda);
    }
    // traverse through child branches.
    else
    {
      struct node *child = get_child_node(n, i);
      traverse_tree(child, ray, lambda, hitObj, p, normal, a, b);
    }
  }
}

void traverseMeshTree(struct mesh *m, struct node *n, struct ray3D *ray, double *lambda, struct point3D *p, struct point3D *normal)
{
  if (n == NULL)
  {
    return;
  }

  int numNodes = get_node_count(n);
  // traverse through children
  for (int i = 0; i < numNodes; i++)
  {
    // if not intersection with the child, no need to check grandchildren
    double *min = get_node_min(n, i);
    double *max = get_node_max(n, i);

    double enterLambda, exitLambda;
    int intersected = rayBoxIntersection(ray, min, max, &enterLambda, &exitLambda);
    if (!intersected || (*lambda > 0 && enterLambda > *lambda))
    {
      continue;
    }

    // do ray obj intersection checks
    if (get_node_kind(n) == LEAF)
    {
      struct triangle *tri =
          (struct triangle *)get_node_data(n, i);

      double currLambda = -1;
      struct point3D currP;
      struct point3D currN;

      triangleIntersect(m, tri, ray, &currLambda, &currP, &currN);

      // get closest intersection
      if (currLambda > 0 &&
          (*lambda < 0 || currLambda < *lambda))
      {
        *lambda = currLambda;
        *p = currP;
        *normal = currN;
      }
    }
    // traverse through child branches.
    else
    {
      struct node *child = get_child_node(n, i);
      traverseMeshTree(m, child, ray, lambda, p, normal);
    }
  }
}

double getRefractiveIndex(struct object3D *obj, double wavelen)
{
  double w = wavelen / 1000;

  return obj->r_index + obj->dispersion_coef * (1 / (w * w) - 1 / (0.55 * 0.55));
}

double getCurrRefractiveIndex(struct mediumStack *stack, double wavelen)
{
  if (stack->count == 0)
  {
    return 1.003;
  }
  else
  {
    return getRefractiveIndex(stack->objects[stack->count - 1], wavelen);
  }
}

void pushMedium(struct mediumStack *stack, struct object3D *obj)
{
  if (stack->count >= MAX_NESTED_OBJ)
  {
    fprintf(stderr, "exceeded max nested layers\n");
    return;
  }

  stack->objects[stack->count] = obj;
  stack->count++;
}

int getObjIndex(struct mediumStack *stack, struct object3D *obj)
{
  for (int i = 0; i < stack->count; i++)
  {
    if (obj == stack->objects[i])
    {
      return i;
    }
  }
  return -1;
}

void removeMedium(struct mediumStack *stack, int index)
{
  if (index < 0 || index >= stack->count)
    return;

  for (int i = index; i < stack->count - 1; i++)
    stack->objects[i] = stack->objects[i + 1];

  stack->count--;
}

struct point3D findMirrorDir(struct point3D *n, struct point3D *dir, int towardsSurface)
{
  struct point3D mirrorDir;
  double dotProd = dot(n, dir);
  mirrorDir.px = 2 * dotProd * n->px - dir->px;
  mirrorDir.py = 2 * dotProd * n->py - dir->py;
  mirrorDir.pz = 2 * dotProd * n->pz - dir->pz;
  // vector pw = 0; pt pw = 1
  mirrorDir.pw = 0;

  if (towardsSurface)
  {
    mirrorDir.px = -mirrorDir.px;
    mirrorDir.py = -mirrorDir.py;
    mirrorDir.pz = -mirrorDir.pz;
  }

  normalize(&mirrorDir);
  return mirrorDir;
}

void findFirstHit(struct rtree *tree, struct ray3D *ray, double *lambda, struct object3D *Os, struct object3D **obj, struct point3D *p, struct point3D *n, double *a, double *b)
{
  // Find the closest intersection between the ray and any objects in the scene.
  // Inputs:
  //   *ray    -  A pointer to the ray being traced
  //   *Os     -  'Object source' is a pointer toward the object from which the ray originates. It is used for reflected or refracted rays
  //              so that you can check for and ignore self-intersections as needed. It is NULL for rays originating at the center of
  //              projection
  // Outputs:
  //   *lambda -  A pointer toward a double variable 'lambda' used to return the lambda at the intersection point
  //   **obj   -  A pointer toward an (object3D *) variable so you can return a pointer to the object that has the closest intersection with
  //              this ray (this is required so you can do the shading)
  //   *p      -  A pointer to a 3D point structure so you can store the coordinates of the intersection point
  //   *n      -  A pointer to a 3D point structure so you can return the normal at the intersection point
  //   *a, *b  -  Pointers toward double variables so you can return the texture coordinates a,b at the intersection point

  /////////////////////////////////////////////////////////////
  // TO DO: Implement this function. See the notes for
  // reference of what to do in here
  /////////////////////////////////////////////////////////////
  *lambda = -1.0;
  *obj = NULL;

  struct node *root = get_rtree_root(tree);
  traverse_tree(root, ray, lambda, obj, p, n, a, b);
}

void constructConvMat(struct point3D *n, double convMat[4][4])
{
  // Construct orthonormal basis
  struct point3D w = *n;
  struct point3D up = {0, 1, 0, 0};

  normalize(&w);
  w.pw = 0;

  // Avoid parallel up and w vectors
  if (fabs(dot(&up, &w)) >= 0.999)
  {
    up.px = 1;
    up.py = 0;
    up.pz = 0;
  }

  struct point3D *u = cross(&up, &w);
  normalize(u);
  struct point3D *v = cross(&w, u);
  normalize(v);

  // Construct Mat
  memset(convMat, 0, 16 * sizeof(double));
  convMat[3][3] = 1;

  convMat[0][0] = u->px;
  convMat[1][0] = u->py;
  convMat[2][0] = u->pz;

  convMat[0][1] = v->px;
  convMat[1][1] = v->py;
  convMat[2][1] = v->pz;

  convMat[0][2] = w.px;
  convMat[1][2] = w.py;
  convMat[2][2] = w.pz;

  free(u);
  free(v);
}

void hemisphereSampleDir(struct point3D *n, struct point3D *d)
{
  if (IS_ON)
  {
    double u1 = drand48();
    double u2 = drand48();

    double r = sqrt(u1);
    double theta = 2 * PI * u2;

    d->px = r * cos(theta);
    d->py = r * sin(theta);
    double x = d->px;
    double y = d->py;
    d->pz = sqrt(1 - x * x - y * y);
    d->pw = 0;

    double convMat[4][4];
    constructConvMat(n, convMat);
    matVecMult(convMat, d);
    normalize(d);
  }
  else
  {
    struct object3D *unitSphere = newSphere(1, 0, 0, 0, 0, 0, 0, 1, 0);
    struct point3D sampleDir;
    unitSphere->randomPoint(unitSphere, &sampleDir.px, &sampleDir.py, &sampleDir.pz);

    if (dot(n, &sampleDir) < 0)
    {
      sampleDir.px = -sampleDir.px;
      sampleDir.py = -sampleDir.py;
      sampleDir.pz = -sampleDir.pz;
    }
    sampleDir.pw = 0;

    normalize(&sampleDir);
    *d = sampleDir;
    free(unitSphere);
  }
}

double fresnelRefractionWeight(double cosi, double n1, double n2)
{
  cosi = fmax(0.0, fmin(1.0, fabs(cosi)));
  double eta = n1 / n2;
  double sin2t = eta * eta * (1.0 - cosi * cosi);

  // Total internal reflection
  if (sin2t >= 1.0)
  {
    return 0.0;
  }

  double cost = sqrt(fmax(0.0, 1.0 - sin2t));

  double Rs = (n1 * cosi - n2 * cost) / (n1 * cosi + n2 * cost);
  double Rp = (n1 * cost - n2 * cosi) / (n1 * cost + n2 * cosi);

  double F = (Rs * Rs + Rp * Rp) / 2;

  return 1 - F;
}

double gaussianSample(double sigma)
{
  double u1 = 1.0 - drand48();
  double u2 = drand48();

  return sqrt(-2.0 * log(u1)) * cos(2.0 * PI * u2) * sigma;
}

struct point3D sampleDiffuseReflectionDir(struct point3D *mirrorDir, struct point3D *normal, double sigma)
{
  struct point3D perturbedDir = *mirrorDir;

  do
  {
    perturbedDir = *mirrorDir;

    perturbedDir.px += gaussianSample(sigma);
    perturbedDir.py += gaussianSample(sigma);
    perturbedDir.pz += gaussianSample(sigma);

    perturbedDir.pw = 0;
  } while (dot(normal, &perturbedDir) <= 0);

  normalize(&perturbedDir);
  return perturbedDir;
}

struct object3D *sampleLS(struct object3D *lst)
{
  struct object3D *currLS = lst;
  struct object3D *lastLS = currLS;
  double randomizer = drand48();
  double accV = 0;
  while (currLS != NULL)
  {
    if (!currLS->isLightSource)
    {
      currLS = currLS->next;
      continue;
    }

    accV += currLS->LSweight;
    if (accV >= randomizer)
    {
      return currLS;
    }
    lastLS = currLS;
    currLS = currLS->next;
  }
  return lastLS;
}

void PathTrace(struct rtree *tree, struct ray3D *ray, int depth, struct colourRGB *col, struct object3D *Os, int CEL, struct mediumStack *stack, struct object3D *explicitLS, double wavelen)
{
  // Trace one light path through the scene.
  //
  // Parameters:
  //   *ray   -  A pointer to the ray being traced
  //   depth  -  Current recursion depth for recursive raytracing
  //   *col   - Pointer to an RGB colour structure so you can return the object colour
  //            at the intersection point of this ray with the closest scene object.
  //   *Os    - 'Object source' is a pointer to the object from which the ray
  //            originates so you can discard self-intersections due to numerical
  //            errors. NULL for rays originating from the center of projection.

  double lambda;          // Lambda at intersection
  double a, b;            // Texture coordinates
  struct object3D *obj;   // Pointer to object at intersection
  struct point3D p;       // Intersection point
  struct point3D n;       // Normal at intersection
  double R, G, B;         // Handy in case you need to keep track of some RGB colour value
  double dice;            // Handy to keep a random value
  struct ray3D *next_ray; // For the new ray to be used in recursive calls

  if (depth > MAX_DEPTH) // Max recursion depth reached. Return black (no light coming into pixel from this path).
  {
    col->R = ray->Ir; // These are accumulators, initialized at 0. Whenever we find a source of light these
    col->G = ray->Ig; // get incremented accordingly. At the end of the recursion, we return whatever light
    col->B = ray->Ib; // we accumulated into these three values.
    return;
  }

  ///////////////////////////////////////////////////////
  // TO DO: Complete this function. Refer to the notes
  // if you are unsure what to do here.
  ///////////////////////////////////////////////////////

  findFirstHit(tree, ray, &lambda, Os, &obj,
               &p, &n, &a, &b);

  // Case 1: Ray misses all objects
  if (lambda <= 0 || obj == NULL)
  {
    col->R = ray->Ir;
    col->G = ray->Ig;
    col->B = ray->Ib;
    return;
  }

  // Case 2: Ray hits a light source
  struct colourRGB dispersionRGB = {1, 1, 1};

  if (depth == 1 && DISPERSION_ON)
  {
    wavelen = sampleWavelength();
    if (calculateSampledDispersionRGB(&dispersionRGB, spectrum_img, wavelen))
    {
      ray->R *= dispersionRGB.R;
      ray->G *= dispersionRGB.G;
      ray->B *= dispersionRGB.B;
    }
  }

  if (obj->isLightSource)
  {
    if (explicitLS == NULL || obj != explicitLS)
    {
      ray->Ir += ray->R * obj->col.R;
      ray->Ig += ray->G * obj->col.G;
      ray->Ib += ray->B * obj->col.B;
    }

    col->R = ray->Ir;
    col->G = ray->Ig;
    col->B = ray->Ib;
    return;
  }

  // Case 3: Continue
  double survivalRandomizer = drand48();
  if (survivalRandomizer > RRSurvivalProbability)
  {
    col->R = ray->Ir;
    col->G = ray->Ig;
    col->B = ray->Ib;
    return;
  }

  struct point3D diffuseNormal = n;
  if (dot(&ray->d, &n) > 0)
  {
    diffuseNormal.px = -diffuseNormal.px;
    diffuseNormal.py = -diffuseNormal.py;
    diffuseNormal.pz = -diffuseNormal.pz;
  }

  struct point3D newDir;
  struct mediumStack new_stack = *stack;
  rayPosition(ray, lambda, &p);
  double w = 1 / RRSurvivalProbability;
  double pctRandomizer = drand48();

  struct object3D *nextExpLS = NULL;

  // diffuse
  if (pctRandomizer < obj->diffPct)
  {
    // NOTE: Use the normalized BRDF for efficiency
    hemisphereSampleDir(&diffuseNormal, &newDir);
    double uniformW = w;
    if (!IS_ON)
    {
      w *= dot(&diffuseNormal, &newDir) * 2;
    }
    if (ES_ON && depth < MAX_DEPTH)
    {
      struct object3D *sampledLS = sampleLS(object_list);

      double x, y, z;
      sampledLS->randomPoint(sampledLS, &x, &y, &z);
      struct point3D explicitDir = {x, y, z, 1};
      subVectors(&p, &explicitDir);
      explicitDir.pw = 0;

      struct point3D normalizedExpD = explicitDir;
      normalize(&normalizedExpD);
      struct point3D newOrigin = p;
      newOrigin.px += normalizedExpD.px * eps;
      newOrigin.py += normalizedExpD.py * eps;
      newOrigin.pz += normalizedExpD.pz * eps;

      struct ray3D *explicitRay = newRay(&newOrigin, &explicitDir);
      struct point3D newInt, newN;
      double a, b, explicitLambda;
      struct object3D *explicitHitObj = NULL;
      findFirstHit(tree, explicitRay, &explicitLambda, obj, &explicitHitObj, &newInt, &newN, &a, &b);

      double d = length(&explicitDir);
      if (explicitHitObj == sampledLS && fabs(explicitLambda - (1 - eps / d)) < eps)
      {
        struct point3D minusExplicitDir = {-normalizedExpD.px, -normalizedExpD.py, -normalizedExpD.pz, 0};
        if (sampledLS->getArea == NULL)
        {
          fprintf(stdout, "Light source shape not permitted\n");
          return;
        }
        double LSArea = sampledLS->getArea(sampledLS);

        double cosSurface = fmax(0, dot(&diffuseNormal, &normalizedExpD));
        double cosLight = sampledLS->frontAndBack ? fabs(dot(&newN, &minusExplicitDir)) : fmax(0, dot(&newN, &minusExplicitDir));

        double explicitW = fmin(1, LSArea * cosSurface * cosLight / (d * d));

        ray->Ir += ray->R * obj->col.R * sampledLS->col.R * explicitW * uniformW;
        ray->Ig += ray->G * obj->col.G * sampledLS->col.G * explicitW * uniformW;
        ray->Ib += ray->B * obj->col.B * sampledLS->col.B * explicitW * uniformW;

        nextExpLS = sampledLS;
      }
      free(explicitRay);
    }
  }
  // reflect or refract
  else
  {
    double reflectionW = 1;
    struct point3D incidentDir = ray->d;

    // refract
    if (pctRandomizer < obj->diffPct + obj->tranPct)
    {
      reflectionW = 0;
      struct point3D refractNormal = n;
      double cosi = dot(&incidentDir, &refractNormal);
      double n1, n2;
      int isLeaving = 0;
      if (cosi > 0)
      // leaving the object
      {
        isLeaving = 1;
        int currIndex = getObjIndex(&new_stack, obj);
        if (currIndex < 0)
        {
          int isPumpkin = obj->implicitFunction == &pumpkinImplicit ? 0 : 1;
          /*fprintf(stderr, "Pumpkin Intersection\n");
          fprintf(stderr, "medium stack state invalid\n");*/
          return;
        }
        removeMedium(&new_stack, currIndex);
        n1 = getRefractiveIndex(obj, wavelen);
        n2 = getCurrRefractiveIndex(&new_stack, wavelen);
        refractNormal.px = -refractNormal.px;
        refractNormal.py = -refractNormal.py;
        refractNormal.pz = -refractNormal.pz;
      }
      // entering
      else
      {
        n1 = getCurrRefractiveIndex(stack, wavelen);
        pushMedium(&new_stack, obj);
        n2 = getRefractiveIndex(obj, wavelen);
        cosi = -cosi;
      }

      double fresnelRefractP = fresnelRefractionWeight(cosi, n1, n2);
      if (drand48() > fresnelRefractP)
      {
        reflectionW = 1;
        new_stack = *stack;
      }
      else
      {
        double eta = n1 / n2;
        double sin2t = eta * eta * (1 - cosi * cosi);

        // refractive ray
        if (sin2t <= 1)
        {
          double normal_factor = eta * cosi - sqrt(1 - sin2t);
          newDir.px = eta * incidentDir.px +
                      normal_factor * refractNormal.px;
          newDir.py = eta * incidentDir.py +
                      normal_factor * refractNormal.py;
          newDir.pz = eta * incidentDir.pz +
                      normal_factor * refractNormal.pz;
          newDir.pw = 0;
          normalize(&newDir);
        }
        // TIR
        else
        {
          new_stack = *stack;
          reflectionW = 1;
        }
      }
    }
    if (reflectionW > 0)
    {
      // create the reflected ray
      struct point3D reflectionNormal = n;

      // if normal is not pointing opposite to the incident ray, reverse
      if (dot(&incidentDir, &reflectionNormal) > 0)
      {
        reflectionNormal.px *= -1;
        reflectionNormal.py *= -1;
        reflectionNormal.pz *= -1;
      }

      newDir = findMirrorDir(&reflectionNormal, &incidentDir, 1);
      if (obj->refl_sig > 0)
      {
        newDir = sampleDiffuseReflectionDir(&newDir, &reflectionNormal, obj->refl_sig);
      }
      normalize(&newDir);
    }
  }

  struct point3D newOrigin = p;

  double side = dot(&newDir, &n) >= 0 ? 1.0 : -1.0;

  newOrigin.px += eps * side * n.px;
  newOrigin.py += eps * side * n.py;
  newOrigin.pz += eps * side * n.pz;
  newOrigin.pw = 1;

  struct ray3D *new_r = newRay(&newOrigin, &newDir);

  new_r->R = ray->R * obj->col.R * w;
  new_r->G = ray->G * obj->col.G * w;
  new_r->B = ray->B * obj->col.B * w;
  new_r->Ir = ray->Ir;
  new_r->Ig = ray->Ig;
  new_r->Ib = ray->Ib;

  PathTrace(tree, new_r, depth + 1, col, obj, 1, &new_stack, nextExpLS, wavelen);

  free(new_r);
}

int main(int argc, char *argv[])
{
  // Main function for the path tracer. Parses input parameters,
  // sets up the initial blank image, and calls the functions
  // that set up the scene and do the raytracing.
  struct image *im;       // Will hold the final image
  struct view *cam;       // Camera and view for this scene
  int sx;                 // Size of the  image
  int num_samples;        // Number of samples to use per pixel
  char output_name[1024]; // Name of the output file for the .ppm image file
  struct point3D e;       // Camera view parameters 'e', 'g', and 'up'
  struct point3D g;
  struct point3D up;
  double du, dv;        // Increase along u and v directions for pixel coordinates
  struct point3D pc, d; // Point structures to keep the coordinates of a pixel and
                        // the direction or a ray
  struct ray3D *ray;    // Structure to keep the ray from e to a pixel
  struct colourRGB col; // Return colour for pixels
  int i, j, k;          // Counters for pixel coordinates and samples
  double *rgbIm;        // Image is now double precision floating point since we
                        // will be accumulating brightness differences with a
                        // wide dynamic range
  struct object3D *obj; // Will need this to process lightsource weights
  double *wght;         // Holds weights for each pixel - to provide log response
  double pct, wt;

  time_t t1, t2;
  FILE *f;

  if (argc < 5)
  {
    fprintf(stderr, "PathTracer: Can not parse input parameters\n");
    fprintf(stderr, "USAGE: PathTracer size rec_depth num_samples output_name\n");
    fprintf(stderr, "   size = Image size (both along x and y)\n");
    fprintf(stderr, "   rec_depth = Recursion depth\n");
    fprintf(stderr, "   num_samples = Number of samples per pixel\n");
    fprintf(stderr, "   output_name = Name of the output file, e.g. MyRender.ppm\n");
    exit(0);
  }
  sx = atoi(argv[1]);
  MAX_DEPTH = atoi(argv[2]);
  num_samples = atoi(argv[3]);
  strcpy(&output_name[0], argv[4]);

  fprintf(stderr, "Rendering image at %d x %d\n", sx, sx);
  fprintf(stderr, "Recursion depth = %d\n", MAX_DEPTH);
  fprintf(stderr, "NUmber of samples = %d\n", num_samples);
  fprintf(stderr, "Output file name: %s\n", output_name);

  object_list = NULL;
  texture_list = NULL;

  // Allocate memory for the new image
  im = newImage(sx, sx);
  wght = (double *)calloc(sx * sx, sizeof(double));
  if (!im || !wght)
  {
    fprintf(stderr, "Unable to allocate memory for image\n");
    exit(0);
  }
  else
    rgbIm = (double *)im->rgbdata;
  for (i = 0; i < sx * sx; i++)
    *(wght + i) = 1.0;

  buildScene(); // Create a scene.

  // build rtree
  struct rtree *tree = buildRTree(object_list);

  // Mind the homogeneous coordinate w of all vectors below. DO NOT
  // forget to set it to 1, or you'll get junk out of the
  // geometric transformations later on.

  // Camera center
  e.px = 0;
  e.py = 0;
  e.pz = -15;
  e.pw = 1;

  // To define the gaze vector, we choose a point 'pc' in the scene that
  // the camera is looking at, and do the vector subtraction pc-e.
  // Here we set up the camera to be looking at the origin.
  g.px = 0 - e.px;
  g.py = 0 - e.py;
  g.pz = 0 - e.pz;
  g.pw = 1;
  // In this case, the camera is looking along the world Z axis, so
  // vector w should end up being [0, 0, -1]

  // Define the 'up' vector to be the Y axis
  up.px = 0;
  up.py = 1;
  up.pz = 0;
  up.pw = 1;

  // Set up view with given the above vectors, a 4x4 window,
  // and a focal length of -1 (why? where is the image plane?)
  // Note that the top-left corner of the window is at (-2, 2)
  // in camera coordinates.
  cam = setupView(&e, &g, &up, -3, -2, 2, 4);

  if (cam == NULL)
  {
    fprintf(stderr, "Unable to set up the view and camera parameters. Our of memory!\n");
    cleanup(object_list, texture_list);
    deleteImage(im);
    exit(0);
  }

  du = cam->wsize / (sx - 1);  // du and dv. In the notes in terms of wl and wr, wt and wb,
  dv = -cam->wsize / (sx - 1); // here we use wl, wt, and wsize. du=dv since the image is
                               // and dv is negative since y increases downward in pixel
                               // coordinates and upward in camera coordinates.

  fprintf(stderr, "View parameters:\n");
  fprintf(stderr, "Left=%f, Top=%f, Width=%f, f=%f\n", cam->wl, cam->wt, cam->wsize, cam->f);
  fprintf(stderr, "Camera to world conversion matrix (make sure it makes sense!):\n");
  printmatrix(cam->C2W);
  fprintf(stderr, "World to camera conversion matrix:\n");
  printmatrix(cam->W2C);
  fprintf(stderr, "\n");

  // Update light source weights - will give you weights for each light source that add up to 1
  obj = object_list;
  pct = 0;
  while (obj != NULL)
  {
    if (obj->isLightSource)
      pct += obj->LSweight;
    obj = obj->next;
  }
  obj = object_list;
  while (obj != NULL)
  {
    if (obj->isLightSource)
    {
      obj->LSweight /= pct;
    }
    obj = obj->next;
  }
  fprintf(stderr, "\n");

  NUM_RAYS = 0;

  t1 = time(NULL);

  spectrum_img = readPPMimage("assets/rainbow.ppm");
  if (spectrum_img == NULL)
  {
    fprintf(stderr, "Unable to load spectrum image\n");
    exit(1);
  }
  calculateSpectrumMean(spectrum_img);

  fprintf(stderr, "Rendering pass... ");
  for (k = 0; k < num_samples; k++)
  {
    fprintf(stderr, "%d/%d, ", k, num_samples);
#pragma omp parallel for schedule(dynamic, 1) private(i, j, pc, wt, ray, col, d)
    for (j = 0; j < sx; j++) // For each of the pixels in the image
    {
      for (i = 0; i < sx; i++)
      {
        // Random sample within the pixel's area
        pc.px = (cam->wl + ((i + (drand48() - .5)) * du));
        pc.py = (cam->wt + ((j + (drand48() - .5)) * dv));
        pc.pz = cam->f;
        pc.pw = 1;

        // Convert image plane sample coordinates to world coordinates
        matVecMult(cam->C2W, &pc);

        // Now compute the ray direction
        memcpy(&d, &pc, sizeof(struct point3D));
        subVectors(&cam->e, &d); // Direction is d=pc-e
        normalize(&d);
        d.pw = 0;

        // Create a ray and do the raytracing for this pixel.
        ray = newRay(&pc, &d);

        if (ray != NULL)
        {
          wt = *(wght + i + (j * sx));
          struct mediumStack medium_stack;
          medium_stack.count = 0;
          PathTrace(tree, ray, 1, &col, NULL, 1, &medium_stack, NULL, 550);
          (*(rgbIm + ((i + (j * sx)) * 3) + 0)) += col.R * pow(2, -log(wt));
          (*(rgbIm + ((i + (j * sx)) * 3) + 1)) += col.G * pow(2, -log(wt));
          (*(rgbIm + ((i + (j * sx)) * 3) + 2)) += col.B * pow(2, -log(wt));
          wt += col.R;
          wt += col.G;
          wt += col.B;
          *(wght + i + (j * sx)) = wt;
          free(ray);
        }
      } // end for i
    } // end for j
    if (k % 25 == 0)
      dataOutput(rgbIm, sx, &output_name[0]); // Update output image every 25 passes
  } // End for k
  t2 = time(NULL);

  fprintf(stderr, "\nDone!\n");

#ifdef __USE_OIDN
  if (denoiseImage(rgbIm, sx, sx) != EXIT_SUCCESS)
  {
    cleanup(object_list, texture_list);
    deleteImage(im);
    free(cam);
    free(wght);
    rtree_free(tree);
    return EXIT_FAILURE;
  }
#endif

  dataOutput(rgbIm, sx, &output_name[0]);

  fprintf(stderr, "Total number of rays created: %ld\n", NUM_RAYS);
  fprintf(stderr, "Rays per second: %f\n", (double)NUM_RAYS / (double)difftime(t2, t1));

  // Exit section. Clean up and return.
  cleanup(object_list, texture_list); // Object and texture lists
  deleteImage(im);                    // Rendered image
  free(cam);                          // camera view
  free(wght);

  rtree_free(tree);
  exit(0);
}