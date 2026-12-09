/*
   CSC D18 - Path Tracer

   Utilities for the Path Tracer.

   Derived from the Ray Tracer code. You should already be familiar
   with most of what is here.

   Last updated: Aug. 2017  -  F.J.E.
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

#include "utils_path.h"

int MAX_IMPLICIT_STEPS = 10000;

// A useful 4x4 identity matrix which can be used at any point to
// initialize or reset object transformations
double eye4x4[4][4] = {{1.0, 0.0, 0.0, 0.0},
                       {0.0, 1.0, 0.0, 0.0},
                       {0.0, 0.0, 1.0, 0.0},
                       {0.0, 0.0, 0.0, 1.0}};

/////////////////////////////////////////////
// Primitive data structure section
/////////////////////////////////////////////
struct point3D *newPoint(double px, double py, double pz)
{
  // Allocate a new point structure, initialize it to
  // the specified coordinates, and return a pointer
  // to it.

  struct point3D *pt = (struct point3D *)calloc(1, sizeof(struct point3D));
  if (!pt)
    fprintf(stderr, "Out of memory allocating point structure!\n");
  else
  {
    pt->px = px;
    pt->py = py;
    pt->pz = pz;
    pt->pw = 1.0;
  }
  return (pt);
}

/////////////////////////////////////////////
// Ray and normal transforms
/////////////////////////////////////////////
void rayTransform(struct ray3D *ray_orig, struct ray3D *ray_transformed, struct object3D *obj)
{
  // Transforms a ray using the inverse transform for the specified object. This is so that we can
  // use the intersection test for the canonical object. Note that this has to be done carefully!

  ///////////////////////////////////////////
  // TO DO: Complete this function
  ///////////////////////////////////////////
  *ray_transformed = *ray_orig;
  ray_transformed->p0.pw = 1;
  ray_transformed->d.pw = 0;
  matVecMult(obj->Tinv, &ray_transformed->p0);
  matVecMult(obj->Tinv, &ray_transformed->d);
  ray_transformed->rayPos = &rayPosition;
}

void normalTransform(struct point3D *n_orig, struct point3D *n_transformed, struct object3D *obj)
{
  // Computes the normal at an affinely transformed point given the original normal and the
  // object's inverse transformation. From the notes:
  // n_transformed=A^-T*n normalized.

  ///////////////////////////////////////////
  // TO DO: Complete this function
  ///////////////////////////////////////////
  n_transformed->px = obj->Tinv[0][0] * n_orig->px +
                      obj->Tinv[1][0] * n_orig->py +
                      obj->Tinv[2][0] * n_orig->pz;
  n_transformed->py = obj->Tinv[0][1] * n_orig->px +
                      obj->Tinv[1][1] * n_orig->py +
                      obj->Tinv[2][1] * n_orig->pz;
  n_transformed->pz = obj->Tinv[0][2] * n_orig->px +
                      obj->Tinv[1][2] * n_orig->py +
                      obj->Tinv[2][2] * n_orig->pz;
  n_transformed->pw = 0;
  normalize(n_transformed);
}

/////////////////////////////////////////////
// Object management section
/////////////////////////////////////////////
void insertObject(struct object3D *o, struct object3D **list)
{
  if (o == NULL)
    return;
  // Inserts an object into the object list.
  if (*(list) == NULL)
  {
    *(list) = o;
    (*(list))->next = NULL;
  }
  else
  {
    o->next = (*(list))->next;
    (*(list))->next = o;
  }
}

struct object3D *newPlane(double diffPct, double reflPct, double tranPct, double r, double g, double b, double refl_sig, double r_index, double dispersion_coef)
{
  // Intialize a new plane with the specified parameters:
  // diffPct, reflPct, tranPct - specify the amount of diffuse, reflective, and
  //   refracting properties of the material. They *must* sum to 1.0
  // r, g, b, - Colour for this plane
  // refl_sig - Determines the amount of spread for reflection directions. If zero
  //   rays are reflected only along the perfect reflection direction, if non-zero,
  //   the perfect reflection direction is bent a bit (the amount is drawn from a
  //   zero-mean Gaussian distribution with sigma refl_sig). This makes the reflection
  //   component less sharp, and makes the material look more 'matte'
  // r_index - Refraction index for the refraction component.
  //
  // The plane is defined by the following vertices (CCW)
  // (1,1,0), (-1,1,0), (-1,-1,0), (1,-1,0)
  // With normal vector (0,0,1) (i.e. parallel to the XY plane)

  struct object3D *plane = (struct object3D *)calloc(1, sizeof(struct object3D));

  if (!plane)
    fprintf(stderr, "Unable to allocate new plane, out of memory!\n");
  else
  {
    plane->diffPct = diffPct;
    plane->reflPct = reflPct;
    plane->tranPct = tranPct;
    plane->col.R = r;
    plane->col.G = g;
    plane->col.B = b;
    plane->refl_sig = refl_sig;
    plane->r_index = r_index;
    plane->intersect = &planeIntersect;
    plane->getArea = &planeArea;
    plane->surfaceCoords = &planeCoordinates;
    plane->randomPoint = &planeSample;
    plane->texImg = NULL;
    plane->normalMap = NULL;
    memcpy(&plane->T[0][0], &eye4x4[0][0], 16 * sizeof(double));
    memcpy(&plane->Tinv[0][0], &eye4x4[0][0], 16 * sizeof(double));
    plane->textureMap = &texMap;
    plane->frontAndBack = 1;
    plane->normalMapped = 0;
    plane->isCSG = 0;
    plane->isLightSource = 0;
    plane->LSweight = 1.0;
    plane->CSGnext = NULL;
    plane->next = NULL;
    plane->dispersion_coef = dispersion_coef;
    plane->marchRay = &marchRay;
    plane->implicitFunction = &planeImplicit;
    plane->implicitGradient = &planeGradient;
  }
  return (plane);
}

struct object3D *newSphere(double diffPct, double reflPct, double tranPct, double r, double g, double b, double refl_sig, double r_index, double dispersion_coef)
{
  // Intialize a new sphere with the specified parameters. The parameters have the same meaning
  // as for planes, so have a look above at the newPlane() function comments.
  //
  // This is assumed to represent a unit sphere centered at the origin.

  struct object3D *sphere = (struct object3D *)calloc(1, sizeof(struct object3D));

  if (!sphere)
    fprintf(stderr, "Unable to allocate new sphere, out of memory!\n");
  else
  {
    sphere->diffPct = diffPct;
    sphere->reflPct = reflPct;
    sphere->tranPct = tranPct;
    sphere->col.R = r;
    sphere->col.G = g;
    sphere->col.B = b;
    sphere->refl_sig = refl_sig;
    sphere->r_index = r_index;
    sphere->intersect = &sphereIntersect;
    sphere->getArea = &sphereArea;
    sphere->surfaceCoords = &sphereCoordinates;
    sphere->randomPoint = &sphereSample;
    sphere->texImg = NULL;
    sphere->normalMap = NULL;
    memcpy(&sphere->T[0][0], &eye4x4[0][0], 16 * sizeof(double));
    memcpy(&sphere->Tinv[0][0], &eye4x4[0][0], 16 * sizeof(double));
    sphere->textureMap = &texMap;
    sphere->frontAndBack = 0;
    sphere->normalMapped = 0;
    sphere->isCSG = 0;
    sphere->isLightSource = 0;
    sphere->LSweight = 1.0;
    sphere->CSGnext = NULL;
    sphere->next = NULL;
    sphere->dispersion_coef = dispersion_coef;
    sphere->marchRay = &marchRay;
    sphere->implicitFunction = &sphereImplicit;
    sphere->implicitGradient = &sphereGradient;
  }
  return (sphere);
}

struct object3D *newCyl(double diffPct, double reflPct, double tranPct, double r, double g, double b, double refl_sig, double r_index, double dispersion_coef)
{
  ///////////////////////////////////////////////////////////////////////////////////////
  // TO DO:
  //	Complete the code to create and initialize a new cylinder object.
  ///////////////////////////////////////////////////////////////////////////////////////
  struct object3D *cyl = (struct object3D *)calloc(1, sizeof(struct object3D));

  if (!cyl)
    fprintf(stderr, "Unable to allocate new cyl, out of memory!\n");
  else
  {
    cyl->diffPct = diffPct;
    cyl->reflPct = reflPct;
    cyl->tranPct = tranPct;
    cyl->col.R = r;
    cyl->col.G = g;
    cyl->col.B = b;
    cyl->refl_sig = refl_sig;
    cyl->r_index = r_index;
    cyl->intersect = &cylIntersect;
    cyl->getArea = &cylArea;
    cyl->surfaceCoords = &cylCoordinates;
    cyl->randomPoint = &cylSample;
    cyl->texImg = NULL;
    cyl->normalMap = NULL;
    memcpy(&cyl->T[0][0], &eye4x4[0][0], 16 * sizeof(double));
    memcpy(&cyl->Tinv[0][0], &eye4x4[0][0], 16 * sizeof(double));
    cyl->textureMap = &texMap;
    cyl->frontAndBack = 0;
    cyl->normalMapped = 0;
    cyl->isCSG = 0;
    cyl->isLightSource = 0;
    cyl->LSweight = 1.0;
    cyl->CSGnext = NULL;
    cyl->next = NULL;
    cyl->dispersion_coef = dispersion_coef;
    cyl->marchRay = &marchRay;
    cyl->implicitFunction = &cylinderImplicit;
    cyl->implicitGradient = &cylinderGradient;
  }
  return (cyl);
}

struct object3D *newPumpkin(double diffPct, double reflPct, double tranPct, double r, double g, double b, double refl_sig, double r_index, double dispersion_coef)
{
  ///////////////////////////////////////////////////////////////////////////////////////
  // TO DO:
  //	Complete the code to create and initialize a new pumpkin object.
  ///////////////////////////////////////////////////////////////////////////////////////
  struct object3D *pumpkin = (struct object3D *)calloc(1, sizeof(struct object3D));

  if (!pumpkin)
    fprintf(stderr, "Unable to allocate new pumpkin, out of memory!\n");
  else
  {
    pumpkin->diffPct = diffPct;
    pumpkin->reflPct = reflPct;
    pumpkin->tranPct = tranPct;
    pumpkin->col.R = r;
    pumpkin->col.G = g;
    pumpkin->col.B = b;
    pumpkin->refl_sig = refl_sig;
    pumpkin->r_index = r_index;
    pumpkin->intersect = NULL;
    pumpkin->getArea = NULL;
    pumpkin->surfaceCoords = NULL;
    pumpkin->randomPoint = NULL;
    pumpkin->texImg = NULL;
    pumpkin->normalMap = NULL;
    memcpy(&pumpkin->T[0][0], &eye4x4[0][0], 16 * sizeof(double));
    memcpy(&pumpkin->Tinv[0][0], &eye4x4[0][0], 16 * sizeof(double));
    pumpkin->textureMap = &texMap;
    pumpkin->frontAndBack = 0;
    pumpkin->normalMapped = 0;
    pumpkin->isCSG = 0;
    pumpkin->isLightSource = 0;
    pumpkin->LSweight = 1.0;
    pumpkin->CSGnext = NULL;
    pumpkin->next = NULL;
    pumpkin->dispersion_coef = dispersion_coef;
    pumpkin->marchRay = &marchRay;
    pumpkin->implicitFunction = &pumpkinImplicit;
    pumpkin->implicitGradient = &pumpkinGradient;
  }
  return (pumpkin);
}


struct object3D *newMesh(char *filename, double diffPct, double reflPct, double tranPct, double r, double g, double b, double refl_sig, double r_index, double dispersion_coef)
{
  ///////////////////////////////////////////////////////////////////////////////////////
  // TO DO:
  //	Complete the code to create and initialize a new pumpkin object.
  ///////////////////////////////////////////////////////////////////////////////////////
  struct object3D *m = (struct object3D *)calloc(1, sizeof(struct object3D));

  if (!m)
    fprintf(stderr, "Unable to allocate new pumpkin, out of memory!\n");
  else
  {
    m->diffPct = diffPct;
    m->reflPct = reflPct;
    m->tranPct = tranPct;
    m->col.R = r;
    m->col.G = g;
    m->col.B = b;
    m->refl_sig = refl_sig;
    m->r_index = r_index;
    //TODO: 
    m->intersect = &meshIntersect;
    m->getArea = NULL;
    m->surfaceCoords = NULL;
    m->randomPoint = NULL;
    m->texImg = NULL;
    m->normalMap = NULL;
    memcpy(&m->T[0][0], &eye4x4[0][0], 16 * sizeof(double));
    memcpy(&m->Tinv[0][0], &eye4x4[0][0], 16 * sizeof(double));
    m->textureMap = &texMap;
    m->frontAndBack = 0;
    m->normalMapped = 0;
    m->isCSG = 0;
    m->isLightSource = 0;
    m->LSweight = 1.0;
    m->CSGnext = NULL;
    m->next = NULL;
    m->dispersion_coef = dispersion_coef;
    m->marchRay = NULL;
    m->implicitFunction = NULL;
    m->implicitGradient = NULL;
    
    m->meshData = loadMesh(filename);
    m->meshData->triangleTree = buildMeshTree(m->meshData);
  }
  return (m);
}

struct mesh *loadMesh(char *filename)
{
  FILE *file = fopen(filename, "r");

  if (file == NULL)
  {
    fprintf(stderr, "Unable to open mesh file '%s'\n", filename);
    return NULL;
  }

  struct mesh *m = (struct mesh *)calloc(1, sizeof(struct mesh));
  if (!m)
  {
    fclose(file);
    fprintf(stderr, "Unable to allocate new mesh, out of memory!\n");
    free(m);
    return NULL;
  }
  else
  {
    char line[4096];

    // count vertices and trigs
    int verticeCount = 0;
    int trigCount = 0;
    while (fgets(line, sizeof(line), file))
    {
      if (line[0] == 'v' && line[1] == ' ')
      {
        verticeCount++;
      }
      else if (line[0] == 'f' && line[1] == ' ')
      {
        trigCount++;
      }
    }
    m->numVertices = verticeCount;
    m->numTriangles = trigCount;

    // store actual triangles and vertices
    struct point3D *vertices = (struct point3D *)malloc(m->numVertices * sizeof(struct point3D));
    struct triangle *triangles = (struct triangle *)malloc(m->numTriangles * sizeof(struct triangle));
    if (vertices == NULL || triangles == NULL)
    {
      fclose(file);
      fprintf(stderr, "Unable to allocate new mesh vertices / triangles array, out of memory!\n");
      free(vertices);
      free(triangles);
      free(m);
      return NULL;
    }
    m->vertices = vertices;
    m->triangles = triangles;

    rewind(file);

    for (int i = 0; i < 3; i++)
    {
      m->min[i] = INFINITY;
      m->max[i] = -INFINITY;
    }

    int vCount = 0;
    int tCount = 0;
    while (fgets(line, sizeof(line), file))
    {
      if (line[0] == 'v' && line[1] == ' ')
      {
        double x, y, z;
        if (sscanf(line + 2, "%lf %lf %lf",
                   &x,
                   &y,
                   &z) != 3)
        {
          fprintf(stderr, "Invalid vertex in mesh file '%s'.\n", filename);
          free(vertices);
          free(triangles);
          free(m);
          fclose(file);
          return NULL;
        }

        vertices[vCount].px = x;
        vertices[vCount].py = y;
        vertices[vCount].pz = z;
        vertices[vCount].pw = 1.0;

        m->min[0] = fmin(m->min[0], x);
        m->min[1] = fmin(m->min[1], y);
        m->min[2] = fmin(m->min[2], z);

        m->max[0] = fmax(m->max[0], x);
        m->max[1] = fmax(m->max[1], y);
        m->max[2] = fmax(m->max[2], z);

        vCount++;
      }
      else if (line[0] == 'f' && line[1] == ' ')
      {
        int x, y, z;
        if (sscanf(line + 2, "%d %d %d",
                   &x,
                   &y,
                   &z) != 3)
        {
          fprintf(stderr, "Invalid triangle in mesh file '%s'.\n", filename);
          free(vertices);
          free(triangles);
          free(m);
          fclose(file);
          return NULL;
        }

        triangles[tCount].vertexIndices[0] = x - 1;
        triangles[tCount].vertexIndices[1] = y - 1;
        triangles[tCount].vertexIndices[2] = z - 1;

        tCount++;
      }
    }
  }
  fclose(file);
  return (m);
}

static void transformAreaVector(const struct object3D *obj, const double v[3], double out[3])
{
  for (int i = 0; i < 3; i++)
    out[i] = obj->T[i][0] * v[0] + obj->T[i][1] * v[1] + obj->T[i][2] * v[2];
}

static double crossLength(const double a[3], const double b[3])
{
  double x = a[1] * b[2] - a[2] * b[1];
  double y = a[2] * b[0] - a[0] * b[2];
  double z = a[0] * b[1] - a[1] * b[0];
  return sqrt(x * x + y * y + z * z);
}

double planeArea(struct object3D *plane)
{
  const double xAxis[3] = {1, 0, 0};
  const double yAxis[3] = {0, 1, 0};
  double tx[3], ty[3];
  transformAreaVector(plane, xAxis, tx);
  transformAreaVector(plane, yAxis, ty);
  return 4.0 * crossLength(tx, ty);
}

double sphereArea(struct object3D *sphere)
{
  const int thetaSteps = 128;
  const int heightSteps = 64;
  const double dTheta = 2.0 * PI / thetaSteps;
  const double dHeight = 2.0 / heightSteps;
  double area = 0.0;

  for (int i = 0; i < thetaSteps; i++)
  {
    double theta = (i + 0.5) * dTheta;
    for (int j = 0; j < heightSteps; j++)
    {
      double height = -1.0 + (j + 0.5) * dHeight;
      double radius = sqrt(1.0 - height * height);
      double dThetaVector[3] = {-radius * sin(theta), radius * cos(theta), 0};
      double dHeightVector[3] = {
          -height * cos(theta) / radius,
          -height * sin(theta) / radius,
          1};
      double transformedTheta[3], transformedHeight[3];
      transformAreaVector(sphere, dThetaVector, transformedTheta);
      transformAreaVector(sphere, dHeightVector, transformedHeight);
      area += crossLength(transformedTheta, transformedHeight) * dTheta * dHeight;
    }
  }
  return area;
}

double cylArea(struct object3D *cylinder)
{
  const int thetaSteps = 256;
  const double dTheta = 2.0 * PI / thetaSteps;
  const double zAxis[3] = {0, 0, 1};
  double transformedZ[3];
  double sideArea = 0.0;

  transformAreaVector(cylinder, zAxis, transformedZ);
  for (int i = 0; i < thetaSteps; i++)
  {
    double theta = (i + 0.5) * dTheta;
    double thetaTangent[3] = {-sin(theta), cos(theta), 0};
    double transformedTangent[3];
    transformAreaVector(cylinder, thetaTangent, transformedTangent);
    sideArea += 2.0 * crossLength(transformedTangent, transformedZ) * dTheta;
  }

  const double xAxis[3] = {1, 0, 0};
  const double yAxis[3] = {0, 1, 0};
  double transformedX[3], transformedY[3];
  transformAreaVector(cylinder, xAxis, transformedX);
  transformAreaVector(cylinder, yAxis, transformedY);
  double capArea = PI * crossLength(transformedX, transformedY);
  return sideArea + 2.0 * capArea;
}

///////////////////////////////////////////////////////////////////////////////////////
// TO DO:
//	Complete the functions that compute intersections for the canonical plane
//      and canonical sphere with a given ray. This is the most fundamental component
//      of the raytracer.
///////////////////////////////////////////////////////////////////////////////////////
void planeIntersect(struct object3D *plane, struct ray3D *ray, double *lambda, struct point3D *p, struct point3D *n, double *a, double *b)
{
  // Computes and returns the value of 'lambda' at the intersection
  // between the specified ray and the specified canonical plane.

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
  // assume no int
  *lambda = -1;

  // parallel case
  if (ray->d.pz == 0)
    return;

  double hitLambda = -ray->p0.pz / ray->d.pz;
  if (hitLambda <= 0)
    return;

  // check if int falls in the plane
  // TODO: replace with RayPos
  double hitX = ray->p0.px + hitLambda * ray->d.px;
  double hitY = ray->p0.py + hitLambda * ray->d.py;
  if (hitX < -1 || hitX > 1 || hitY < -1 || hitY > 1)
    return;

  // update ip info
  *lambda = hitLambda;
  p->px = hitX;
  p->py = hitY;
  p->pz = 0;
  p->pw = 1;
  n->px = 0;
  n->py = 0;
  n->pz = 1;
  n->pw = 0;

  // update texture coord
  *a = (hitX + 1) / 2;
  *b = (hitY + 1) / 2;
}

void sphereIntersect(struct object3D *sphere, struct ray3D *ray, double *lambda, struct point3D *p, struct point3D *n, double *a, double *b)
{
  // Computes and returns the value of 'lambda' at the intersection
  // between the specified ray and the specified canonical sphere.

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
  *lambda = -1;

  double A = dot(&ray->d, &ray->d);

  double B = 2 * dot(&ray->p0, &ray->d);
  double C = dot(&ray->p0, &ray->p0) - 1;
  double discriminant = B * B - 4 * A * C;

  // no root
  if (discriminant < 0)
    return;

  // has roots
  double lambda1 = (-B - sqrt(discriminant)) / (2 * A);
  double lambda2 = (-B + sqrt(discriminant)) / (2 * A);

  // get the closest int (pos lambda)
  double hitLambda = -1;
  if (lambda1 > 0)
    hitLambda = lambda1;
  if (lambda2 > 0 && (hitLambda < 0 || lambda2 < hitLambda))
  {
    hitLambda = lambda2;
  }
  if (hitLambda < 0)
    return;

  // update ip info
  *lambda = hitLambda;
  p->px = ray->p0.px + hitLambda * ray->d.px;
  p->py = ray->p0.py + hitLambda * ray->d.py;
  p->pz = ray->p0.pz + hitLambda * ray->d.pz;
  p->pw = 1;

  n->px = p->px;
  n->py = p->py;
  n->pz = p->pz;
  n->pw = 0;
  normalize(n);

  // update texture coord
  *a = (atan2(p->py, p->px) + PI) / (2 * PI);
  *b = acos(fmax(-1, fmin(1, p->pz))) / PI;
}

void crossProduct(struct point3D *p1, struct point3D *p2, struct point3D *result)
{
  result->px = p1->py * p2->pz - p1->pz * p2->py;
  result->py = p1->pz * p2->px - p1->px * p2->pz;
  result->pz = p1->px * p2->py - p1->py * p2->px;
  result->pw = 0;
}

void triangleIntersect(struct mesh *m, struct triangle *tri, struct ray3D *ray, double *lambda, struct point3D *p, struct point3D *n)
{
  struct point3D V0 = m->vertices[tri->vertexIndices[0]];
  struct point3D V1 = m->vertices[tri->vertexIndices[1]];
  struct point3D V2 = m->vertices[tri->vertexIndices[2]];

  struct point3D E1 = V1;
  struct point3D E2 = V2;
  subVectors(&V0, &E1);
  subVectors(&V0, &E2);
  E1.pw = 0;
  E2.pw = 0;

  struct point3D originD = V0;
  subVectors(&ray->p0, &originD);

  crossProduct(&E1, &E2, n);
  normalize(n);
  double numerator = dot(&originD, n);
  double denominator = dot(&ray->d, n);
  if (denominator == 0)
  {
    *lambda = -1;
    return;
  }

  *lambda = numerator / denominator;
  if (*lambda < 0 || !isfinite(*lambda))
  {
    *lambda = -1;
    return;
  }

  rayPosition(ray, *lambda, p);

  struct point3D *Vs[3] = {&V0, &V1, &V2};
  for (int i = 0; i < 3; i++)
  {
    struct point3D E = *Vs[(i + 1) % 3];
    struct point3D toPt = *p;

    subVectors(Vs[i], &E);
    subVectors(Vs[i], &toPt);
    E.pw = 0;
    toPt.pw = 0;

    struct point3D C;
    crossProduct(&E, &toPt, &C);

    if (dot(&C, n) < 0){
      *lambda = -1;
      return;
    }
  }
}

void meshIntersect(struct object3D *obj, struct ray3D *ray, double *lambda, struct point3D *p, struct point3D *normal, double *a, double *b)
{
  *lambda = -1;
  *a = -1;
  *b = -1;

  struct mesh *m = obj->meshData;
  struct node *root = get_rtree_root(m->triangleTree);

  traverseMeshTree(m, root, ray, lambda, p, normal);
}

int checkCanonicalCircularConstraint(struct ray3D *r, double lambda)
{
  double x = r->p0.px + lambda * r->d.px;
  double y = r->p0.py + lambda * r->d.py;

  if ((x) * (x) + (y) * (y) <= 1)
  {
    return 1;
  }

  return 0;
}

int checkCircleIntersection(struct ray3D *ray, double r, int cone, double zMin, double zMax, double *lambda, struct point3D *p, struct point3D *n, double *a, double *b)
{
  double A = ray->d.px * ray->d.px + ray->d.py * ray->d.py;
  double B = 2 * (ray->p0.px * ray->d.px + ray->p0.py * ray->d.py);
  double C = ray->p0.px * ray->p0.px + ray->p0.py * ray->p0.py - r * r;
  double roots[2];
  int hit = 0;
  double best = -1;
  int rootCount = 0;
  *lambda = -1;

  if (cone)
  {
    A -= ray->d.pz * ray->d.pz;
    B -= 2 * ray->p0.pz * ray->d.pz;
    C -= ray->p0.pz * ray->p0.pz;
  }
  double discriminant = B * B - 4 * A * C;

  // solving the quadratic
  if (A != 0)
  {
    if (discriminant > 0)
    {
      rootCount = 2;
      roots[0] = (-B - sqrt(discriminant)) / (2 * A);
      roots[1] = (-B + sqrt(discriminant)) / (2 * A);
    }
    else if (discriminant == 0)
    {
      rootCount = 1;
      roots[0] = (-B - sqrt(discriminant)) / (2 * A);
    }
    else
    {
      return hit;
    }
  }
  else if (B != 0)
  {
    rootCount = 1;
    roots[0] = -C / B;
  }
  else
  {
    return hit;
  }

  for (int i = 0; i < rootCount; i++)
  {
    double candidate = roots[i];

    if (candidate <= 0 || (best > 0 && candidate >= best))
    {
      continue;
    }

    struct point3D temp_p;
    rayPosition(ray, candidate, &temp_p);
    if (temp_p.pz < zMin || temp_p.pz > zMax)
    {
      continue;
    }

    best = candidate;
    hit = 1;
    *lambda = candidate;
    *p = temp_p;
    n->px = 2 * p->px;
    n->py = 2 * p->py;
    *a = (atan2(p->py, p->px) + PI) / (2 * PI);
    if (cone)
    {
      n->pz = -2 * p->pz;
      *b = p->pz;
    }
    else
    {
      n->pz = 0;
      *b = (p->pz - zMin) / (zMax - zMin);
    }
    normalize(n);
    n->pw = 0;
  }

  return hit;
}

void cylIntersect(struct object3D *cylinder, struct ray3D *r, double *lambda, struct point3D *p, struct point3D *n, double *a, double *b)
{
  // Computes and returns the value of 'lambda' at the intersection
  // between the specified ray and the specified canonical cylinder.

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
  *lambda = -1;

  double hitLambda = -1;

  // for recording which side is intersecting w/ the ray
  //  1 = top 2 = bot 3 = wall
  int intToggle = -1;
  // case 1: int with caps
  if (r->d.pz != 0)
  {
    double lambda_top = (1 - r->p0.pz) / r->d.pz;
    double lambda_bot = (-1 - r->p0.pz) / r->d.pz;

    int hitTop = checkCanonicalCircularConstraint(r, lambda_top);
    int hitBot = checkCanonicalCircularConstraint(r, lambda_bot);

    if (lambda_top > 0 && hitTop)
    {
      hitLambda = lambda_top;
      intToggle = 1;
    }
    if (lambda_bot > 0 && hitBot &&
        (hitLambda < 0 || lambda_bot < hitLambda))
    {
      hitLambda = lambda_bot;
      intToggle = 2;
    }
  }

  // case 2: int with the wall
  struct point3D wallPoint, wallNormal;
  double wallLambda, wallA, wallB;
  int hitWall = checkCircleIntersection(r, 1, 0, -1, 1, &wallLambda, &wallPoint, &wallNormal, &wallA, &wallB);
  if (hitWall)
  {
    if (hitLambda < 0 || wallLambda < hitLambda)
    {
      intToggle = 3;
      hitLambda = wallLambda;
      *p = wallPoint;
      *n = wallNormal;
      *a = wallA;
      *b = wallB;
    }
  }

  if (hitLambda < 0)
    return;

  // update ip info i
  *lambda = hitLambda;
  // update the n, a, b, p indo for cap int
  if (intToggle == 1)
  {
    rayPosition(r, hitLambda, p);
    n->px = 0;
    n->py = 0;
    n->pz = 1;
    n->pw = 0;
    *a = (p->px + 1) / 2;
    *b = (p->py + 1) / 2;
  }
  else if (intToggle == 2)
  {
    rayPosition(r, hitLambda, p);
    n->px = 0;
    n->py = 0;
    n->pz = -1;
    n->pw = 0;
    *a = (p->px + 1) / 2;
    *b = (p->py + 1) / 2;
  }
  normalize(n);
  p->pw = 1;
}

// ray march
// note the enter and exit lambda need to be normalized
void marchRay(struct object3D *obj, struct ray3D *r, double *lambda, struct point3D *p, struct point3D *n, double *a, double *b, double enterLambda, double exitLambda)
{
  double stepSize = 0.001;
  struct ray3D localRay;
  struct point3D previousPoint;
  double previousValue;

  *lambda = -1;

  rayTransform(r, &localRay, obj);

  double localSpeed = length(&localRay.d);
  if (localSpeed <= 0)
    return;
  enterLambda *= localSpeed;
  exitLambda *= localSpeed;

  normalize(&localRay.d);
  double previousStep = fmax(0, enterLambda);

  rayPosition(&localRay, previousStep, &previousPoint);
  previousValue = obj->implicitFunction(obj, &previousPoint);

  for (int step = 0; step < MAX_IMPLICIT_STEPS; step++)
  {
    double currStep = fmin(previousStep + stepSize, exitLambda);
    if (currStep <= previousStep)
    {
      return;
    }
    struct point3D currentPoint;
    rayPosition(&localRay, currStep, &currentPoint);
    double currentValue = obj->implicitFunction(obj, &currentPoint);

    if (previousValue * currentValue <= 0)
    {
      double lowStep = previousStep;
      double highStep = currStep;
      double lowValue = previousValue;

      // estimate th exact intersection
      for (int i = 0; i < 20; i++)
      {
        double middleStep = 0.5 * (lowStep + highStep);
        struct point3D middlePoint;
        rayPosition(&localRay, middleStep, &middlePoint);
        double middleValue = obj->implicitFunction(obj, &middlePoint);

        if (lowValue * middleValue <= 0)
        {
          highStep = middleStep;
        }
        else
        {
          lowStep = middleStep;
          lowValue = middleValue;
        }
      }

      // get the hit pt on the orig obj
      struct point3D localHit;
      rayPosition(&localRay, 0.5 * (lowStep + highStep), &localHit);
      *p = localHit;
      matVecMult(obj->T, p);
      p->pw = 1;

      *lambda = ((p->px - r->p0.px) * r->d.px +
                 (p->py - r->p0.py) * r->d.py +
                 (p->pz - r->p0.pz) * r->d.pz) /
                (r->d.px * r->d.px + r->d.py * r->d.py +
                 r->d.pz * r->d.pz);

      // get the normal
      struct point3D localNormal;
      obj->implicitGradient(obj, &localHit, &localNormal);
      *n = localNormal;
      implicitTextureCoords(obj, &localHit, a, b);
      return;
    }

    previousStep = currStep;
    previousValue = currentValue;
  }
}

// implicit functions
double planeImplicit(struct object3D *obj, struct point3D *p)
{
  return p->pz;
}

double sphereImplicit(struct object3D *obj, struct point3D *p)
{
  return p->px * p->px + p->py * p->py + p->pz * p->pz - 1;
}

double cylinderImplicit(struct object3D *obj, struct point3D *p)
{
  double radial = p->px * p->px + p->py * p->py - 1;
  double axial = fabs(p->pz) - 1;
  return fmax(radial, axial);
}

// abs(a)<1, b>0, R>0, n>0
// a = rib amplitude; b = vertical scaling; R = base radius; n = # of ribs
// canonical: a=0.2, b=1, R=1, n = 12
double pumpkinImplicit(struct object3D *obj, struct point3D *p)
{
  double k = 0.3;
  double x = p->px;
  double y = p->py;
  double z = p->pz;
  double a = 0.2;
  double b = 1;
  double R = 1;
  int n = 12;
  double theta = atan2(y, x);
  double taper = 1 + k * z / (b * R);
  double q = taper * (1.0 + a * cos(n * theta));
  double q2 = q * q;

  return (x * x + y * y) / q2 + (z * z) / (b * b) - R * R;
}

void implicitTextureCoords(struct object3D *obj, struct point3D *p,
                           double *a, double *b)
{
  if (obj->implicitFunction == &planeImplicit)
  {
    *a = (p->px + 1) / 2;
    *b = (p->py + 1) / 2;
  }
  else if (obj->implicitFunction == &sphereImplicit)
  {
    *a = (atan2(p->py, p->px) + PI) / (2 * PI);
    *b = acos(fmax(-1, fmin(1, p->pz))) / PI;
  }
  else if (obj->implicitFunction == &cylinderImplicit)
  {
    if (fabs(fabs(p->pz) - 1) < 0)
    {
      *a = (p->px + 1) / 2;
      *b = (p->py + 1) / 2;
    }
    else
    {
      *a = (atan2(p->py, p->px) + PI) / (2 * PI);
      *b = (p->pz + 1) / 2;
    }
  }
  else
  {
    // pumpkin
    *a = -1;
    *b = -1;
  }
}

// gradient
void planeGradient(struct object3D *obj, struct point3D *p, struct point3D *gradient)
{
  gradient->px = 0;
  gradient->py = 0;
  gradient->pz = 1;
  gradient->pw = 0;
}

void sphereGradient(struct object3D *obj, struct point3D *p, struct point3D *gradient)
{
  gradient->px = 2 * p->px;
  gradient->py = 2 * p->py;
  gradient->pz = 2 * p->pz;
  gradient->pw = 0;
}

void cylinderGradient(struct object3D *obj, struct point3D *p, struct point3D *gradient)
{
  double radial = p->px * p->px + p->py * p->py - 1;
  double axial = fabs(p->pz) - 1;

  if (radial >= axial)
  {
    gradient->px = 2 * p->px;
    gradient->py = 2 * p->py;
    gradient->pz = 0;
  }
  else
  {
    gradient->px = 0;
    gradient->py = 0;
    gradient->pz = (p->pz >= 0) ? 1 : -1;
  }
  gradient->pw = 0;
}

void pumpkinGradient(struct object3D *obj, struct point3D *p, struct point3D *gradient)
{
  double k = 0.3;
  double a = 0.2;
  double b = 1;
  double R = 1;
  int n = 12;
  double x = p->px;
  double y = p->py;
  double z = p->pz;
  double theta = atan2(y, x);
  double s = sin(n * theta);
  double rib = 1.0 + a * cos(n * theta);
  double taper = 1.0 + k * z / (b * R);
  double q = taper * rib;
  double q2 = q * q;
  double q3 = q2 * q;

  gradient->px = (2.0 * x) / q2 - (2.0 * taper * a * n * y * s) / q3;
  gradient->py = (2.0 * y) / q2 + (2.0 * taper * a * n * x * s) / q3;
  gradient->pz = (2.0 * z) / (b * b) -
                 (2.0 * (x * x + y * y) * k * rib) / (b * R * q3);
  gradient->pw = 0;
}

/////////////////////////////////////////////////////////////////
// Surface coordinates & random sampling on object surfaces
/////////////////////////////////////////////////////////////////
void planeCoordinates(struct object3D *plane, double a, double b, double *x, double *y, double *z)
{
  // Return in (x,y,z) the coordinates of a point on the plane given by the 2 parameters a,b in [0,1].
  // 'a' controls displacement from the left side of the plane, 'b' controls displacement from the
  // bottom of the plane.

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
}

void sphereCoordinates(struct object3D *sphere, double a, double b, double *x, double *y, double *z)
{
  // Return in (x,y,z) the coordinates of a point on the plane given by the 2 parameters a,b.
  // 'a' in [0, 2*PI] corresponds to the spherical coordinate theta
  // 'b' in [-PI/2, PI/2] corresponds to the spherical coordinate phi

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
}

void cylCoordinates(struct object3D *cyl, double a, double b, double *x, double *y, double *z)
{
  // Return in (x,y,z) the coordinates of a point on the plane given by the 2 parameters a,b.
  // 'a' in [0, 2*PI] corresponds to angle theta around the cylinder
  // 'b' in [0, 1] corresponds to height from the bottom

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
}

void planeSample(struct object3D *plane, double *x, double *y, double *z)
{
  // Returns the 3D coordinates (x,y,z) of a randomly sampled point on the plane
  // Sapling should be uniform, meaning there should be an equal change of gedtting
  // any spot on the plane

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
  struct point3D sample;

  // The canonical plane is the square [-1,1] x [-1,1] at z=0
  sample.px = 2 * ((double)rand() / (double)RAND_MAX) - 1;
  sample.py = 2 * ((double)rand() / (double)RAND_MAX) - 1;
  sample.pz = 0;
  sample.pw = 1;

  // Return the point in world coordinates
  matVecMult(plane->T, &sample);
  *x = sample.px;
  *y = sample.py;
  *z = sample.pz;
}

void sphereSample(struct object3D *sphere, double *x, double *y, double *z)
{
  // Returns the 3D coordinates (x,y,z) of a randomly sampled point on the sphere
  // Sampling should be uniform - note that this is tricky for a sphere, do some
  // research and document in your report what method is used to do this, along
  // with a reference to your source.

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
  struct point3D sample;

  sample.pz = 2 * ((double)rand() / (double)RAND_MAX) - 1;
  double theta = 2 * PI * ((double)rand() / (double)RAND_MAX);
  double r = sqrt(1 - sample.pz * sample.pz);
  sample.px = r * cos(theta);
  sample.py = r * sin(theta);
  sample.pw = 1;

  matVecMult(sphere->T, &sample);
  *x = sample.px;
  *y = sample.py;
  *z = sample.pz;
}

void sampleCanonicalCircle(struct point3D *sample)
{
  double radius = sqrt((double)rand() / (double)RAND_MAX);

  double theta = 2.0 * PI * ((double)rand() / (double)RAND_MAX);
  sample->px = radius * cos(theta);
  sample->py = radius * sin(theta);
  sample->pz = 0;
  sample->pw = 1;
}

void cylSample(struct object3D *cyl, double *x, double *y, double *z)
{
  // Returns the 3D coordinates (x,y,z) of a randomly sampled point on the cylinder
  // Sampling should be uniform over the cylinder.

  /////////////////////////////////
  // TO DO: Complete this function.
  /////////////////////////////////
  struct point3D sample;
  double theta;
  double u = (double)rand() / (double)RAND_MAX;

  if (u < 1.0 / 3.0)
  {
    sampleCanonicalCircle(&sample);
    sample.pz = (rand() / (double)RAND_MAX < 0.5) ? -1.0 : 1.0;
  }
  else
  {
    theta = 2.0 * PI * ((double)rand() / (double)RAND_MAX);
    sample.px = cos(theta);
    sample.py = sin(theta);
    sample.pz = 2.0 * ((double)rand() / (double)RAND_MAX) - 1.0;
  }
  sample.pw = 1.0;

  matVecMult(cyl->T, &sample);
  *x = sample.px;
  *y = sample.py;
  *z = sample.pz;
}

//////////////////////////////////
// Importance sampling for BRDF
//////////////////////////////////
void cosWeightedSample(struct point3D *n, struct point3D *d)
{
  // This function returns a randomly sampled direction over
  // a hemisphere whose pole is the normal direction n. The
  // sampled direction comes from a distribution weighted
  // by the cosine of the angle between n and d.
  // Use this for importance sampling for diffuse surfaces.

  double u1, r, theta, phi;
  double x, y, z, c;
  double v[4][4], R[4][4];
  struct point3D nz, *cr;
  char line[1024];

  // Random sample on hemisphere with cosine-weighted distribution
  u1 = drand48();
  r = sqrt(u1);
  theta = 2 * PI * drand48();
  x = r * cos(theta);
  y = r * sin(theta);
  z = sqrt(1.0 - (x * x) - (y * y));

  // Need a rotation matrix - start with identity
  memset(&R[0][0], 0, 4 * 4 * sizeof(double));
  R[0][0] = 1.0;
  R[1][1] = 1.0;
  R[2][2] = 1.0;
  R[3][3] = 1.0;

  // Rotation based on cylindrical coordinate conversion
  theta = atan2(n->py, n->px);
  phi = acos(n->pz);
  RotateYMat(R, phi);
  RotateZMat(R, theta);

  // Rotate d to align with normal
  d->px = x;
  d->py = y;
  d->pz = z;
  d->pw = 1.0;
  matVecMult(R, d);

  return;
}

/////////////////////////////////
// Texture mapping functions
/////////////////////////////////
void loadTexture(struct object3D *o, const char *filename, int type, struct textureNode **t_list)
{
  // Load a texture or normal map image from file and assign it to the
  // specified object.
  // type:   1  ->  Texture map  (RGB, .ppm)
  //         2  ->  Normal map   (RGB, .ppm)
  //         3  ->  Alpha map    (grayscale, .pgm)
  // Stores loaded images in a linked list to avoid replication
  struct image *im;
  struct textureNode *p;

  if (o != NULL)
  {
    // Check current linked list
    p = *(t_list);
    while (p != NULL)
    {
      if (strcmp(&p->name[0], filename) == 0)
      {
        // Found image already on the list
        if (type == 1)
          o->texImg = p->im;
        else if (type == 2)
          o->normalMap = p->im;
        else
          o->alphaMap = p->im;
        return;
      }
      p = p->next;
    }

    // Load this texture image
    if (type == 1 || type == 2)
      im = readPPMimage(filename);
    else if (type == 3)
      im = readPGMimage(filename);

    // Insert it into the texture list
    if (im != NULL)
    {
      p = (struct textureNode *)calloc(1, sizeof(struct textureNode));
      strcpy(&p->name[0], filename);
      p->type = type;
      p->im = im;
      p->next = NULL;
      // Insert into linked list
      if ((*(t_list)) == NULL)
        *(t_list) = p;
      else
      {
        p->next = (*(t_list))->next;
        (*(t_list))->next = p;
      }
      // Assign to object
      if (type == 1)
        o->texImg = im;
      else if (type == 2)
        o->normalMap = im;
      else
        o->alphaMap = im;
    }

  } // end if (o != NULL)
}

void texMap(struct image *img, double a, double b, double *R, double *G, double *B)
{
  /*
   Function to determine the colour of a textured object at
   the normalized texture coordinates (a,b).

   a and b are texture coordinates in [0 1].
   img is a pointer to the image structure holding the texture for
    a given object.

   The colour is returned in R, G, B. Uses bi-linear interpolation
   to determine texture colour.
  */

  //////////////////////////////////////////////////
  // TO DO:
  //
  //  Complete this function to return the colour
  // of the texture image at the specified texture
  // coordinates. Your code should use bi-linear
  // interpolation to obtain the texture colour.
  //////////////////////////////////////////////////

  if (img == NULL || img->rgbdata == NULL || img->sx <= 0 || img->sy <= 0 || R == NULL || G == NULL || B == NULL)
  {
    if (R != NULL)
      *R = 0;
    if (G != NULL)
      *G = 0;
    if (B != NULL)
      *B = 0;
    return;
  }

  a = fmin(1.0, fmax(0.0, a));
  b = fmin(1.0, fmax(0.0, b));

  // map to tex img
  double x = a * (img->sx - 1);
  double y = b * (img->sy - 1);

  int x0 = floor(x);
  int x1 = ceil(x);
  int y0 = floor(y);
  int y1 = ceil(y);

  // bilinear interpolation for colour
  double dx = x - x0;
  double dy = y - y0;
  double *rgbdata = (double *)img->rgbdata;
  double top[3], bottom[3];
  for (int i = 0; i < 3; i++)
  {
    double c00 = rgbdata[3 * (y0 * img->sx + x0) + i];
    double c01 = rgbdata[3 * (y1 * img->sx + x0) + i];
    double c10 = rgbdata[3 * (y0 * img->sx + x1) + i];
    double c11 = rgbdata[3 * (y1 * img->sx + x1) + i];

    // horizontal interpolation
    top[i] = (1 - dx) * c00 + dx * c10;
    bottom[i] = (1 - dx) * c01 + dx * c11;
  }
  // vertical interpolation
  *R = (1 - dy) * top[0] + dy * bottom[0];
  *G = (1 - dy) * top[1] + dy * bottom[1];
  *B = (1 - dy) * top[2] + dy * bottom[2];
}

void alphaMap(struct image *img, double a, double b, double *alpha)
{
  // Just like texture map but returns the alpha value at a,b,
  // notice that alpha maps are single layer grayscale images, hence
  // the separate function.

  //////////////////////////////////////////////////
  // TO DO:
  //
  //  Complete this function to return the alpha
  // value from the image at the specified texture
  // coordinates. Your code should use bi-linear
  // interpolation to obtain the texture colour.
  //////////////////////////////////////////////////

  *(alpha) = 1; // Returns 1 which means fully opaque. Replace
  return;       // with your code if implementing alpha maps.
}

///////////////////////////////////
// Geometric transformation section
///////////////////////////////////

void invert(double *T, double *Tinv)
{
  // Computes the inverse of transformation matrix T.
  // the result is returned in Tinv.

  double *U, *s, *V, *rv1;
  int singFlag, i;

  // Invert the affine transform
  U = NULL;
  s = NULL;
  V = NULL;
  rv1 = NULL;
  singFlag = 0;

  SVD(T, 4, 4, &U, &s, &V, &rv1);
  if (U == NULL || s == NULL || V == NULL)
  {
    fprintf(stderr, "Error: Matrix not invertible for this object, returning identity\n");
    memcpy(Tinv, eye4x4, 16 * sizeof(double));
    return;
  }

  // Check for singular matrices...
  for (i = 0; i < 4; i++)
    if (*(s + i) < 1e-9)
      singFlag = 1;
  if (singFlag)
  {
    fprintf(stderr, "Error: Transformation matrix is singular, returning identity\n");
    memcpy(Tinv, eye4x4, 16 * sizeof(double));
    return;
  }

  // Compute and store inverse matrix
  InvertMatrix(U, s, V, 4, Tinv);

  free(U);
  free(s);
  free(V);
}

void RotateXMat(double T[4][4], double theta)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that rotates the object theta *RADIANS* around the
  // X axis.

  double R[4][4];
  memset(&R[0][0], 0, 16 * sizeof(double));

  R[0][0] = 1.0;
  R[1][1] = cos(theta);
  R[1][2] = -sin(theta);
  R[2][1] = sin(theta);
  R[2][2] = cos(theta);
  R[3][3] = 1.0;

  matMult(R, T);
}

void RotateX(struct object3D *o, double theta)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that rotates the object theta *RADIANS* around the
  // X axis.

  double R[4][4];
  memset(&R[0][0], 0, 16 * sizeof(double));

  R[0][0] = 1.0;
  R[1][1] = cos(theta);
  R[1][2] = -sin(theta);
  R[2][1] = sin(theta);
  R[2][2] = cos(theta);
  R[3][3] = 1.0;

  matMult(R, o->T);
}

void RotateYMat(double T[4][4], double theta)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that rotates the object theta *RADIANS* around the
  // Y axis.

  double R[4][4];
  memset(&R[0][0], 0, 16 * sizeof(double));

  R[0][0] = cos(theta);
  R[0][2] = sin(theta);
  R[1][1] = 1.0;
  R[2][0] = -sin(theta);
  R[2][2] = cos(theta);
  R[3][3] = 1.0;

  matMult(R, T);
}

void RotateY(struct object3D *o, double theta)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that rotates the object theta *RADIANS* around the
  // Y axis.

  double R[4][4];
  memset(&R[0][0], 0, 16 * sizeof(double));

  R[0][0] = cos(theta);
  R[0][2] = sin(theta);
  R[1][1] = 1.0;
  R[2][0] = -sin(theta);
  R[2][2] = cos(theta);
  R[3][3] = 1.0;

  matMult(R, o->T);
}

void RotateZMat(double T[4][4], double theta)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that rotates the object theta *RADIANS* around the
  // Z axis.

  double R[4][4];
  memset(&R[0][0], 0, 16 * sizeof(double));

  R[0][0] = cos(theta);
  R[0][1] = -sin(theta);
  R[1][0] = sin(theta);
  R[1][1] = cos(theta);
  R[2][2] = 1.0;
  R[3][3] = 1.0;

  matMult(R, T);
}

void RotateZ(struct object3D *o, double theta)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that rotates the object theta *RADIANS* around the
  // Z axis.

  double R[4][4];
  memset(&R[0][0], 0, 16 * sizeof(double));

  R[0][0] = cos(theta);
  R[0][1] = -sin(theta);
  R[1][0] = sin(theta);
  R[1][1] = cos(theta);
  R[2][2] = 1.0;
  R[3][3] = 1.0;

  matMult(R, o->T);
}

void TranslateMat(double T[4][4], double tx, double ty, double tz)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that translates the object by the specified amounts.

  double tr[4][4];
  memset(&tr[0][0], 0, 16 * sizeof(double));

  tr[0][0] = 1.0;
  tr[1][1] = 1.0;
  tr[2][2] = 1.0;
  tr[0][3] = tx;
  tr[1][3] = ty;
  tr[2][3] = tz;
  tr[3][3] = 1.0;

  matMult(tr, T);
}

void Translate(struct object3D *o, double tx, double ty, double tz)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that translates the object by the specified amounts.

  double tr[4][4];
  memset(&tr[0][0], 0, 16 * sizeof(double));

  tr[0][0] = 1.0;
  tr[1][1] = 1.0;
  tr[2][2] = 1.0;
  tr[0][3] = tx;
  tr[1][3] = ty;
  tr[2][3] = tz;
  tr[3][3] = 1.0;

  matMult(tr, o->T);
}

void ScaleMat(double T[4][4], double sx, double sy, double sz)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that scales the object as indicated.

  double S[4][4];
  memset(&S[0][0], 0, 16 * sizeof(double));

  S[0][0] = sx;
  S[1][1] = sy;
  S[2][2] = sz;
  S[3][3] = 1.0;

  matMult(S, T);
}

void Scale(struct object3D *o, double sx, double sy, double sz)
{
  // Multiply the current object transformation matrix T in object o
  // by a matrix that scales the object as indicated.

  double S[4][4];
  memset(&S[0][0], 0, 16 * sizeof(double));

  S[0][0] = sx;
  S[1][1] = sy;
  S[2][2] = sz;
  S[3][3] = 1.0;

  matMult(S, o->T);
  o->LSweight *= (sx * sy * sz); // Update object volume! careful
                                 // won't work for hierarchical
                                 // objects!
}

void printmatrix(double mat[4][4])
{
  fprintf(stderr, "Matrix contains:\n");
  fprintf(stderr, "%f %f %f %f\n", mat[0][0], mat[0][1], mat[0][2], mat[0][3]);
  fprintf(stderr, "%f %f %f %f\n", mat[1][0], mat[1][1], mat[1][2], mat[1][3]);
  fprintf(stderr, "%f %f %f %f\n", mat[2][0], mat[2][1], mat[2][2], mat[2][3]);
  fprintf(stderr, "%f %f %f %f\n", mat[3][0], mat[3][1], mat[3][2], mat[3][3]);
}

/////////////////////////////////////////
// Camera and view setup
/////////////////////////////////////////
struct view *setupView(struct point3D *e, struct point3D *g, struct point3D *up, double f, double wl, double wt, double wsize)
{
  /*
    This function sets up the camera axes and viewing direction as discussed in the
    lecture notes.
    e - Camera center
    g - Gaze direction
    up - Up vector
    fov - Fild of view in degrees
    f - focal length
  */
  struct view *c;
  struct point3D *u, *v;

  u = v = NULL;

  // Allocate space for the camera structure
  c = (struct view *)calloc(1, sizeof(struct view));
  if (c == NULL)
  {
    fprintf(stderr, "Out of memory setting up camera model!\n");
    return (NULL);
  }

  // Set up camera center and axes
  c->e.px = e->px; // Copy camera center location, note we must make sure
  c->e.py = e->py; // the camera center provided to this function has pw=1
  c->e.pz = e->pz;
  c->e.pw = 1;

  // Set up w vector (camera's Z axis). w=-g/||g||
  c->w.px = -g->px;
  c->w.py = -g->py;
  c->w.pz = -g->pz;
  c->w.pw = 1;
  normalize(&c->w);

  // Set up the horizontal direction, which must be perpenticular to w and up
  u = cross(&c->w, up);
  normalize(u);
  c->u.px = u->px;
  c->u.py = u->py;
  c->u.pz = u->pz;
  c->u.pw = 1;

  // Set up the remaining direction, v=(u x w)  - Mind the signs
  v = cross(&c->u, &c->w);
  normalize(v);
  c->v.px = v->px;
  c->v.py = v->py;
  c->v.pz = v->pz;
  c->v.pw = 1;

  // Copy focal length and window size parameters
  c->f = f;
  c->wl = wl;
  c->wt = wt;
  c->wsize = wsize;

  // Set up coordinate conversion matrices
  // Camera2World matrix (M_cw in the notes)
  // Mind the indexing convention [row][col]
  c->C2W[0][0] = c->u.px;
  c->C2W[1][0] = c->u.py;
  c->C2W[2][0] = c->u.pz;
  c->C2W[3][0] = 0;

  c->C2W[0][1] = c->v.px;
  c->C2W[1][1] = c->v.py;
  c->C2W[2][1] = c->v.pz;
  c->C2W[3][1] = 0;

  c->C2W[0][2] = c->w.px;
  c->C2W[1][2] = c->w.py;
  c->C2W[2][2] = c->w.pz;
  c->C2W[3][2] = 0;

  c->C2W[0][3] = c->e.px;
  c->C2W[1][3] = c->e.py;
  c->C2W[2][3] = c->e.pz;
  c->C2W[3][3] = 1;

  // World2Camera matrix (M_wc in the notes)
  // Mind the indexing convention [row][col]
  c->W2C[0][0] = c->u.px;
  c->W2C[1][0] = c->v.px;
  c->W2C[2][0] = c->w.px;
  c->W2C[3][0] = 0;

  c->W2C[0][1] = c->u.py;
  c->W2C[1][1] = c->v.py;
  c->W2C[2][1] = c->w.py;
  c->W2C[3][1] = 0;

  c->W2C[0][2] = c->u.pz;
  c->W2C[1][2] = c->v.pz;
  c->W2C[2][2] = c->w.pz;
  c->W2C[3][2] = 0;

  c->W2C[0][3] = -dot(&c->u, &c->e);
  c->W2C[1][3] = -dot(&c->v, &c->e);
  c->W2C[2][3] = -dot(&c->w, &c->e);
  c->W2C[3][3] = 1;

  free(u);
  free(v);
  return (c);
}

/////////////////////////////////////////
// Image I/O section
/////////////////////////////////////////
struct image *readPPMimage(const char *filename)
{
  // Reads an image from a .ppm file. A .ppm file is a very simple image representation
  // format with a text header followed by the binary RGB data at 24bits per pixel.
  // The header has the following form:
  //
  // P6
  // # One or more comment lines preceded by '#'
  // 340 200
  // 255
  //
  // The first line 'P6' is the .ppm format identifier, this is followed by one or more
  // lines with comments, typically used to inidicate which program generated the
  // .ppm file.
  // After the comments, a line with two integer values specifies the image resolution
  // as number of pixels in x and number of pixels in y.
  // The final line of the header stores the maximum value for pixels in the image,
  // usually 255.
  // After this last header line, binary data stores the RGB values for each pixel
  // in row-major order. Each pixel requires 3 bytes ordered R, G, and B.
  //
  // NOTE: Windows file handling is rather crotchetty. You may have to change the
  //       way this file is accessed if the images are being corrupted on read
  //       on Windows.
  //
  // readPPMdata converts the image colour information to floating point. This is so that
  // the texture mapping function doesn't have to do the conversion every time
  // it is asked to return the colour at a specific location.
  //

  FILE *f;
  struct image *im;
  char line[1024];
  int sizx, sizy;
  int i;
  unsigned char *tmp;
  double *fRGB;

  im = (struct image *)calloc(1, sizeof(struct image));
  if (im != NULL)
  {
    im->rgbdata = NULL;
    f = fopen(filename, "rb+");
    if (f == NULL)
    {
      fprintf(stderr, "Unable to open file %s for reading, please check name and path\n", filename);
      free(im);
      return (NULL);
    }
    fgets(&line[0], 1000, f);
    if (strcmp(&line[0], "P6\n") != 0)
    {
      fprintf(stderr, "Wrong file format, not a .ppm file or header end-of-line characters missing\n");
      free(im);
      fclose(f);
      return (NULL);
    }
    fprintf(stderr, "%s\n", line);
    // Skip over comments
    fgets(&line[0], 511, f);
    while (line[0] == '#')
    {
      fprintf(stderr, "%s", line);
      fgets(&line[0], 511, f);
    }
    sscanf(&line[0], "%d %d\n", &sizx, &sizy); // Read file size
    fprintf(stderr, "nx=%d, ny=%d\n\n", sizx, sizy);
    im->sx = sizx;
    im->sy = sizy;

    fgets(&line[0], 9, f); // Read the remaining header line
    fprintf(stderr, "%s\n", line);
    tmp = (unsigned char *)calloc(sizx * sizy * 3, sizeof(unsigned char));
    fRGB = (double *)calloc(sizx * sizy * 3, sizeof(double));
    if (tmp == NULL || fRGB == NULL)
    {
      fprintf(stderr, "Out of memory allocating space for image\n");
      free(im);
      fclose(f);
      return (NULL);
    }

    fread(tmp, sizx * sizy * 3 * sizeof(unsigned char), 1, f);
    fclose(f);

    // Conversion to floating point
    for (i = 0; i < sizx * sizy * 3; i++)
      *(fRGB + i) = ((double)*(tmp + i)) / 255.0;
    free(tmp);
    im->rgbdata = (void *)fRGB;

    return (im);
  }

  fprintf(stderr, "Unable to allocate memory for image structure\n");
  return (NULL);
}

struct image *readPGMimage(const char *filename)
{
  // Just like readPPMimage() except it is used to load grayscale alpha maps. In
  // alpha maps, a value of 255 corresponds to alpha=1 (fully opaque) and 0
  // correspondst to alpha=0 (fully transparent).
  // A .pgm header of the following form is expected:
  //
  // P5
  // # One or more comment lines preceded by '#'
  // 340 200
  // 255
  //
  // readPGMdata converts the image grayscale data to double floating point in [0,1].

  FILE *f;
  struct image *im;
  char line[1024];
  int sizx, sizy;
  int i;
  unsigned char *tmp;
  double *fRGB;

  im = (struct image *)calloc(1, sizeof(struct image));
  if (im != NULL)
  {
    im->rgbdata = NULL;
    f = fopen(filename, "rb+");
    if (f == NULL)
    {
      fprintf(stderr, "Unable to open file %s for reading, please check name and path\n", filename);
      free(im);
      return (NULL);
    }
    fgets(&line[0], 1000, f);
    if (strcmp(&line[0], "P5\n") != 0)
    {
      fprintf(stderr, "Wrong file format, not a .pgm file or header end-of-line characters missing\n");
      free(im);
      fclose(f);
      return (NULL);
    }
    // Skip over comments
    fgets(&line[0], 511, f);
    while (line[0] == '#')
      fgets(&line[0], 511, f);
    sscanf(&line[0], "%d %d\n", &sizx, &sizy); // Read file size
    im->sx = sizx;
    im->sy = sizy;

    fgets(&line[0], 9, f); // Read the remaining header line
    tmp = (unsigned char *)calloc(sizx * sizy, sizeof(unsigned char));
    fRGB = (double *)calloc(sizx * sizy, sizeof(double));
    if (tmp == NULL || fRGB == NULL)
    {
      fprintf(stderr, "Out of memory allocating space for image\n");
      free(im);
      fclose(f);
      return (NULL);
    }

    fread(tmp, sizx * sizy * sizeof(unsigned char), 1, f);
    fclose(f);

    // Conversion to double floating point
    for (i = 0; i < sizx * sizy; i++)
      *(fRGB + i) = ((double)*(tmp + i)) / 255.0;
    free(tmp);
    im->rgbdata = (void *)fRGB;

    return (im);
  }

  fprintf(stderr, "Unable to allocate memory for image structure\n");
  return (NULL);
}

struct image *newImage(int size_x, int size_y)
{
  // Allocates and returns a new image with all zeros. This allocates a double
  // precision floating point image! MIND the difference with the raytracer
  // code that uses 24bpp images.
  struct image *im;

  im = (struct image *)calloc(1, sizeof(struct image));
  if (im != NULL)
  {
    im->rgbdata = NULL;
    im->sx = size_x;
    im->sy = size_y;
    im->rgbdata = (void *)calloc(size_x * size_y * 3, sizeof(double));
    if (im->rgbdata != NULL)
      return (im);
  }
  fprintf(stderr, "Unable to allocate memory for new image\n");
  return (NULL);
}

void imageOutput(struct image *im, const char *filename)
{
  // Writes out a .ppm file from the image data contained in 'im'.
  // Note that Windows typically doesn't know how to open .ppm
  // images. Use Gimp or any other seious image processing
  // software to display .ppm images.
  // Also, note that because of Windows file format management,
  // you may have to modify this file to get image output on
  // Windows machines to work properly.
  //

  FILE *f;
  unsigned char *bits24;
  double *rgbIm;

  if (im != NULL)
    if (im->rgbdata != NULL)
    {
      rgbIm = (double *)im->rgbdata;
      bits24 = (unsigned char *)calloc(im->sx * im->sy * 3, sizeof(unsigned char));
      for (int i = 0; i < im->sx * im->sy * 3; i++)
        *(bits24 + i) = (unsigned char)(255.0 * (*(rgbIm + i)));
      f = fopen(filename, "wb+");
      if (f == NULL)
      {
        fprintf(stderr, "Unable to open file %s for output! No image written\n", filename);
        return;
      }
      fprintf(f, "P6\n");
      fprintf(f, "# Output from PathTracer.c\n");
      fprintf(f, "%d %d\n", im->sx, im->sy);
      fprintf(f, "255\n");
      fwrite(bits24, im->sx * im->sy * 3 * sizeof(unsigned char), 1, f);
      fclose(f);
      return;

      free(bits24);
    }
  fprintf(stderr, "imageOutput(): Specified image is empty. Nothing output\n");
}

void deleteImage(struct image *im)
{
  // De-allocates memory reserved for the image stored in 'im'
  if (im != NULL)
  {
    if (im->rgbdata != NULL)
      free(im->rgbdata);
    free(im);
  }
}

void dataOutput(double *im, int sx, char *name)
{
  FILE *f;
  double *imT;
  double HDRhist[1000];
  int i, j;
  double mx, mi, biw, pct;
  unsigned char *bits24;
  char pfmname[1024];

  imT = (double *)calloc(sx * sx * 3, sizeof(double));
  memcpy(imT, im, sx * sx * 3 * sizeof(double));
  strcpy(&pfmname[0], name);
  strcat(&pfmname[0], ".pfm");

  // Output the floating point data so we can post-process externally
  f = fopen(pfmname, "w");
  fprintf(f, "PF\n");
  fprintf(f, "%d %d\n", sx, sx);
  fprintf(f, "%1.1f\n", -1.0);
  fwrite(imT, sx * sx * 3 * sizeof(double), 1, f);
  fclose(f);

  // Post processing HDR map - find reasonable cutoffs for normalization
  for (j = 0; j < 1000; j++)
    HDRhist[j] = 0;

  mi = 10e6;
  mx = -10e6;
  for (i = 0; i < sx * sx * 3; i++)
  {
    if (*(imT + i) < mi)
      mi = *(imT + i);
    if (*(imT + i) > mx)
      mx = *(imT + i);
  }

  for (i = 0; i < sx * sx * 3; i++)
  {
    *(imT + i) = *(imT + i) - mi;
    *(imT + i) = *(imT + i) / (mx - mi);
  }
  fprintf(stderr, "Image stats: Minimum=%f, maximum=%f\n", mi, mx);
  biw = 1.000001 / 1000.0;
  // Histogram
  for (i = 0; i < sx * sx * 3; i++)
  {
    for (j = 0; j < 1000; j++)
      if (*(imT + i) >= (biw * j) && *(imT + i) < (biw * (j + 1)))
      {
        HDRhist[j]++;
        break;
      }
  }

  pct = .005 * (sx * sx * 3);
  mx = 0;
  for (j = 5; j < 990; j++)
  {
    mx += HDRhist[j];
    if (HDRhist[j + 5] - HDRhist[j - 5] > pct)
      break;
    if (mx > pct)
      break;
  }
  mi = (biw * (.90 * j));

  for (j = 990; j > 5; j--)
  {
    if (HDRhist[j - 5] - HDRhist[j + 5] > pct)
      break;
  }
  mx = (biw * (j + (.25 * (999 - j))));

  fprintf(stderr, "Limit values chosen at min=%f, max=%f... normalizing image\n", mi, mx);

  for (i = 0; i < sx * sx * 3; i++)
  {
    *(imT + i) = *(imT + i) - mi;
    *(imT + i) = *(imT + i) / (mx - mi);
    if (*(imT + i) < 0.0)
      *(imT + i) = 0.0;
    if (*(imT + i) > 1.0)
      *(imT + i) = 1.0;
    *(imT + i) = pow(*(imT + i), .75);
  }

  bits24 = (unsigned char *)calloc(sx * sx * 3, sizeof(unsigned char));
  for (int i = 0; i < sx * sx * 3; i++)
    *(bits24 + i) = (unsigned char)(255.0 * (*(imT + i)));
  f = fopen(name, "wb+");
  if (f == NULL)
  {
    fprintf(stderr, "Unable to open file %s for output! No image written\n", name);
    return;
  }
  fprintf(f, "P6\n");
  fprintf(f, "# Output from PathTracer.c\n");
  fprintf(f, "%d %d\n", sx, sx);
  fprintf(f, "255\n");
  fwrite(bits24, sx * sx * 3 * sizeof(unsigned char), 1, f);
  fclose(f);
  free(bits24);
  free(imT);
  return;
}

void cleanup(struct object3D *o_list, struct textureNode *t_list)
{
  // De-allocates memory reserved for the object list and for any loaded textures
  // Note that *YOU* must de-allocate any memory reserved for images
  // rendered by the raytracer.
  struct object3D *p, *q;
  struct textureNode *t, *u;

  p = o_list; // De-allocate all memory from objects in the list
  while (p != NULL)
  {
    q = p->next;
    free(p);
    p = q;
  }

  t = t_list; // Delete texture Images
  while (t != NULL)
  {
    u = t->next;
    if (t->im->rgbdata != NULL)
      free(t->im->rgbdata);
    free(t->im);
    free(t);
    t = u;
  }
}
