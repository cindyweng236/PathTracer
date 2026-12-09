void buildScene(void)
{
    struct object3D *o;
    struct point3D p;

    // Pumpkin
    
    double R_scale = 5.5;
    struct object3D *pumpkin = newPumpkin(0.6, 0.1, 0.3, 0.5, 0.45, 0.06, 1.5, 1.5, 0);
    Scale(pumpkin, R_scale, 2.7, R_scale);
    RotateX(pumpkin, PI / 2);
    Translate(pumpkin, 0, -2, 5);
    invert(&pumpkin->T[0][0], &pumpkin->Tinv[0][0]);
    insertObject(pumpkin, &object_list);

    // stem
    o = newCyl(0.6, 0.4, 0, 0.1, 0.2, 0.0025, 0.129, 1.5);
    Scale(o, .5, 0.8, .5);
    RotateX(o, -PI / 2);
    Translate(o, 0, 3.4, 5);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    // meshes
    int n_rabbits = 14;
    double angle = PI / n_rabbits * 2;
    double radius = 8;

    double t_x = 0;
    double t_y = -2 -1;
    double t_z = 5;

    for (int i = 0; i < n_rabbits; i++)
    {
        double currAngle = i * angle;
        double x = cos(currAngle) * radius + t_x;
        double z = sin(currAngle) * radius + t_z;
        double y = -3 + t_y;
        // rabbit
        o = newMesh("assets/stanford-bunny.obj", 0.3, 0.3, .4, .8, .8, .8, 0, 1.54, 0);
        RotateY(o, -currAngle + PI);
        Scale(o, 12, 12, 12);
        Translate(o, x, y, z);
        invert(&o->T[0][0], &o->Tinv[0][0]);
        insertObject(o, &object_list);
    }

    // bubbles
    int n_bubbles = 12;
    angle = PI/n_bubbles * 2;
    radius = 13;
    double h = 3;
    for(int i = 0; i< n_bubbles; i++){
        double r = radius * (n_bubbles - i + 1) / (n_bubbles);
        double currAngle = i * angle;
        double x = cos(currAngle * 0.9) * r + t_x ;
        double z = sin(currAngle*3) * r + t_z;
        double y = h * (currAngle*4 / (2*PI)) + t_y - 1;

        o = newSphere(0.0, 0.5, 0.5, .99, .99, .99, .01, 1.54, 0.03);
        Scale(o, 1.5, 1.5, 1.5);
        Translate(o, x, y, z);
        invert(&o->T[0][0], &o->Tinv[0][0]);
        insertObject(o, &object_list);
    }

    // box
    o = newPlane(0.2, 0.8, 0.0, 0, .1, .25, .05, 1.4); // Left
    Scale(o, 20, 20, 20);
    RotateY(o, -PI / 2);
    Translate(o, -10, 0, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newPlane(0.2, 0.8, 0.0, 0, .1, .25, .05, 1.4); // Right
    Scale(o, 20, 20, 20);
    RotateY(o, PI / 2);
    Translate(o, 10, 0, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newPlane(0.2, 0.8, 0.0, 0, .1, .25, .05, 1.4); // Back
    Scale(o, 20, 20, 20);
    Translate(o, 0, 0, 15);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newPlane(0.2, 0.8, 0.0, 0, .1, .25, .02, 1.4); // Bottom
    Scale(o, 20, 20, 20);
    RotateX(o, -PI / 2);
    Translate(o, 0, -10, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newPlane(0.2, 0.8, 0.0, 0, .1, .25, .05, 1.4); // Top
    Scale(o, 20, 20, 20);
    RotateX(o, PI / 2);
    Translate(o, 0, 10, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    // black spheres along the ribs
    for (int i = 0; i < 12; i++)
    {
        // smaller spheres
        int num_small_spheres = 16;
        double offset_angles[2] = {7.5 / 180 * PI, -7.5 / 180 * PI};
        double small_sphere_inward_factor = 1.15;
        double theta = PI / 6 * i;
        for (int k = 0; k < 2; k++)
        {
            double theta2 = theta + offset_angles[k];

            for (int j = 0; j < num_small_spheres; j++)
            {
                if (j == 0 || j == num_small_spheres - 1)
                {
                    continue;
                }
                double t = (double)j / (num_small_spheres - 1);
                double z = -1 + t * (1 - (-1));

                double r = (1.0 + 0.1 * cos(12 * theta2)) * (1.0 + 0.3 * z) * sqrt(1.0 - z * z);
                struct point3D surfacePoint = {
                    r * cos(theta2) * small_sphere_inward_factor,
                    r * sin(theta2) * small_sphere_inward_factor,
                    z,
                    1};

                matVecMult(pumpkin->T, &surfacePoint);

                o = newSphere(0.6, 0.2, 0.2, 0.1, 0.1, 0.1, 0.129, 1.5, 0.1);
                Scale(o, 0.15, 0.15, 0.15);
                Translate(o, surfacePoint.px, surfacePoint.py, surfacePoint.pz);
                invert(&o->T[0][0], &o->Tinv[0][0]);
                insertObject(o, &object_list);
            }
        }
    }

    // Planar light source at top
    o = newPlane(1.00, 0.00, 0.0, 1, 1, 1, 0.0, 1.54, 0);
    Scale(o, 2, 2, 2);
    RotateX(o, PI / 2);
    Translate(o, 0, 9.8, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);

    o = newPlane(1.00, 0.00, 0.0, 1.0, 1.0, 1.0, 0.0, 1.54, 0);
    Scale(o, 1, 1, 1);
    RotateY(o, -PI / 2);
    RotateZ(o, -PI / 4);
    Translate(o, 7, -7, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);

    o = newPlane(1.00, 0.00, 0.0, 1.0, 1.0, 1.0, 0.0, 1.54, 0);
    Scale(o, 1, 1, 1);
    RotateY(o, PI / 2);
    RotateZ(o, PI / 4);
    Translate(o, -7, -7, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);
}