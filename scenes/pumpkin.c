void buildScene(void)
{
    struct object3D *o;
    struct point3D p;

    // Pumpkin
    
    double R_scale = 2.7;
    struct object3D *pumpkin = newPumpkin(0.6, 0.1, 0.3, 0.5, 0.45, 0.06, 1.5, 1.5, 0);
    Scale(pumpkin, R_scale, 2.7, R_scale);
    RotateX(pumpkin, PI / 2);
    Translate(pumpkin, 0, 0, 0);
    invert(&pumpkin->T[0][0], &pumpkin->Tinv[0][0]);
    insertObject(pumpkin, &object_list);

    // Planar light source at top
    o = newPlane(1.00, 0.00, 0.0, 1, 1, 1, 0.0, 1.54, 0);
    Scale(o, 2, 2, 2);
    RotateX(o, PI / 2);
    Translate(o, 0, 7, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);

    o = newPlane(1.00, 0.00, 0.0, 1.0, 1.0, 1.0, 0.0, 1.54, 0);
    Scale(o, 1, 1, 1);
    RotateY(o, -PI / 2);
    RotateZ(o, -PI / 4);
    Translate(o, 5, -5, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);

    o = newPlane(1.00, 0.00, 0.0, 1.0, 1.0, 1.0, 0.0, 1.54, 0);
    Scale(o, 1, 1, 1);
    RotateY(o, PI / 2);
    RotateZ(o, PI / 4);
    Translate(o, -5, -5, 0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);
}