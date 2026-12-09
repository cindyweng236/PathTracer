void buildScene(void)
{
    struct object3D *o;

    o = newSphere(0.2, 0.0, 0.8, 1.0, 1.0, 1.0, 0.0, 1.52, 0);
    Scale(o, 2.5, 3.0, 3.0);
    Translate(o, 0.0, 0.0, 0.0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newSphere(0.2, 0.0, 0.8, 1.0, 1.0, 1.0, 0.0, 1.52, 0.03);
    Scale(o, 2.5, 3.0, 3.0);
    Translate(o, -6, 0.0, 0.0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newSphere(0.2, 0.0, 0.8, 1.0, 1.0, 1.0, 0.0, 1.52, 0.3);
    Scale(o, 2.5, 3, 3.0);
    Translate(o, 6, 0.0, 0.0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    insertObject(o, &object_list);

    o = newPlane(1.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 1.0, 0.0);
    Scale(o, 12, 1, 1.0);
    Translate(o, 1.5, 5.0, 9.0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);
}
