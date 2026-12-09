void buildScene(void)
{
    //render 100 bunnies
    struct object3D *o;

    for (int row = 0; row < 10; row++)
    {
        for (int col = 0; col < 10; col++)
        {
            o = newMesh("assets/stanford-bunny.obj", 1.0, 0.0, 0,0.7, 0.7, 0.7, 0.0, 1.4);
            Scale(o, 10, 10, 10);
            Translate(o, (col - 4.5) * 1.8, (row - 4.5) * 1.8, 5.0);
            invert(&o->T[0][0], &o->Tinv[0][0]);
            insertObject(o, &object_list);
        }
    }
    o = newPlane(1.0, 0.0, 0.0,
                 1.0, 1.0, 1.0, 0.0, 1.54);
    Scale(o, 4.0, 2.0, 1.0);
    RotateX(o, PI / 2);
    Translate(o, 0.0, 10.0, 1.0);
    invert(&o->T[0][0], &o->Tinv[0][0]);
    o->isLightSource = 1;
    insertObject(o, &object_list);
}