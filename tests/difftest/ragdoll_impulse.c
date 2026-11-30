/* The game's Male2 rag-doll in free fall with the engine's world and bone settings, its forearm hit by several
   shot impulses in one step as a flak blast does. The game destroys a rag-doll once a joint opens by more than 1. */
#include <MeAssetDBXMLIO.h>
#include <MeAssetFactory.h>
#include <Mst.h>

#include "trace.h"

static MeReal worstJointGap(MeAssetInstance* ins)
{
    MeReal worst = 0;
    MeAIJointIt it;
    MdtConstraintID c;
    MeAssetInstanceInitJointIterator(ins, &it);
    while ((c = MeAssetInstanceGetNextJoint(&it)) != 0)
    {
        MeVector3 a, b, d;
        MdtConstraintBodyGetPosition(c, 0, a);
        MdtConstraintBodyGetPosition(c, 1, b);
        MeVector3Subtract(d, a, b);
        worst = MeVector3Magnitude(d) > worst ? MeVector3Magnitude(d) : worst;
    }
    return worst;
}

static void run(MeFAsset* asset, MeReal h, int hits)
{
    MstUniverseSizes sizes = MstUniverseDefaultSizes;
    MstUniverseID universe = MstUniverseCreate(&sizes);
    MdtWorldID world = MstUniverseGetWorld(universe);
    MeMatrix4 tm = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    MeAssetFactory* factory = MeAssetFactoryCreate(MstUniverseGetFramework(universe));
    MeAssetInstance* ins = MeAssetInstanceCreate(factory, asset, tm, 1, world, MstUniverseGetSpace(universe));
    char forearm[] = "bip01 l forearm";
    MdtBodyID hit = McdModelGetBody(MeAssetInstanceGetModel(ins, forearm));
    MeAIModelIt mit;
    McdModelID m;
    MeReal worst = 0;
    int i, k;

    /* KarmaSupport.cpp, KInitSkeletonKarma and xPawn's KarmaParamsSkel: gravity -950 in Karma units, gamma 6 per
       second, damping 0.15 and 0.05, and KBodySetInertiaTensor's floor, which the original MdtBodySetInertiaTensor
       also applies but this library does not. */
    MdtWorldSetEpsilon(world, 0.001f);
    MdtWorldSetGamma(world, 6 * h);
    MdtWorldSetGravity(world, 0, 0, -19);
    MeAssetInstanceInitModelIterator(ins, &mit);
    while ((m = MeAssetInstanceGetNextModel(&mit)) != 0)
    {
        MdtBodyID b = McdModelGetBody(m);
        MeMatrix3 I;
        MdtBodySetLinearVelocityDamping(b, 0.15f);
        MdtBodySetAngularVelocityDamping(b, 0.05f);
        MdtBodyEnableNonSphericalInertia(b);
        MdtBodyDisableCoriolisForce(b);
        MdtBodyGetInertiaTensor(b, I);
        for (k = 0; k < 3; ++k)
            I[k][k] = I[k][k] < 0.01f ? 0.01f : I[k][k];
        MdtBodySetInertiaTensor(b, I);
        MdtBodyEnable(b);
    }

    for (i = 0; i < 60; ++i)
    {
        MeReal gap;
        /* xPawn's RagShootStrength 8000 in Karma units, all on the one body the trace hit. */
        if (i == 5)
            for (k = 0; k < hits; ++k)
                MdtBodyAddImpulse(hit, 1.6f, 0, 0);
        MstUniverseStep(universe, h);
        gap = worstJointGap(ins);
        worst = gap > worst ? gap : worst;
    }
    printf("step %g hits %d worst joint gap %g\n", h, hits, worst);
    EXACT("step %g hits %d held %d", h, hits, worst < 1);

    /* No cleanup: the original MeAssetInstanceDestroy crashes on an owned instance, and the universe must not
       outlive it. */
}

int main(void)
{
    static const MeReal steps[] = {1.0f / 60, 0.04f};
    static const int hits[] = {0, 1, 3, 9};
    MeStream stream = MeStreamOpen(UT_KARMA_DATA "/Human.ka", kMeOpenModeRDONLY);
    MeAssetDB* db;
    MeAssetDBXMLInput* input;
    int s, n;

    if (!stream)
    {
        printf("skipped: %s not found\n", UT_KARMA_DATA "/Human.ka");
        return 77;
    }
    db = MeAssetDBCreate();
    input = MeAssetDBXMLInputCreate(db, NULL);
    MeAssetDBXMLInputRead(input, stream);
    MeAssetDBXMLInputDestroy(input);
    MeStreamClose(stream);

    for (s = 0; s < 2; ++s)
        for (n = 0; n < 4; ++n)
            run(MeAssetDBLookupAssetByName(db, "Male2"), steps[s], hits[n]);

    MeAssetDBDestroy(db);
    return 0;
}
