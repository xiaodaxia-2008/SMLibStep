// SPDX-License-Identifier: Apache-2.0
#include "test_helpers.h"

#include <SmApiPrimitives.h>

using smlib_step_test::CheckRoundTrip;

TEST_CASE("Primitive round-trip: Box")
{
    SmBrep* box = nullptr;
    REQUIRE(SmApiCreateBox(SmVector3d(0, 0, 0), 10.0, 20.0, 30.0, box) == SM_SUCCESS);
    CheckRoundTrip("Box", box, 6000.0, 0.01, true);
    delete box;
}

TEST_CASE("Primitive round-trip: Cylinder")
{
    SmBrep* cyl = nullptr;
    REQUIRE(SmApiCreateCylinder(SmVector3d(0, 0, 0), 5.0, 20.0, cyl) == SM_SUCCESS);
    CheckRoundTrip("Cylinder", cyl, 3.141592653589793 * 25.0 * 20.0, 0.05, true);
    delete cyl;
}

TEST_CASE("Primitive round-trip: Cone")
{
    SmBrep* cone = nullptr;
    REQUIRE(SmApiCreateCone(SmVector3d(0, 0, 0), 6.0, 2.0, 15.0, cone) == SM_SUCCESS);
    CheckRoundTrip("Cone", cone, (3.141592653589793 * 15.0 / 3.0) * (36.0 + 12.0 + 4.0), 0.05, true);
    delete cone;
}

TEST_CASE("Primitive round-trip: Sphere")
{
    SmBrep* sph = nullptr;
    REQUIRE(SmApiCreateSphere(SmVector3d(0, 0, 0), 8.0, sph) == SM_SUCCESS);
    CheckRoundTrip("Sphere", sph, (4.0 / 3.0) * 3.141592653589793 * 512.0, 0.05, true);
    delete sph;
}

TEST_CASE("Primitive round-trip: Torus")
{
    SmBrep* torus = nullptr;
    REQUIRE(SmApiCreateTorus(SmVector3d(0, 0, 0), 10.0, 3.0, torus) == SM_SUCCESS);
    CheckRoundTrip("Torus", torus, 2.0 * 3.141592653589793 * 3.141592653589793 * 10.0 * 9.0, 0.05, true);
    delete torus;
}
