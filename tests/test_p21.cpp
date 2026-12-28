// SPDX-License-Identifier: Apache-2.0
#include <doctest/doctest.h>

#include "assembly.h"
#include "colors.h"
#include "step_p21.h"

#include <string>

TEST_CASE("P21 header, units, colors and assembly parsing")
{
    const std::string sample = R"(
ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Test model'),'2;1');
FILE_NAME('sample.stp','2026-12-28T00:00:00',('author'),('org'),'proc','orig','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=COLOUR_RGB('red',1.0,0.2,0.1);
#4=FILL_AREA_STYLE_COLOUR('',#3);
#5=FILL_AREA_STYLE('',(#4));
#6=SURFACE_STYLE_FILL_AREA(#5);
#7=SURFACE_SIDE_STYLE('',(#6));
#8=SURFACE_STYLE_USAGE(.BOTH.,#7);
#9=PRESENTATION_STYLE_ASSIGNMENT((#8));
#10=CARTESIAN_POINT('',(1.,2.,3.));
#11=STYLED_ITEM('style',(#9),#10);
ENDSEC;
END-ISO-10303-21;
)";
    std::string err;
    const auto model = smlib_step::p21::Parse(sample, &err);
    CHECK(err.empty());
    CHECK(model.header.name == "sample.stp");
    CHECK(model.header.schema == "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF");
    CHECK(model.units.length_name == "mm");
    CHECK(model.units.length_to_mm == doctest::Approx(1.0));
    CHECK(model.units.angle_name == "rad");

    const auto colors = smlib_step::ExtractStepColors(model);
    REQUIRE(colors.count(10) == 1);
    CHECK(colors.at(10).r == doctest::Approx(1.0f));
    CHECK(colors.at(10).g == doctest::Approx(0.2f));
    CHECK(colors.at(10).b == doctest::Approx(0.1f));

    const auto links = smlib_step::ExtractAssemblyLinks(model);
    CHECK(links.empty());
}
