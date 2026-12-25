/******************************************************************************
* Copyright (c) 2019, Hobu Inc. (info@hobu.co)
*
* All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following
* conditions are met:
*
*     * Redistributions of source code must retain the above copyright
*       notice, this list of conditions and the following disclaimer.
*     * Redistributions in binary form must reproduce the above copyright
*       notice, this list of conditions and the following disclaimer in
*       the documentation and/or other materials provided
*       with the distribution.
*     * Neither the name of Hobu, Inc. nor the
*       names of its contributors may be used to endorse or promote
*       products derived from this software without specific prior
*       written permission.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
* "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
* LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
* FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
* COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
* INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
* BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
* OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
* AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
* OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
* OF SUCH DAMAGE.
****************************************************************************/

#include <pdal/pdal_test_main.hpp>

#include <pdal/StageFactory.hpp>
#include <pdal/PointView.hpp>
#include <pdal/util/FileUtils.hpp>
#include <io/BufferReader.hpp>


#include <vector>

#include "Support.hpp"

// NOTE: The test data has an accompanying jpg that depicts the points,
//  their triangulation and the interesting barycentric calculation.

namespace pdal
{

TEST(HAGFilterTest, delaunay)
{
    Options ro;
    ro.add("filename", Support::datapath("filters/hagtest.txt"));

    StageFactory factory;
    Stage& r = *(factory.createStage("readers.text"));
    r.setOptions(ro);

    Options fo;
    fo.add("count", 10);
    Stage& f = *(factory.createStage("filters.hag_delaunay"));
    f.setInput(r);
    f.setOptions(fo);

    PointTable t1;
    f.prepare(t1);
    PointViewSet s = f.execute(t1);
    PointViewPtr v = *s.begin();

    for (PointId i = 0; i < v->size(); ++i)
    {
        double x = v->getFieldAs<double>(Dimension::Id::X, i);
        double y = v->getFieldAs<double>(Dimension::Id::Y, i);
        double z = v->getFieldAs<double>(Dimension::Id::Z, i);
        double hag = v->getFieldAs<double>(Dimension::Id::HeightAboveGround, i);
        uint8_t c = v->getFieldAs<uint8_t>(Dimension::Id::Classification, i);
        if (c == ClassLabel::Ground)
            EXPECT_EQ(hag, 0);
        auto check = [&x, &y, &z, &hag](double xv, double yv, double zv,
                                        double hagv)
        {
            EXPECT_EQ(x, xv) << "Bad X Value";
            EXPECT_EQ(y, yv) << "Bad Y Value";
            EXPECT_EQ(z, zv) << "Bad Z Value";
            EXPECT_EQ(hag, hagv) << "Bad HAG Value";
        };

        if (i == 0)
            check (-2, 4, 20, 10);
        if (i == 1)
            check(4, 1, 20, 11);
        if (i == 2)
            check(2, 3, 20, 14);
        if (i == 3)
            check(4, 4, 20, 16);
    }
}

TEST(HAGFilterTest, neighbors)
{
    Options ro;
    ro.add("filename", Support::datapath("filters/hagtest.txt"));

    StageFactory factory;
    Stage& r = *(factory.createStage("readers.text"));
    r.setOptions(ro);

    Options fo;
    fo.add("count", 2);
    Stage& f = *(factory.createStage("filters.hag_nn"));
    f.setInput(r);
    f.setOptions(fo);

    PointTable t1;
    f.prepare(t1);
    PointViewSet s = f.execute(t1);
    PointViewPtr v = *s.begin();

    for (PointId i = 0; i < v->size(); ++i)
    {
        double x = v->getFieldAs<double>(Dimension::Id::X, i);
        double y = v->getFieldAs<double>(Dimension::Id::Y, i);
        double z = v->getFieldAs<double>(Dimension::Id::Z, i);
        double hag = v->getFieldAs<double>(Dimension::Id::HeightAboveGround, i);
        uint8_t c = v->getFieldAs<uint8_t>(Dimension::Id::Classification, i);
        if (c == ClassLabel::Ground)
            EXPECT_EQ(hag, 0);
        auto check = [&x, &y, &z, &hag](double xv, double yv, double zv,
                                        double hagv)
        {
            EXPECT_EQ(x, xv) << "Bad X Value";
            EXPECT_EQ(y, yv) << "Bad Y Value";
            EXPECT_EQ(z, zv) << "Bad Z Value";
            EXPECT_DOUBLE_EQ(hag, hagv) << "Bad HAG Value";
        };

        if (i == 0)
            check (-2, 4, 20, 10);
        if (i == 1)
            check(4, 1, 20, 10);
        if (i == 2)
            check(2, 3, 20, 14.8);
        if (i == 3)
            check(4, 4, 20, 15);
    }
}

TEST(HAGFilterTest, closest)
{
    Options ro;
    ro.add("filename", Support::datapath("filters/hagtest.txt"));

    StageFactory factory;
    Stage& r = *(factory.createStage("readers.text"));
    r.setOptions(ro);

    Options fo;
    fo.add("count", 1);
    Stage& f = *(factory.createStage("filters.hag_nn"));
    f.setInput(r);
    f.setOptions(fo);

    PointTable t1;
    f.prepare(t1);
    PointViewSet s = f.execute(t1);
    PointViewPtr v = *s.begin();

    for (PointId i = 0; i < v->size(); ++i)
    {
        double x = v->getFieldAs<double>(Dimension::Id::X, i);
        double y = v->getFieldAs<double>(Dimension::Id::Y, i);
        double z = v->getFieldAs<double>(Dimension::Id::Z, i);
        double hag = v->getFieldAs<double>(Dimension::Id::HeightAboveGround, i);
        uint8_t c = v->getFieldAs<uint8_t>(Dimension::Id::Classification, i);
        if (c == ClassLabel::Ground)
            EXPECT_EQ(hag, 0);
        auto check = [&x, &y, &z, &hag](double xv, double yv, double zv,
                                        double hagv)
        {
            EXPECT_EQ(x, xv) << "Bad X Value";
            EXPECT_EQ(y, yv) << "Bad Y Value";
            EXPECT_EQ(z, zv) << "Bad Z Value";
            EXPECT_DOUBLE_EQ(hag, hagv) << "Bad HAG Value";
        };

        if (i == 0)
            check (-2, 4, 20, 10);
        if (i == 1)
            check(4, 1, 20, 10);
        if (i == 2)
            check(2, 3, 20, 16);
        if (i == 3)
            check(4, 4, 20, 16);
    }
}

// Should add tests for exact match in neighbors case and for
// max_distance in neighbors case.

namespace
{

// A 10 x 10 m DEM, 1 m pixels, covering (0, 0) to (10, 10), every pixel
// 10.0 except the one covering (5.5, 4.5), which is NoData.
std::string makeHagDem()
{
    std::string path(Support::temppath("hag_dem_test.tif"));
    FileUtils::deleteFile(path);

    PointTable table;
    table.layout()->registerDims(
        {Dimension::Id::X, Dimension::Id::Y, Dimension::Id::Z});
    PointViewPtr view(new PointView(table));
    BufferReader reader;
    reader.addView(view);

    StageFactory factory;
    Stage& w = *(factory.createStage("writers.gdal"));
    Options opts;
    opts.add("filename", path);
    opts.add("resolution", 1.0);
    opts.add("radius", 0.5);
    opts.add("output_type", "mean");
    opts.add("data_type", "double");
    opts.add("nodata", -9999.0);
    opts.add("origin_x", 0.0);
    opts.add("origin_y", 0.0);
    opts.add("width", 10);
    opts.add("height", 10);
    w.setOptions(opts);
    w.setInput(reader);
    w.prepare(table);

    PointId id = 0;
    for (int row = 0; row < 10; ++row)
        for (int col = 0; col < 10; ++col)
        {
            // Leave the pixel covering (5.5, 4.5) empty: NoData.
            if (col == 5 && row == 4)
                continue;
            view->setField(Dimension::Id::X, id, col + 0.5);
            view->setField(Dimension::Id::Y, id, row + 0.5);
            view->setField(Dimension::Id::Z, id, 10.0);
            ++id;
        }
    w.execute(table);
    return path;
}

// HAG of points (2.5, 2.5, 9.0), (3.5, 3.5, 10.0), (4.5, 7.5, 11.5) and
// (5.5, 4.5, 12.0), the last over the NoData pixel.
std::vector<double> runHagDem(const Options& extra)
{
    std::string dem = makeHagDem();

    PointTable table;
    table.layout()->registerDims({Dimension::Id::X, Dimension::Id::Y,
        Dimension::Id::Z, Dimension::Id::Classification});
    PointViewPtr view(new PointView(table));
    BufferReader reader;
    reader.addView(view);

    StageFactory factory;
    Stage& f = *(factory.createStage("filters.hag_dem"));
    Options opts(extra);
    opts.add("raster", dem);
    f.setOptions(opts);
    f.setInput(reader);
    f.prepare(table);

    const double pts[4][3] = { { 2.5, 2.5, 9.0 }, { 3.5, 3.5, 10.0 },
        { 4.5, 7.5, 11.5 }, { 5.5, 4.5, 12.0 } };
    for (PointId i = 0; i < 4; ++i)
    {
        view->setField(Dimension::Id::X, i, pts[i][0]);
        view->setField(Dimension::Id::Y, i, pts[i][1]);
        view->setField(Dimension::Id::Z, i, pts[i][2]);
        view->setField(Dimension::Id::Classification, i,
            ClassLabel::Unclassified);
    }
    PointViewSet s = f.execute(table);
    PointViewPtr out = *s.begin();

    std::vector<double> hag;
    for (PointId i = 0; i < out->size(); ++i)
        hag.push_back(out->getFieldAs<double>(Dimension::Id::HeightAboveGround, i));
    FileUtils::deleteFile(dem);
    return hag;
}

} // unnamed namespace

// By default, points below the DEM get negative HAG.
TEST(HAGFilterTest, dem_default_no_clamp)
{
    std::vector<double> hag = runHagDem(Options());
    ASSERT_EQ(hag.size(), 4u);
    EXPECT_DOUBLE_EQ(hag[0], -1.0);
    EXPECT_DOUBLE_EQ(hag[1], 0.0);
    EXPECT_DOUBLE_EQ(hag[2], 1.5);
    EXPECT_DOUBLE_EQ(hag[3], 0.0);  // nodata_hag
}

TEST(HAGFilterTest, dem_clamps)
{
    Options opts;
    opts.add("min_clamp", 0.0);
    opts.add("max_clamp", 1.0);
    opts.add("nodata_hag", -1.0);
    std::vector<double> hag = runHagDem(opts);
    ASSERT_EQ(hag.size(), 4u);
    EXPECT_DOUBLE_EQ(hag[0], 0.0);
    EXPECT_DOUBLE_EQ(hag[1], 0.0);
    EXPECT_DOUBLE_EQ(hag[2], 1.0);
    EXPECT_DOUBLE_EQ(hag[3], -1.0);
}

} // namespace pdal
