/******************************************************************************
* Copyright (c) 2026, Rozin Abbas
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
*     * Neither the name of Hobu, Inc. or Flaxen Geo Consulting nor the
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

#include <filters/DBSCANFilter.hpp>
#include <filters/SplitterFilter.hpp>
#include <io/BufferReader.hpp>

using namespace pdal;

TEST(DBSCANFilterTest, clusterLabels)
{
    using namespace Dimension;

    const struct
    {
        double eps;
        int min_points;
        int64_t labels[10];
    } cases[] = {
        {1, 4, {0, 0, 0, 0, 0, 1, 1, 1, 1, -1}},
        {1, 1, {0, 0, 0, 0, 0, 0, 0, 0, 0, 1}},
        {20, 4, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}}
    };

    for (const auto& c : cases)
    {
        SCOPED_TRACE(::testing::Message() << "eps=" << c.eps
            << ", min_points=" << c.min_points);
        PointTable table;
        table.layout()->registerDims({Id::X, Id::Y, Id::Z});
        BufferReader reader;
        Options opts;
        opts.add("eps", c.eps);
        opts.add("min_points", c.min_points);
        DBSCANFilter filter;
        filter.setInput(reader);
        filter.setOptions(opts);
        filter.prepare(table);

        // With eps=1 and min_points=4, the origin starts as noise and joins
        // the left group. With min_points=1 it connects both groups, leaving
        // the last point in its own cluster. At eps=20 all points connect.
        const double x[] = {0, -.75, -1.5, -1.5, -1.5, .75, 1.5, 1.5, 1.5, 10};
        PointViewPtr view(new PointView(table));
        for (PointId i = 0; i < 10; ++i)
        {
            view->setField(Id::X, i, x[i]);
            view->setField(Id::Y, i, 0);
            view->setField(Id::Z, i, 0);
        }
        reader.addView(view);

        PointViewSet views = filter.execute(table);
        ASSERT_EQ(1u, views.size());
        PointViewPtr out = *views.begin();
        ASSERT_EQ(10u, out->size());
        for (PointId i = 0; i < out->size(); ++i)
            EXPECT_EQ(c.labels[i], out->getFieldAs<int64_t>(Id::ClusterID, i));
    }
}

TEST(DBSCANFilterTest, sharedBorder)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});
    BufferReader reader;
    Options opts;
    opts.add("eps", 1.0);
    opts.add("min_points", 4);
    DBSCANFilter filter;
    filter.setInput(reader);
    filter.setOptions(opts);
    filter.prepare(table);

    // Expansion from x=3 reaches the origin through several core points.
    // The origin sees only itself and +/-0.75. It belongs to the first
    // cluster and must neither join the two groups nor change labels.
    const double x[] = {3, 3, 3, 2.25, 1.5, 1.5, .75,
        0, -.75, -1.5, -1.5, -1.5};
    PointViewPtr view(new PointView(table));
    for (PointId i = 0; i < 12; ++i)
    {
        view->setField(Id::X, i, x[i]);
        view->setField(Id::Y, i, 0);
        view->setField(Id::Z, i, 0);
    }
    reader.addView(view);

    PointViewSet views = filter.execute(table);
    ASSERT_EQ(1u, views.size());
    PointViewPtr out = *views.begin();
    ASSERT_EQ(12u, out->size());
    for (PointId i = 0; i < out->size(); ++i)
        EXPECT_EQ(i < 8 ? 0 : 1, out->getFieldAs<int64_t>(Id::ClusterID, i));
}

TEST(DBSCANFilterTest, selectedDimensions)
{
    using namespace Dimension;

    const struct
    {
        const char* dimensions;
        int64_t labels[8];
    } cases[] = {
        {"X,Y", {0, 0, 0, 0, 0, 0, 0, 0}},
        {nullptr, {0, 0, 0, 0, 1, 1, 1, 1}},
        {"X,Y,Intensity", {0, 0, 1, 1, 0, 0, 1, 1}},
        {"X,Y,Z,Intensity", {0, 0, 1, 1, 2, 2, 3, 3}}
    };

    for (const auto& c : cases)
    {
        SCOPED_TRACE(c.dimensions ? c.dimensions : "default XYZ");
        PointTable table;
        table.layout()->registerDims({Id::X, Id::Y, Id::Z, Id::Intensity});
        BufferReader reader;
        Options opts;
        opts.add("min_points", 2);
        opts.add("eps", 10.0);
        if (c.dimensions)
            opts.add("dimensions", c.dimensions);
        DBSCANFilter filter;
        filter.setInput(reader);
        filter.setOptions(opts);
        filter.prepare(table);

        // Two Z levels and two intensity levels cross the same XY positions.
        PointViewPtr view(new PointView(table));
        for (PointId i = 0; i < 8; ++i)
        {
            view->setField(Id::X, i, i % 4);
            view->setField(Id::Y, i, 0);
            view->setField(Id::Z, i, i < 4 ? 0 : 30);
            view->setField(Id::Intensity, i, i % 4 < 2 ? 0 : 30);
        }
        reader.addView(view);

        PointViewSet views = filter.execute(table);
        ASSERT_EQ(1u, views.size());
        PointViewPtr out = *views.begin();
        ASSERT_EQ(8u, out->size());
        for (PointId i = 0; i < out->size(); ++i)
            EXPECT_EQ(c.labels[i], out->getFieldAs<int64_t>(Id::ClusterID, i));
    }
}

TEST(DBSCANFilterTest, splitViews)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});
    BufferReader reader;
    Options splitOpts;
    splitOpts.add("length", 10.0);
    SplitterFilter splitter;
    splitter.setInput(reader);
    splitter.setOptions(splitOpts);

    Options opts;
    opts.add("min_points", 2);
    DBSCANFilter filter;
    filter.setInput(splitter);
    filter.setOptions(opts);
    filter.prepare(table);

    // The first tile has two pairs. The second has one pair and noise.
    const double x[] = {0, .25, 3, 3.25, 20, 20.25, 23};
    PointViewPtr view(new PointView(table));
    for (PointId i = 0; i < 7; ++i)
    {
        view->setField(Id::X, i, x[i]);
        view->setField(Id::Y, i, 0);
        view->setField(Id::Z, i, 0);
    }
    reader.addView(view);

    PointViewSet views = filter.execute(table);
    ASSERT_EQ(2u, views.size());
    PointViewPtr first = *views.begin();
    PointViewPtr second = *views.rbegin();
    if (first->size() == 3)
        first.swap(second);
    ASSERT_EQ(4u, first->size());
    ASSERT_EQ(3u, second->size());
    const int64_t first_labels[] = {0, 0, 1, 1};
    const int64_t second_labels[] = {0, 0, -1};
    for (PointId i = 0; i < first->size(); ++i)
        EXPECT_EQ(first_labels[i], first->getFieldAs<int64_t>(Id::ClusterID, i));
    for (PointId i = 0; i < second->size(); ++i)
        EXPECT_EQ(second_labels[i], second->getFieldAs<int64_t>(Id::ClusterID, i));
}

TEST(DBSCANFilterTest, pipelineSkipsEmptyView)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});
    BufferReader reader;
    DBSCANFilter filter;
    filter.setInput(reader);
    filter.prepare(table);

    reader.addView(PointViewPtr(new PointView(table)));
    PointViewPtr view(new PointView(table));
    view->setField(Id::X, 0, 0);
    view->setField(Id::Y, 0, 0);
    view->setField(Id::Z, 0, 0);
    reader.addView(view);

    // The stage runner drops the empty view and the lone point is noise.
    PointViewSet views = filter.execute(table);
    ASSERT_EQ(1u, views.size());
    PointViewPtr out = *views.begin();
    ASSERT_EQ(1u, out->size());
    EXPECT_EQ(-1, out->getFieldAs<int64_t>(Id::ClusterID, 0));
}

TEST(DBSCANFilterTest, rejectsClusterIdDimension)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z, Id::ClusterID});
    BufferReader reader;
    Options opts;
    opts.add("dimensions", "X,Y,ClusterID");
    DBSCANFilter filter;
    filter.setInput(reader);
    filter.setOptions(opts);
    EXPECT_THROW(filter.prepare(table), pdal_error);
}
