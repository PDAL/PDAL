/******************************************************************************
* Copyright (c) 2026, Bradley J Chambers (brad.chambers@gmail.com)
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

#include <limits>

#include <pdal/pdal_test_main.hpp>

#include <filters/LOFFilter.hpp>
#include <io/BufferReader.hpp>

#include "Support.hpp"

using namespace pdal;

namespace
{

// Run filters.lof with the given minpts on one view of XY points. The
// returned view refers to the table, so the caller must keep the table alive
// while using the view. Use a new table for each call.
PointViewPtr runLOF(PointTable& table,
    const std::vector<std::pair<double, double>>& xy, int minpts)
{
    using namespace Dimension;

    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    Options opts;
    opts.add("minpts", minpts);
    BufferReader reader;
    LOFFilter filter;
    filter.setInput(reader);
    filter.setOptions(opts);
    filter.prepare(table);

    // Add points only after prepare() has registered the filter's dimensions.
    PointViewPtr view(new PointView(table));
    for (PointId i = 0; i < xy.size(); ++i)
    {
        view->setField(Id::X, i, xy[i].first);
        view->setField(Id::Y, i, xy[i].second);
    }
    reader.addView(view);

    PointViewSet viewSet = filter.execute(table);
    EXPECT_EQ(1u, viewSet.size());
    return *viewSet.begin();
}

} // unnamed namespace

TEST(LOFFilterTest, multipleViews)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    Options opts;
    opts.add("minpts", 2);

    BufferReader reader;
    LOFFilter filter;
    filter.setInput(reader);
    filter.setOptions(opts);
    filter.prepare(table);

    // Two identical views of points spaced one unit apart along X. Each
    // point's second nearest neighbor is two units away at the ends of the
    // line and one unit away elsewhere.
    for (int v = 0; v < 2; ++v)
    {
        PointViewPtr view(new PointView(table));
        for (PointId i = 0; i < 10; ++i)
            view->setField(Id::X, i, i);
        reader.addView(view);
    }

    PointViewSet viewSet = filter.execute(table);
    ASSERT_EQ(2u, viewSet.size());
    for (PointViewPtr v : viewSet)
    {
        for (PointId i = 0; i < v->size(); ++i)
        {
            double expected = (i == 0 || i == v->size() - 1) ? 2.0 : 1.0;
            EXPECT_DOUBLE_EQ(expected, v->getFieldAs<double>(Id::NNDistance, i));
        }
    }
}

// Expected values follow Definitions 3-7 of Breunig et al. (2000), where a
// point's neighborhood does not include the point itself. They match
// scikit-learn's LocalOutlierFactor(n_neighbors=2) to within 6e-10. None of
// these neighborhoods has a tie at the k-distance, so the result does not
// depend on the order of the k-d tree.
TEST(LOFFilterTest, paperDefinitions)
{
    using namespace Dimension;

    PointTable table;
    PointViewPtr v = runLOF(table,
        {{0, 0}, {1, 0}, {0, 1.2}, {1.1, 1.0}, {0.5, 0.4}, {5, 5}}, 2);
    ASSERT_EQ(6u, v->size());

    const double kdist[] = {1.0, 1.0, 1.118033988749895, 1.004987562112089,
                            0.6403124237432849, 6.2801273872430325};
    const double lrd[] = {1.2192799195142885, 1.2192799195142885,
                          0.9701993085790804, 1.0790305150912551, 1.0,
                          0.16853859000186247};
    const double lof[] = {0.9100781059358212, 0.9100781059358212,
                          1.0714450611885766, 1.0283675431211512,
                          1.2192799195142885, 6.079408352851683};
    const double tol = 1e-9;

    for (PointId i = 0; i < v->size(); ++i)
    {
        EXPECT_NEAR(kdist[i], v->getFieldAs<double>(Id::NNDistance, i), tol);
        EXPECT_NEAR(lrd[i],
            v->getFieldAs<double>(Id::LocalReachabilityDistance, i), tol);
        EXPECT_NEAR(lof[i],
            v->getFieldAs<double>(Id::LocalOutlierFactor, i), tol);
    }
}

// Ten points spaced one unit apart along X, minpts = 2.
TEST(LOFFilterTest, line)
{
    using namespace Dimension;

    std::vector<std::pair<double, double>> xy;
    for (int i = 0; i < 10; ++i)
        xy.push_back({double(i), 0.0});
    PointTable table;
    PointViewPtr v = runLOF(table, xy, 2);
    ASSERT_EQ(10u, v->size());

    const double lrd[] = {2.0 / 3, 2.0 / 3, 1, 1, 1, 1, 1, 1, 2.0 / 3, 2.0 / 3};
    const double lof[] = {1.25, 1.25, 5.0 / 6, 1, 1, 1, 1, 5.0 / 6, 1.25, 1.25};
    const double tol = 1e-12;

    for (PointId i = 0; i < v->size(); ++i)
    {
        EXPECT_NEAR(lrd[i],
            v->getFieldAs<double>(Id::LocalReachabilityDistance, i), tol);
        EXPECT_NEAR(lof[i],
            v->getFieldAs<double>(Id::LocalOutlierFactor, i), tol);
    }
}

TEST(LOFFilterTest, minptsRange)
{
    std::vector<std::pair<double, double>> xy {{0, 0}, {1, 0}, {3, 0}};

    // minpts must be positive.
    PointTable t0;
    EXPECT_THROW(runLOF(t0, xy, 0), pdal_error);

    // Every point needs at least minpts other points in its view.
    PointTable t3;
    EXPECT_THROW(runLOF(t3, xy, 3), pdal_error);
    PointTable t10;
    EXPECT_THROW(runLOF(t10, xy, 10), pdal_error);

    PointTable table;
    PointViewPtr v = runLOF(table, xy, 2);
    EXPECT_DOUBLE_EQ(3.0, v->getFieldAs<double>(Dimension::Id::NNDistance, 0));
    EXPECT_DOUBLE_EQ(2.0, v->getFieldAs<double>(Dimension::Id::NNDistance, 1));
    EXPECT_DOUBLE_EQ(3.0, v->getFieldAs<double>(Dimension::Id::NNDistance, 2));
}

// A point with a NaN coordinate has no neighbors, so its neighborhood can't
// be filled.
TEST(LOFFilterTest, nanCoordinate)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<std::pair<double, double>> xy {{0, 0}, {2, 0}, {nan, 0}};

    PointTable table;
    EXPECT_THROW(runLOF(table, xy, 1), pdal_error);
}
