/******************************************************************************
 * Copyright (c) 2020, Bradley J. Chambers (brad.chambers@gmail.com)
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

#include <filters/MiniballFilter.hpp>
#include <io/BufferReader.hpp>
#include <pdal/Dimension.hpp>
#include <pdal/PointTable.hpp>
#include <pdal/PointView.hpp>
#include <pdal/pdal_test_main.hpp>

using namespace pdal;

TEST(MiniballFilterTest, BasicTest)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    BufferReader br;
    MiniballFilter filter;
    Options opts;
    opts.add("knn", 6);
    filter.setInput(br);
    filter.setOptions(opts);
    filter.prepare(table);

    PointViewPtr src(new PointView(table));
    src->setField(Dimension::Id::X, 0, 0.0);
    src->setField(Dimension::Id::Y, 0, 0.0);
    src->setField(Dimension::Id::Z, 0, 0.0);
    src->setField(Dimension::Id::X, 1, 0.0);
    src->setField(Dimension::Id::Y, 1, 0.0);
    src->setField(Dimension::Id::Z, 1, 1.0);
    src->setField(Dimension::Id::X, 2, 0.0);
    src->setField(Dimension::Id::Y, 2, 0.0);
    src->setField(Dimension::Id::Z, 2, -1.0);
    src->setField(Dimension::Id::X, 3, 0.0);
    src->setField(Dimension::Id::Y, 3, 1.0);
    src->setField(Dimension::Id::Z, 3, 0.0);
    src->setField(Dimension::Id::X, 4, 0.0);
    src->setField(Dimension::Id::Y, 4, -1.0);
    src->setField(Dimension::Id::Z, 4, 0.0);
    src->setField(Dimension::Id::X, 5, 1.0);
    src->setField(Dimension::Id::Y, 5, 0.0);
    src->setField(Dimension::Id::Z, 5, 0.0);
    src->setField(Dimension::Id::X, 6, -1.0);
    src->setField(Dimension::Id::Y, 6, 0.0);
    src->setField(Dimension::Id::Z, 6, 0.0);

    br.addView(src);

    PointViewSet viewSet = filter.execute(table);
    PointViewPtr outView = *viewSet.begin();

    Id miniball = table.layout()->findDim("Miniball");

    ASSERT_FLOAT_EQ(0.0f, outView->getFieldAs<float>(miniball, 0));
}

TEST(MiniballFilterTest, NonZeroTest)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    BufferReader br;
    MiniballFilter filter;
    Options opts;
    opts.add("knn", 6);
    filter.setInput(br);
    filter.setOptions(opts);
    filter.prepare(table);

    PointViewPtr src(new PointView(table));
    src->setField(Dimension::Id::X, 0, 0.0);
    src->setField(Dimension::Id::Y, 0, 0.0);
    src->setField(Dimension::Id::Z, 0, 1.0);
    src->setField(Dimension::Id::X, 1, 0.0);
    src->setField(Dimension::Id::Y, 1, 0.0);
    src->setField(Dimension::Id::Z, 1, 1.0);
    src->setField(Dimension::Id::X, 2, 0.0);
    src->setField(Dimension::Id::Y, 2, 0.0);
    src->setField(Dimension::Id::Z, 2, -1.0);
    src->setField(Dimension::Id::X, 3, 0.0);
    src->setField(Dimension::Id::Y, 3, 1.0);
    src->setField(Dimension::Id::Z, 3, 0.0);
    src->setField(Dimension::Id::X, 4, 0.0);
    src->setField(Dimension::Id::Y, 4, -1.0);
    src->setField(Dimension::Id::Z, 4, 0.0);
    src->setField(Dimension::Id::X, 5, 1.0);
    src->setField(Dimension::Id::Y, 5, 0.0);
    src->setField(Dimension::Id::Z, 5, 0.0);
    src->setField(Dimension::Id::X, 6, -1.0);
    src->setField(Dimension::Id::Y, 6, 0.0);
    src->setField(Dimension::Id::Z, 6, 0.0);

    br.addView(src);

    PointViewSet viewSet = filter.execute(table);
    PointViewPtr outView = *viewSet.begin();

    Id miniball = table.layout()->findDim("Miniball");

    // d = r = 1, k = 6: 1 / (1 + 2 / sqrt(6))
    ASSERT_FLOAT_EQ(0.55051026f, outView->getFieldAs<float>(miniball, 0));
}

TEST(MiniballFilterTest, InvalidKnn)
{
    PointTable table;

    BufferReader br;
    MiniballFilter filter;
    Options opts;
    opts.add("knn", 0);
    filter.setInput(br);
    filter.setOptions(opts);

    EXPECT_THROW(filter.prepare(table), pdal_error);
}

TEST(MiniballFilterTest, CoincidentPoints)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    BufferReader br;
    MiniballFilter filter;
    Options opts;
    opts.add("knn", 2);
    filter.setInput(br);
    filter.setOptions(opts);
    filter.prepare(table);

    PointViewPtr src(new PointView(table));
    for (PointId i = 0; i < 3; ++i)
    {
        src->setField(Id::X, i, 1.0);
        src->setField(Id::Y, i, 1.0);
        src->setField(Id::Z, i, 1.0);
    }

    br.addView(src);

    PointViewSet viewSet = filter.execute(table);
    PointViewPtr outView = *viewSet.begin();

    Id miniball = table.layout()->findDim("Miniball");

    for (PointId i = 0; i < 3; ++i)
        EXPECT_DOUBLE_EQ(0.0, outView->getFieldAs<double>(miniball, i));
}

TEST(MiniballFilterTest, SingletonView)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    BufferReader br;
    MiniballFilter filter;
    filter.setInput(br);
    filter.prepare(table);

    // A stale value from an earlier stage must be overwritten.
    PointViewPtr src(new PointView(table));
    src->setField(Id::X, 0, 1.0);
    src->setField(Id::Y, 0, 1.0);
    src->setField(Id::Z, 0, 1.0);
    src->setField(Id::Miniball, 0, 0.5);

    br.addView(src);

    PointViewSet viewSet = filter.execute(table);
    PointViewPtr outView = *viewSet.begin();

    EXPECT_DOUBLE_EQ(0.0, outView->getFieldAs<double>(Id::Miniball, 0));
}
