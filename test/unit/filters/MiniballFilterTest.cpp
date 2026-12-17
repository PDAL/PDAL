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

#include <vector>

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

    ASSERT_FLOAT_EQ(0.46410162f, outView->getFieldAs<float>(miniball, 0));
}

namespace
{

// Runs the filter on a ten-point view and a four-point view. Every score
// starts at a sentinel so a point that no worker visits shows up.
std::vector<std::vector<double>> scoresWithThreads(int threads)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    BufferReader reader;
    MiniballFilter filter;
    Options options;
    options.add("knn", 3);
    options.add("threads", threads);
    filter.setOptions(options);
    filter.setInput(reader);
    filter.prepare(table);

    PointViewPtr cloud(new PointView(table));
    for (PointId i = 0; i < 10; ++i)
    {
        cloud->setField(Id::X, i, (double)i);
        cloud->setField(Id::Y, i, (double)((i * i) % 7));
        cloud->setField(Id::Z, i, (double)((i * 3) % 5));
        cloud->setField(Id::Miniball, i, -1.0);
    }
    PointViewPtr small(new PointView(table));
    const double xs[] = {0, 1, 0, 1};
    const double ys[] = {0, 0, 1, 1};
    const double zs[] = {0, 0, 0, 2};
    for (PointId i = 0; i < 4; ++i)
    {
        small->setField(Id::X, i, xs[i]);
        small->setField(Id::Y, i, ys[i]);
        small->setField(Id::Z, i, zs[i]);
        small->setField(Id::Miniball, i, -1.0);
    }
    reader.addView(cloud);
    reader.addView(small);

    PointViewSet views = filter.execute(table);
    EXPECT_EQ(views.size(), 2u);

    std::vector<std::vector<double>> scores;
    for (PointViewPtr v : {cloud, small})
    {
        std::vector<double> s;
        for (PointId i = 0; i < v->size(); ++i)
            s.push_back(v->getFieldAs<double>(Id::Miniball, i));
        scores.push_back(s);
    }
    return scores;
}

} // unnamed namespace

// With more threads than points, the old code handed some workers ranges
// past the end of the view, and workers raced to build the index.
TEST(MiniballFilterTest, SmallCloudThreadCounts)
{
    const std::vector<std::vector<double>> expected = scoresWithThreads(1);
    ASSERT_EQ(expected.size(), 2u);
    ASSERT_EQ(expected[0].size(), 10u);
    ASSERT_EQ(expected[1].size(), 4u);
    for (const auto& view : expected)
        for (double score : view)
            EXPECT_NE(score, -1.0);

    for (int threads : {2, 4, 8, 16})
    {
        SCOPED_TRACE(threads);
        const std::vector<std::vector<double>> actual =
            scoresWithThreads(threads);
        ASSERT_EQ(actual.size(), expected.size());
        for (size_t v = 0; v < expected.size(); ++v)
        {
            ASSERT_EQ(actual[v].size(), expected[v].size());
            for (size_t i = 0; i < expected[v].size(); ++i)
                EXPECT_DOUBLE_EQ(expected[v][i], actual[v][i])
                    << "view " << v << " point " << i;
        }
    }
}

TEST(MiniballFilterTest, InvalidThreadCount)
{
    for (int threads : {0, -1})
    {
        SCOPED_TRACE(threads);
        PointTable table;
        BufferReader reader;
        MiniballFilter filter;
        Options options;
        options.add("threads", threads);
        filter.setOptions(options);
        filter.setInput(reader);
        EXPECT_THROW(filter.prepare(table), pdal_error);
    }
}
