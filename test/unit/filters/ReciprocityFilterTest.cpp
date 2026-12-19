/******************************************************************************
 * Copyright (c) 2019, Bradley J. Chambers (brad.chambers@gmail.com)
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

#include <filters/ReciprocityFilter.hpp>
#include <io/BufferReader.hpp>
#include <pdal/Dimension.hpp>
#include <pdal/PointTable.hpp>
#include <pdal/PointView.hpp>
#include <pdal/pdal_test_main.hpp>

using namespace pdal;

TEST(ReciprocityFilterTest, BasicTest)
{
    using namespace Dimension;

    PointTable table;
    table.layout()->registerDims({Id::X, Id::Y, Id::Z});

    BufferReader br;
    ReciprocityFilter filter;
    Options opts;
    opts.add("knn", 3);
    filter.setInput(br);
    filter.setOptions(opts);
    filter.prepare(table);

    PointViewPtr src(new PointView(table));
    src->setField(Dimension::Id::X, 0, 0.0);
    src->setField(Dimension::Id::Y, 0, 0.0);
    src->setField(Dimension::Id::Z, 0, 0.0);
    src->setField(Dimension::Id::X, 1, 10.0);
    src->setField(Dimension::Id::Y, 1, 10.0);
    src->setField(Dimension::Id::Z, 1, 10.0);
    src->setField(Dimension::Id::X, 2, 11.0);
    src->setField(Dimension::Id::Y, 2, 11.0);
    src->setField(Dimension::Id::Z, 2, 11.0);
    src->setField(Dimension::Id::X, 3, 12.0);
    src->setField(Dimension::Id::Y, 3, 12.0);
    src->setField(Dimension::Id::Z, 3, 12.0);
    src->setField(Dimension::Id::X, 4, 18.0);
    src->setField(Dimension::Id::Y, 4, 18.0);
    src->setField(Dimension::Id::Z, 4, 18.0);

    br.addView(src);

    PointViewSet viewSet = filter.execute(table);
    PointViewPtr outView = *viewSet.begin();

    Id reciprocity = table.layout()->findDim("Reciprocity");

    ASSERT_FLOAT_EQ(100.0f, outView->getFieldAs<float>(reciprocity, 0));
    ASSERT_FLOAT_EQ(0.0f, outView->getFieldAs<float>(reciprocity, 1));
}


TEST(ReciprocityFilterTest, SmallCloudThreadCounts)
{
    using namespace Dimension;

    // Two workers split five points within range, but the old code let them
    // race to build the index. With four, the third worker's range ran past
    // the view.
    for (int threads : {1, 2, 4, 8})
    {
        SCOPED_TRACE(threads);
        PointTable table;
        table.layout()->registerDims({Id::X, Id::Y, Id::Z});
        BufferReader reader;
        ReciprocityFilter filter;
        Options options;
        options.add("knn", 3);
        options.add("threads", threads);
        filter.setOptions(options);
        filter.setInput(reader);
        filter.prepare(table);

        // A sentinel shows any point the workers skip.
        PointViewPtr cloud(new PointView(table));
        const double coordinates[] = {10, 11, 12, 18, 0};
        for (PointId i = 0; i < 5; ++i)
        {
            cloud->setField(Id::X, i, coordinates[i]);
            cloud->setField(Id::Y, i, coordinates[i]);
            cloud->setField(Id::Z, i, coordinates[i]);
            cloud->setField(Id::Reciprocity, i, -1.0);
        }
        PointViewPtr single(new PointView(table));
        single->setField(Id::X, 0, 0.0);
        single->setField(Id::Y, 0, 0.0);
        single->setField(Id::Z, 0, 0.0);
        single->setField(Id::Reciprocity, 0, -1.0);
        reader.addView(cloud);
        reader.addView(single);

        PointViewSet views = filter.execute(table);
        ASSERT_EQ(views.size(), 2u);
        ASSERT_EQ(cloud->size(), 5u);
        ASSERT_EQ(single->size(), 1u);

        // The four clustered points are each other's three nearest
        // neighbors. None of the tail point's neighbors has it in return.
        for (PointId i = 0; i < 5; ++i)
            EXPECT_DOUBLE_EQ(cloud->getFieldAs<double>(Id::Reciprocity, i),
                i == 4 ? 100.0 : 0.0);
        EXPECT_DOUBLE_EQ(single->getFieldAs<double>(Id::Reciprocity, 0), 0.0);
    }
}


TEST(ReciprocityFilterTest, InvalidThreadCount)
{
    for (int threads : {0, -1})
    {
        SCOPED_TRACE(threads);
        PointTable table;
        BufferReader reader;
        ReciprocityFilter filter;
        Options options;
        options.add("threads", threads);
        filter.setOptions(options);
        filter.setInput(reader);
        EXPECT_THROW(filter.prepare(table), pdal_error);
    }
}
