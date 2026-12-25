/******************************************************************************
* Copyright (c) 2026, Hobu Inc. (info@hobu.co)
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
*     * Neither the name of Hobu, Inc. nor the names of its contributors
*       may be used to endorse or promote products derived from this
*       software without specific prior written permission.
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

#include <pdal/PointView.hpp>
#include <pdal/QuadIndex.hpp>

using namespace pdal;

namespace
{

// Index the four corners and the center of the provided box and check that the
// index computes that box as its bounds and rasterizes over it.
void checkBounds(double minx, double miny, double maxx, double maxy)
{
    PointTable table;
    table.layout()->registerDim(Dimension::Id::X);
    table.layout()->registerDim(Dimension::Id::Y);
    PointView view(table);

    auto add = [&view](double x, double y)
    {
        PointId id = view.size();
        view.setField(Dimension::Id::X, id, x);
        view.setField(Dimension::Id::Y, id, y);
    };

    add(minx, miny);
    add(minx, maxy);
    add(maxx, miny);
    add(maxx, maxy);
    add((minx + maxx) / 2, (miny + maxy) / 2);

    QuadIndex index(view);

    double xMin(0), yMin(0), xMax(0), yMax(0);
    index.getBounds(xMin, yMin, xMax, yMax);
    EXPECT_DOUBLE_EQ(xMin, minx);
    EXPECT_DOUBLE_EQ(yMin, miny);
    EXPECT_DOUBLE_EQ(xMax, maxx);
    EXPECT_DOUBLE_EQ(yMax, maxy);

    // The center point is the root, with one corner in each quadrant.
    EXPECT_EQ(index.getDepth(), 1u);

    double xBegin(0), xEnd(0), xStep(0), yBegin(0), yEnd(0), yStep(0);
    PointIdList ids = index.getPoints(1, xBegin, xEnd, xStep,
        yBegin, yEnd, yStep);
    EXPECT_DOUBLE_EQ(xStep, (maxx - minx) / 2);
    EXPECT_DOUBLE_EQ(yStep, (maxy - miny) / 2);
    EXPECT_EQ(ids, (PointIdList { 0, 2, 1, 3 }));
}

} // unnamed namespace

TEST(QuadIndexTest, positiveBounds)
{
    checkBounds(100, 40, 108, 44);
}

TEST(QuadIndexTest, negativeBounds)
{
    checkBounds(-108, -44, -100, -40);
}

// Western hemisphere longitude/latitude.
TEST(QuadIndexTest, negativeX)
{
    checkBounds(-108, 40, -100, 44);
}

TEST(QuadIndexTest, negativeY)
{
    checkBounds(100, -44, 108, -40);
}

TEST(QuadIndexTest, spanningZero)
{
    checkBounds(-4, -2, 4, 2);
}
