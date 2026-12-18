/******************************************************************************
* Copyright (c) 2016, Bradley J Chambers (brad.chambers@gmail.com)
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

#include "LOFFilter.hpp"

#include <pdal/KDIndex.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace pdal
{

using namespace Dimension;

static StaticPluginInfo const s_info
{
    "filters.lof",
    "LOF Filter",
    "https://pdal.org/stages/filters.lof.html"
};

CREATE_STATIC_STAGE(LOFFilter, s_info)

std::string LOFFilter::getName() const
{
    return s_info.name;
}

void LOFFilter::addArgs(ProgramArgs& args)
{
    args.add("minpts", "Minimum number of points", m_minpts, (size_t)10);
}

void LOFFilter::initialize()
{
    if (m_minpts == 0)
        throwError("Option 'minpts' must be a positive integer.");
}

void LOFFilter::addDimensions(PointLayoutPtr layout)
{
    layout->registerDim(Id::NNDistance);
    layout->registerDim(Id::LocalReachabilityDistance);
    layout->registerDim(Id::LocalOutlierFactor);
}

void LOFFilter::filter(PointView& view)
{
    // Filter::run() skips empty views, so np > 0 here.
    const point_count_t np = view.size();

    // The k-distance is undefined unless every point has at least k other
    // points to choose from.
    if (np <= m_minpts)
        throwError("Option 'minpts' (" + std::to_string(m_minpts) +
            ") must be less than the number of points in the view (" +
            std::to_string(np) + ").");

    const KD3Index& index = view.build3dIndex();
    const size_t k = m_minpts;

    // First pass: Find the k nearest neighbors of each point and its
    // k-distance, the Euclidean distance to its k-th nearest neighbor.
    //
    // The neighborhood excludes the point itself (Breunig et al. 2000,
    // Definition 4). We ask for k + 1 neighbors because the query point is
    // normally returned along with them. With coincident points it may come
    // back after the first slot, or not at all, so drop it by ID if present
    // and keep the first k of the rest.
    //
    // The search fills only as many slots as it finds neighbors (none at all
    // for a point with a NaN coordinate), so reset the slots to an invalid ID
    // before each search and stop at the first one left unfilled.
    log()->get(LogLevel::Debug) << "Computing k-distances...\n";

    std::vector<PointId> neighbors(np * k);
    std::vector<double> dists(np * k);
    std::vector<double> kdist(np);
    PointIdList indices(k + 1);
    std::vector<double> sqr_dists(k + 1);
    for (PointId i = 0; i < np; ++i)
    {
        std::fill(indices.begin(), indices.end(), np);
        index.knnSearch(i, k + 1, &indices, &sqr_dists);

        size_t n = 0;
        for (size_t j = 0; j < k + 1 && n < k && indices[j] != np; ++j)
        {
            if (indices[j] == i)
                continue;
            neighbors[i * k + n] = indices[j];
            dists[i * k + n] = std::sqrt(sqr_dists[j]);
            ++n;
        }
        if (n < k)
            throwError("Found only " + std::to_string(n) + " of " +
                std::to_string(k) + " neighbors for point " +
                std::to_string(i) + ". Check for NaN coordinates.");
        kdist[i] = dists[i * k + k - 1];
        view.setField(Id::NNDistance, i, kdist[i]);
    }

    // Second pass: Compute the local reachability density for each point
    // (Definition 6). For each neighbor, the reachability distance is the
    // maximum of that neighbor's k-distance and the distance between the
    // neighbor and the current point (Definition 5). The lrd is the inverse of
    // the mean of the reachability distances.
    log()->get(LogLevel::Debug) << "Computing lrd...\n";
    std::vector<double> lrd(np);
    for (PointId i = 0; i < np; ++i)
    {
        double M1 = 0.0;
        point_count_t n = 0;
        for (size_t j = 0; j < k; ++j)
        {
            PointId o = neighbors[i * k + j];
            double reachdist = (std::max)(kdist[o], dists[i * k + j]);
            M1 += (reachdist - M1) / ++n;
        }
        lrd[i] = 1.0 / M1;
        view.setField(Id::LocalReachabilityDistance, i, lrd[i]);
    }

    // Third pass: Compute the local outlier factor for each point
    // (Definition 7). The LOF is the mean, over the neighbors, of the ratio of
    // each neighbor's lrd to the lrd of the current point.
    log()->get(LogLevel::Debug) << "Computing LOF...\n";
    for (PointId i = 0; i < np; ++i)
    {
        double M1 = 0.0;
        point_count_t n = 0;
        for (size_t j = 0; j < k; ++j)
        {
            double ratio = lrd[neighbors[i * k + j]] / lrd[i];
            M1 += (ratio - M1) / ++n;
        }
        view.setField(Id::LocalOutlierFactor, i, M1);
    }
}

} // namespace pdal
