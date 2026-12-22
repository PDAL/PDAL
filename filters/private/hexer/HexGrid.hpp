#pragma once

#include "BaseGrid.hpp"

namespace hexer
{

class PDAL_EXPORT HexGrid : public BaseGrid
{
public:
    HexGrid(double height, int denseLimit) : BaseGrid(denseLimit)
        { processHeight(height); }
    HexGrid(int denseLimit) : BaseGrid(denseLimit), m_height(-1.0),
        m_width(-1.0)
    {}
    ~HexGrid();


    void addXY(double& x, double& y)
        {
          Point p{x, y};
          addPoint(p);
        }

    Point offset(int idx) const
        { return m_offsets[idx]; }
    double height()
        { return m_height; }
    bool sampling() const
        { return m_width < 0; }
    uint64_t getID(HexId ij)
        { return (((uint64_t)ij.i << 32) | (uint32_t)ij.j); }
    Point findPoint(Segment& s);

private:
    void processHeight(double height);
    HexId findHexagon(Point p);
    HexId edgeHex(HexId hex, int edge) const;
    Segment nextSegment(const Segment& s) const;

    ScanKey scanKey(HexId hex) const override
        { return {hex.i, hex.j}; }

    /// Height of the hexagons in the grid (2x apothem)
    double m_height;
    /// Width of the hexagons in the grid
    double m_width;
    /// Offsets of vertices of hexagon, going anti-clockwise from upper-left
    Point m_offsets[6];
    /// Offset of the center of the hexagons.
    Point m_centerOffset;
    /// Origin of the hex grid in point coordinates
    Point m_origin;

};

} // namespace hexer
