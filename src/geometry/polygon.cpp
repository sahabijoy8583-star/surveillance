#include <Drishti/geometry/polygon.hpp>

bool point_in_polygon(const Point2D& pt, const std::vector<Point2D>& poly) {
    if (poly.size() < 3) return false;

    GEOSGeometry* geos_poly = create_geos_polygon(poly);
    GEOSGeometry* geos_pt = create_geos_point(pt);

    if (!geos_poly || !geos_pt) {
        if (geos_poly) GEOSGeom_destroy(geos_poly);
        if (geos_pt) GEOSGeom_destroy(geos_pt);
        return false;
    }

    bool inside = (GEOSContains(geos_poly, geos_pt) == 1);
    GEOSGeom_destroy(geos_poly);
    GEOSGeom_destroy(geos_pt);
    return inside;
}

bool polygon_is_simple(const std::vector<Point2D>& poly) {
    if (poly.size() < 3) return false;

    GEOSGeometry* geos_poly = create_geos_polygon(poly);
    if (!geos_poly) return false;

    bool simple = (GEOSisSimple(geos_poly) == 1);
    GEOSGeom_destroy(geos_poly);
    return simple;
}

GEOSGeometry* create_geos_polygon(const std::vector<Point2D>& pts) {
    if (pts.size() < 3) return nullptr;
    const std::size_t n = pts.size();
    const bool is_closed = (pts.front().x == pts.back().x && pts.front().y == pts.back().y);
    const std::size_t count = is_closed ? n : n + 1;

    GEOSCoordSequence* seq = GEOSCoordSeq_create(count, 2);
    for (std::size_t i = 0; i < n; ++i) {
        GEOSCoordSeq_setX(seq, i, pts[i].x);
        GEOSCoordSeq_setY(seq, i, pts[i].y);
    }

    if (!is_closed) {
        GEOSCoordSeq_setX(seq, n, pts.front().x);
        GEOSCoordSeq_setY(seq, n, pts.front().y);
    }

    GEOSGeometry* ring = GEOSGeom_createLinearRing(seq);
    return ring ? GEOSGeom_createPolygon(ring, nullptr, 0) : nullptr;
}

GEOSGeometry* create_geos_point(const Point2D& p) {
    GEOSCoordSequence* seq = GEOSCoordSeq_create(1, 2);
    GEOSCoordSeq_setX(seq, 0, p.x);
    GEOSCoordSeq_setY(seq, 0, p.y);

    return GEOSGeom_createPoint(seq);
}

std::vector<Point2D> geos_ring_to_vector(const GEOSGeometry* ring) {
    std::vector<Point2D> out;
    if (!ring) return out;

    const GEOSCoordSequence* seq = GEOSGeom_getCoordSeq(ring);
    unsigned int size = 0;
    GEOSCoordSeq_getSize(seq, &size);
    out.reserve(size);

    for (unsigned int i = 0; i < size; ++i) {
        double x, y;
        GEOSCoordSeq_getX(seq, i, &x);
        GEOSCoordSeq_getY(seq, i, &y);
        out.push_back({x, y});
    }

    if (out.size() > 1 && out.front().x == out.back().x && out.front().y == out.back().y)
        out.pop_back();

    return out;
}
