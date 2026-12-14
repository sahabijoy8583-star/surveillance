#include <Drishti/planner/parser.hpp>

static pugi::xpath_node_set fetch_coords(pugi::xml_document& doc, const char* file_path, const Shapes shape) {
    pugi::xml_parse_result result = doc.load_file(file_path);
    if (!result) {
        std::cerr << "KML Load error: " << result.description() << std::endl;
        return {};
    }

    const char* shape_str = "";
    switch (shape) {
        case Shapes::Polygon: shape_str = "Polygon"; break;
        case Shapes::LineString: shape_str = "LineString"; break;
        case Shapes::Rectangle: shape_str = "Rectangle"; break;
    }

    std::string xpath_query =
        "//*[local-name()='" + std::string(shape_str) + "']//*[local-name()='coordinates']";

    return doc.select_nodes(xpath_query.c_str());
}

static bool parse_waypt_fast(const char*& ptr, Waypt& waypt) {
    while (*ptr && std::isspace(static_cast<unsigned char>(*ptr))) ++ptr;
    if (!*ptr) return false;

    char* end = nullptr;
    double lon = std::strtod(ptr, &end);
    if (end == ptr || *end != ',') return false;
    ptr = end + 1;

    double lat = std::strtod(ptr, &end);
    if (end == ptr) return false;
    ptr = end;

    float alt = 0.0f;
    if (*ptr == ',') {
        ++ptr;
        alt = std::strtof(ptr, &end);
        ptr = end;
    }

    waypt.lon_deg = lon;
    waypt.lat_deg = lat;
    waypt.rel_alt = alt;
    waypt.is_hold = false;
    waypt.hold_time = 0.0f;
    return true;
}

std::vector<Waypt> parse_kml(const char* file_path, const Shapes shape) {
    std::vector<Waypt> fence;
    pugi::xml_document doc;
    pugi::xpath_node_set coord_nodes = fetch_coords(doc, file_path, shape);

    for (const pugi::xpath_node& node : coord_nodes) {
        const char* raw_coords = node.node().child_value();
        if (!raw_coords) continue;

        const char* ptr = raw_coords;
        Waypt waypt;
        while (parse_waypt_fast(ptr, waypt)) fence.push_back(waypt);
    }

    return fence;
}

std::vector<Point2D> inward_poly(const std::vector<Point2D>& fence, double offset_dist) {
    if (fence.size() < 3) return {};
    std::vector<Point2D> poly = fence;
    ensure_ccw(poly);

    GEOSGeometry* geos_poly = create_geos_polygon(poly);
    if (!geos_poly) return {};

    GEOSBufferParams* utils = GEOSBufferParams_create();
    GEOSBufferParams_setJoinStyle(utils, GEOSBUF_JOIN_MITRE);

    GEOSGeometry* buffered = GEOSBufferWithParams(geos_poly, utils, -offset_dist);
    GEOSBufferParams_destroy(utils);
    GEOSGeom_destroy(geos_poly);

    if (!buffered || GEOSisEmpty(buffered)) {
        if (buffered) GEOSGeom_destroy(buffered);
        return {};
    }

    const GEOSGeometry* target_poly = buffered;
    if (GEOSGeomTypeId(buffered) == GEOS_MULTIPOLYGON) {
        int num_geoms = GEOSGetNumGeometries(buffered);
        double max_area = -1.0;
        const GEOSGeometry* max_geom = nullptr;

        for (int i = 0; i < num_geoms; ++i) {
            const GEOSGeometry* g = GEOSGetGeometryN(buffered, i);
            double area = 0.0;
            GEOSArea(g, &area);

            if (area > max_area) {
                max_area = area;
                max_geom = g;
            }
        }

        target_poly = max_geom;
    }

    if (!target_poly) {
        GEOSGeom_destroy(buffered);
        return {};
    }

    double area = 0.0;
    GEOSArea(target_poly, &area);
    if (area < 1.0) {
        GEOSGeom_destroy(buffered);
        return {};
    }

    std::vector<Point2D> result = geos_ring_to_vector(GEOSGetExteriorRing(target_poly));
    GEOSGeom_destroy(buffered);
    return result;
}
