#include <Drishti/utility/utility.hpp>

void deduplicate_consecutive(std::vector<Point2D>& pts) {
    if (pts.size() < 2) return;

    auto it = std::unique(pts.begin(), pts.end(), [](const Point2D& a, const Point2D& b) {
        return a.dist_to(b) <= 1e-3;
    });
    pts.erase(it, pts.end());
}

double dist_waypt(const Waypt& waypt1, const Waypt& waypt2) {
    constexpr double earth_radius_m = 6371000.0;
    constexpr double deg_to_rad = M_PI / 180.0;

    double dlat = (waypt2.lat_deg - waypt1.lat_deg) * deg_to_rad;
    double dlon = (waypt2.lon_deg - waypt1.lon_deg) * deg_to_rad;
    double mean_lat = (waypt1.lat_deg + waypt2.lat_deg) * 0.5 * deg_to_rad;

    double dx = dlon * std::cos(mean_lat) * earth_radius_m;
    double dy = dlat * earth_radius_m;
    double dz = static_cast<double>(waypt2.rel_alt - waypt1.rel_alt);

    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void ensure_ccw(std::vector<Point2D>& pts) {
    double signed_area = 0.0;
    const std::size_t n = pts.size();

    for (std::size_t i = 0; i < n; ++i) {
        const auto& a = pts[i];
        const auto& b = pts[(i + 1) % n];
        signed_area += (a.x * b.y - b.x * a.y);
    }

    if (signed_area < 0.0) {
        std::reverse(pts.begin(), pts.end());
    }
}

namespace {
struct ProjCache {
    PJ_CONTEXT* ctx{nullptr};
    std::unordered_map<std::string, PJ*> crs_cache;

    ProjCache() {
        ctx = proj_context_create();
    }
    ~ProjCache() {
        for (auto& pair : crs_cache) {
            if (pair.second) proj_destroy(pair.second);
        }
        if (ctx) proj_context_destroy(ctx);
    }

    PJ* get_transform(const std::string& from, const std::string& to) {
        std::string key = from + "->" + to;
        auto it = crs_cache.find(key);
        if (it != crs_cache.end()) return it->second;

        PJ* proj = proj_create_crs_to_crs(ctx, from.c_str(), to.c_str(), nullptr);
        if (proj) {
            PJ* norm = proj_normalize_for_visualization(ctx, proj);
            proj_destroy(proj);
            proj = norm;
        }
        crs_cache[key] = proj;
        return proj;
    }
};

thread_local ProjCache g_proj_cache;
}  // namespace

Point2D latlon_to_utm(double lat_deg, double lon_deg, int zone) {
    std::string crs_to = (lat_deg >= 0 ? "EPSG:326" : "EPSG:327") + std::to_string(zone);
    PJ* proj = g_proj_cache.get_transform("EPSG:4326", crs_to);
    if (!proj) return {0.0, 0.0};

    PJ_COORD c_in = proj_coord(lon_deg, lat_deg, 0.0, 0.0);
    PJ_COORD c_out = proj_trans(proj, PJ_FWD, c_in);

    return {c_out.xy.x, c_out.xy.y};
}

void utm_to_latlon(double x, double y, int zone, double& lat_deg, double& lon_deg, bool north) {
    std::string crs_from = (north ? "EPSG:326" : "EPSG:327") + std::to_string(zone);
    PJ* proj = g_proj_cache.get_transform(crs_from, "EPSG:4326");
    if (!proj) return;

    PJ_COORD c_in = proj_coord(x, y, 0.0, 0.0);
    PJ_COORD c_out = proj_trans(proj, PJ_FWD, c_in);

    lon_deg = c_out.xy.x;
    lat_deg = c_out.xy.y;
}

int compute_utm_zone(double lon_deg) {
    int zone = static_cast<int>(std::floor((lon_deg + 180.0) / 6.0)) + 1;
    if (zone > 60) zone = 60;
    if (zone < 1)  zone = 1;

    return zone;
}
