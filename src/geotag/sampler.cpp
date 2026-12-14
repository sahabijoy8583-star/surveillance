#include <Drishti/geotag/sampler.hpp>

std::optional<DemDataset> dem_open(const std::string& dem_path) {
    GDALAllRegister();

    GDALDataset* ds = static_cast<GDALDataset*>(GDALOpen(dem_path.c_str(), GA_ReadOnly));
    if (!ds) return std::nullopt;

    GDALRasterBand* band = ds->GetRasterBand(1);
    if (!band) {
        GDALClose(ds);
        return std::nullopt;
    }

    DemDataset dem = {
        .dataset = ds,
        .band = band,
        .raster_x_size = band->GetXSize(),
        .raster_y_size = band->GetYSize(),
    };

    if (ds->GetGeoTransform(dem.geo_transform) != CE_None) {
        GDALClose(ds);
        return std::nullopt;
    }

    dem.proj_context = proj_context_create();
    const char* dem_wkt = ds->GetProjectionRef();

    if (dem_wkt != nullptr && std::string(dem_wkt).length() > 0) {
        dem.dem_pj = proj_create_crs_to_crs(dem.proj_context, "EPSG:4326", dem_wkt, nullptr);
        if (dem.dem_pj) dem.dem_pj = proj_normalize_for_visualization(dem.proj_context, dem.dem_pj);
    } else dem.dem_pj = nullptr;

    const std::size_t total_pixels = static_cast<std::size_t>(dem.raster_x_size) * dem.raster_y_size;
    if (total_pixels > 0 && total_pixels <= 50'000'000) {
        dem.elevation_buffer.resize(total_pixels);
        if (band->RasterIO(GF_Read, 0, 0, dem.raster_x_size, dem.raster_y_size,
                           dem.elevation_buffer.data(), dem.raster_x_size, dem.raster_y_size,
                           GDT_Float32, 0, 0) != CE_None) {
            dem.elevation_buffer.clear();
        }
    }

    return dem;
}

void dem_close(DemDataset& dem) {
    dem.elevation_buffer.clear();
    dem.elevation_buffer.shrink_to_fit();

    if (dem.dem_pj) {
        proj_destroy(dem.dem_pj);
        dem.dem_pj = nullptr;
    }
    if (dem.proj_context) {
        proj_context_destroy(dem.proj_context);
        dem.proj_context = nullptr;
    }
    if (dem.dataset) {
        GDALClose(dem.dataset);
        dem.dataset = nullptr;
        dem.band = nullptr;
    }
}

float dem_sample_elevation(const DemDataset& dem, double lat, double lon) {
    double target_x = lon;
    double target_y = lat;

    if (dem.dem_pj) {
        PJ_COORD in_coord = proj_coord(lon, lat, 0.0, 0.0);
        PJ_COORD out_coord = proj_trans(dem.dem_pj, PJ_FWD, in_coord);
        target_x = out_coord.xy.x;
        target_y = out_coord.xy.y;
    }

    double det = dem.geo_transform[1] * dem.geo_transform[5] - dem.geo_transform[2] * dem.geo_transform[4];
    if (std::abs(det) < 1e-12) {
        return 0.0f;
    }

    double dx = target_x - dem.geo_transform[0];
    double dy = target_y - dem.geo_transform[3];

    double col = (dx * dem.geo_transform[5] - dy * dem.geo_transform[2]) / det;
    double row = (dy * dem.geo_transform[1] - dx * dem.geo_transform[4]) / det;

    if (!dem.elevation_buffer.empty()) {
        auto get_elev = [&](int c, int r) -> float {
            return dem.elevation_buffer[static_cast<std::size_t>(r) * dem.raster_x_size + c];
        };

        if (col < 0.0 || col >= dem.raster_x_size - 1 || row < 0.0 || row >= dem.raster_y_size - 1) {
            int c = std::clamp(static_cast<int>(col), 0, dem.raster_x_size - 1);
            int r = std::clamp(static_cast<int>(row), 0, dem.raster_y_size - 1);
            return get_elev(c, r);
        }

        int x0 = static_cast<int>(std::floor(col));
        int y0 = static_cast<int>(std::floor(row));

        float p0 = get_elev(x0, y0);
        float p1 = get_elev(x0 + 1, y0);
        float p2 = get_elev(x0, y0 + 1);
        float p3 = get_elev(x0 + 1, y0 + 1);

        float fx = static_cast<float>(col - x0);
        float fy = static_cast<float>(row - y0);

        return (1.0f - fx) * (1.0f - fy) * p0 +
               fx          * (1.0f - fy) * p1 +
               (1.0f - fx) * fy          * p2 +
               fx          * fy          * p3;
    }

    if (col < 0.0 || col >= dem.raster_x_size - 1 || row < 0.0 || row >= dem.raster_y_size - 1) {
        float single_val = 0.0f;
        int c = std::clamp(static_cast<int>(col), 0, dem.raster_x_size - 1);
        int r = std::clamp(static_cast<int>(row), 0, dem.raster_y_size - 1);
        dem.band->RasterIO(GF_Read, c, r, 1, 1, &single_val, 1, 1, GDT_Float32, 0, 0);
        return single_val;
    }

    int x0 = static_cast<int>(std::floor(col));
    int y0 = static_cast<int>(std::floor(row));

    float p[4];
    dem.band->RasterIO(GF_Read, x0, y0, 2, 2, p, 2, 2, GDT_Float32, 0, 0);

    float fx = static_cast<float>(col - x0);
    float fy = static_cast<float>(row - y0);

    return (1.0f - fx) * (1.0f - fy) * p[0] +
           fx          * (1.0f - fy) * p[1] +
           (1.0f - fx) * fy          * p[2] +
           fx          * fy          * p[3];
}
