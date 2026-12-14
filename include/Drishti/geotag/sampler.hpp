#pragma once

#include <proj.h>
#include <gdal_priv.h>
#include <cpl_conv.h>
#include <ogr_spatialref.h>

#include <cmath>
#include <string>
#include <optional>
#include <algorithm>

#include <vector>

struct DemDataset {
    GDALDataset* dataset      = nullptr;
    GDALRasterBand* band      = nullptr;
    PJ_CONTEXT* proj_context  = nullptr;
    PJ* dem_pj                = nullptr;
    double geo_transform[6]   = {0.0};
    int raster_x_size         = 0;
    int raster_y_size         = 0;
    std::vector<float> elevation_buffer;
};

std::optional<DemDataset> dem_open(const std::string& dem_path);
float dem_sample_elevation(const DemDataset& dem, double lat, double lon);
void dem_close(DemDataset& dem);
