#include "lilac_fundamentals/wall_detection/point_hough_table_io.hpp"

#include <fstream>

namespace wall_detection
{

bool writePointHoughTableToCsv(
    const PointHoughTable & table,
    const std::string & file_path)
{
    std::ofstream file(file_path.c_str());

    if (!file.is_open()) {
        return false;
    }

    file << "point_index,point_x,point_y,theta_deg,rho\n";

    std::size_t point_index;
    for (point_index = 0; point_index < table.rows.size(); ++point_index) {
        const PointHoughRow & row = table.rows[point_index];

        std::size_t sample_index;
        for (sample_index = 0; sample_index < row.samples.size(); ++sample_index) {
            const HoughSample & sample = row.samples[sample_index];

            file
                << point_index << ","
                << row.point.x << ","
                << row.point.y << ","
                << sample.theta_deg << ","
                << sample.rho << "\n";
        }
    }

    file.close();
    return true;
}

}  // namespace wall_detection
