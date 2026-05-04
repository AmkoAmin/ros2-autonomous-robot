#include "lilac_fundamentals/wall_detection/point_hough_table.hpp"

#include <cmath>

namespace wall_detection
{

	namespace
	{

		const double PI = 3.14159265358979323846;

	}  

	double degToRad(double deg)
	{
	    	return deg * PI / 180.0;
	}

	// Compute the perpendicular line distance for one point and one theta
	double computeRho(const Point2D & point, double theta_deg)
	{
	    	const double theta_rad = degToRad(theta_deg);
	    	return point.x * std::cos(theta_rad) + point.y * std::sin(theta_rad);
	}

	PointHoughTable buildPointHoughTable(
	    	const std::vector<Point2D> & points,
	    	const HoughConfig & config)
	{
	    	PointHoughTable table;
	    	// For every point, compute rho for all theta values (our theta step size decides how many we calculate).

	    	std::size_t point_index;
	    	for (point_index = 0; point_index < points.size(); ++point_index) {
			PointHoughRow row;
			row.point = points[point_index];

			double theta_deg;
			for (theta_deg = config.theta_min_deg;
		     		theta_deg < config.theta_max_deg;
		     		theta_deg += config.theta_step_deg)
			{
		    		HoughSample sample;
		    		sample.theta_deg = theta_deg;
		    		sample.rho = computeRho(points[point_index], theta_deg);
		    		row.samples.push_back(sample);
			}

			table.rows.push_back(row);
	    	}
		//our table has the following format: 
		// Table format:
		// [
		//   { point: {x, y}, samples: [{theta_deg, rho}, {theta_deg, rho}, ...] },
		//   { point: {x, y}, samples: [{theta_deg, rho}, {theta_deg, rho}, ...] },
		//   .....
		// ]
	    	return table;
	}

} 
