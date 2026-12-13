#pragma once

#include <algorithm>
#include <cmath>

namespace fgcad_detail
{
struct sewing_tolerance
{
	double value;
	double ceiling;
	bool bounded;
	bool valid;
};

// A factor of two provides headroom for joining adjacent boundaries. It
// is not a measured gap. Never reduce a source shape's actual tolerance.
inline sewing_tolerance runner_sewing_tolerance(
	double source, double scale, double wall, double confusion)
{
	const double ceiling = std::min(wall * 0.05, std::max(1.0e-4, scale * 2.0e-5));
	const double required = std::max({confusion, source, scale * 1.0e-10});
	const double preferred = std::max(required, source * 2.0);
	const bool valid = std::isfinite(source) && std::isfinite(scale) && std::isfinite(wall)
		&& source >= 0 && scale > 0 && wall > 0 && required <= ceiling;
	return {valid ? std::min(preferred, ceiling) : required, ceiling,
		valid && preferred > ceiling, valid};
}
}
