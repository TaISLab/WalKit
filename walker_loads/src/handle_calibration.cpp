#include "walker_loads/handle_calibration.h"

#include <algorithm>
#include <stdexcept>

HandleCalibration::HandleCalibration(const std::vector<double> &readings, const std::vector<double> &weights)
    : x_(readings), y_(weights) {
  if (x_.size() != y_.size() || x_.size() < 2) {
    throw std::invalid_argument("handle calibration: needs as many readings as weights (at least 2)");
  }
  for (size_t i = 1; i < x_.size(); ++i) {
    if (!(x_[i] > x_[i - 1])) {
      throw std::invalid_argument("handle calibration: the readings must be strictly increasing");
    }
  }
}

HandleCalibration::Result HandleCalibration::eval(double reading) const {
  Result r;
  if (!valid()) {
    return r;
  }
  // segment i: [x_[i], x_[i+1]], the end segments go on outside the table
  const auto it = std::upper_bound(x_.begin(), x_.end(), reading);
  const long n = static_cast<long>(x_.size());
  const long i = std::min(std::max(static_cast<long>(it - x_.begin()) - 1, 0L), n - 2);
  const double t = (reading - x_[i]) / (x_[i + 1] - x_[i]);
  r.raw_kg = y_[i] + t * (y_[i + 1] - y_[i]);
  r.out_of_range = reading < x_.front() || reading > x_.back();
  r.negative = r.raw_kg < 0.0;
  r.kg = r.negative ? 0.0 : r.raw_kg;
  return r;
}
