#ifndef WALKER_LOADS_HANDLE_CALIBRATION_H_
#define WALKER_LOADS_HANDLE_CALIBRATION_H_

#include <vector>

/**
 * @brief Raw handle reading -> kg with the table of config/handle_calib.yaml. Same behaviour as the Python version
 * (walker_loads/handle_calibration.py), which every other package uses:
 *
 *  - piecewise-linear interpolation between the table's points;
 *  - outside the table, the line of the end segment goes on (no saturation), flagged as out_of_range;
 *  - a negative weight is forced to 0, flagged as negative (the caller asks for a re-tare when it is below
 *    -negative_warn_kg: the unloaded handle reads below the table's 0).
 */
class HandleCalibration {
public:
  struct Result {
    double kg = 0.0;            ///< the weight to use (never negative)
    double raw_kg = 0.0;        ///< the interpolated weight before forcing it to 0
    bool negative = false;      ///< raw_kg < 0 (kg was forced to 0)
    bool out_of_range = false;  ///< the reading is outside the table (extrapolated)
  };

  HandleCalibration() = default;

  /**
   * @param readings raw readings of the handle, strictly increasing
   * @param weights  the weights (kg) of those readings, same size (at least 2)
   * @throws std::invalid_argument if the table is not valid
   */
  HandleCalibration(const std::vector<double> &readings, const std::vector<double> &weights);

  Result eval(double reading) const;
  double min_reading() const { return x_.front(); }
  double max_reading() const { return x_.back(); }
  bool valid() const { return x_.size() >= 2; }

private:
  std::vector<double> x_;
  std::vector<double> y_;
};

#endif  // WALKER_LOADS_HANDLE_CALIBRATION_H_
