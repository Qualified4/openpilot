#pragma once
#include <memory>
#include "rust/cxx.h"
#include "rednose/helpers/ekf_sym.h"
#include "scheduler.h"

namespace locationd {
struct Snapshot;
struct Estimate;
struct PairEstimate;
class Filter {
public:
  explicit Filter(rust::Slice<const double> x, rust::Slice<const double> covariance, rust::Slice<const double> noise);
  Snapshot snapshot() const;
  double filter_time() const;
  double gyro_bias_z() const;
  void reset(rust::Slice<const double> x, rust::Slice<const double> covariance, double time);
  Estimate observe(double time, int kind, rust::Slice<const double> values, rust::Slice<const double> noise);
  PairEstimate observe_pair(double time, int kind1, rust::Slice<const double> values1, rust::Slice<const double> noise1,
      int kind2, rust::Slice<const double> values2, rust::Slice<const double> noise2);
private:
  std::unique_ptr<EKFS::EKFSym> filter;
};
std::unique_ptr<Filter> new_filter(rust::Slice<const double> x, rust::Slice<const double> covariance, rust::Slice<const double> noise);
const EKF* pose_model();
}
