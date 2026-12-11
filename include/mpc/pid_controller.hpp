
#ifndef PID_CONTROLLER_HPP
#define PID_CONTROLLER_HPP

#include "mpc/unicycle_model.hpp"

namespace mpc
{

  struct PIDConfig
  {
    double dt = 0.05;

    double kp_linear = 1.5;
    double ki_linear = 0.0;
    double kd_linear = 0.1;

    double kp_angular = 3.0;
    double ki_angular = 0.0;
    double kd_angular = 0.1;

    double min_v = 0.0;
    double max_v = 1.0;
    double max_omega = 2.0;
    double max_accel_v = 1.5;
    double max_accel_omega = 4.0;
    double max_integral = 1.0;
  };

  class PIDController
  {
  public:
    explicit PIDController(const PIDConfig & config);

    Control compute(
        const State & current,
        const State & reference,
        const Control & reference_control,
        double dt);

    void reset();

  private:
    PIDConfig config_;

    double integral_linear_ = 0.0;
    double integral_angular_ = 0.0;

    double previous_linear_error_ = 0.0;
    double previous_angular_error_ = 0.0;
    double previous_v_ = 0.0;
    double previous_omega_ = 0.0;

    bool first_iteration_ = true;
  };

} // namespace mpc

#endif
