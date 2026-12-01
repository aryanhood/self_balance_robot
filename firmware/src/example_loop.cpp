#include "upright_controller.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

int main() {
    upright::LqgBalanceController ctrl;
    ctrl.reset();

    // Simulate a 0.10 rad tilt sample with +0.03 rad/s gyro bias for 50 cycles (0.5 s)
    for (int k = 0; k < 50; ++k) {
        upright::SensorSample sample{};
        sample.encoder_pos_m = 0.0;
        sample.accel_theta_rad = (k < 5) ? 0.10 : 0.0;
        sample.gyro_rate_rad_s = 0.03;

        const double cmd = ctrl.step(sample);
        if (k == 0 || k == 49) {
            const auto est = ctrl.estimate();
            std::cout << "step=" << k << " cmd_n=" << std::fixed << std::setprecision(4) << cmd
                      << " est_theta_rad=" << est.tilt_rad
                      << " est_gyro_bias=" << est.gyro_bias_rad_s << "\n";
        }
    }
    return 0;
}
