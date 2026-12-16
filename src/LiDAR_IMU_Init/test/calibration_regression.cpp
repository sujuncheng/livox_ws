#include "../src/IMU_Processing.hpp"
#include <LI_init/LI_init.h>
#include <stdexcept>

static void check(bool ok, const char* error) {
    if (!ok) throw std::runtime_error(error);
}

int main() {
    ImuProcess process;
    process.imu_en = false;
    process.lidar_type = 1;
    process.set_gyr_cov(V3D(50, 50, 50));
    process.set_acc_cov(V3D(2, 2, 2));
    StatesGroup state;
    MeasureGroup group;
    PointCloudXYZI::Ptr out(new PointCloudXYZI);
    group.lidar->resize(10);
    for (int i = 0; i < 10; ++i) group.lidar->points[i].curvature = i * 10;
    for (int i = 0; i < 3; ++i) {
        group.lidar_beg_time = 1700000000.0 + 0.1 * i;
        process.Process(group, state, out);
        check(!out->empty() && state.cov(3, 3) < 10, "second frame propagation");
    }
    std::cout << "Position variance after three scans: " << state.cov(3, 3) << std::endl;
    process.imu_en = true;
    process.Process(group, state, out);
    check(out->empty(), "reused old cloud without IMU");

    LI_Init solver;
    int frame = 10000, frequency = 10, cuts = 5;
    M3D hessian = M3D::Zero();
    V3D rate(0.1, 0.2, 0.3);
    solver.data_sufficiency_assess(hessian, frame, rate, frequency, cuts);
    check(hessian.allFinite() && hessian.trace() > 0, "long recording");
    bool rejected = false;
    try {
        solver.downsample_interpolate_IMU(100.);
    } catch (const std::runtime_error&) {
        rejected = true;
    }
    check(rejected, "empty recording accepted");

    // Identical angular rates, no relative time offset or lever arm.
    for (int i = 0; i < 1000; ++i) {
        const double t = i * 0.005;
        sensor_msgs::Imu::Ptr m(new sensor_msgs::Imu);
        m->header.stamp.fromSec(100. + t);
        m->linear_acceleration.z = 9.805;
        m->angular_velocity.x = std::sin(t);
        m->angular_velocity.y = std::sin(2 * t);
        m->angular_velocity.z = std::cos(3 * t);
        solver.push_ALL_IMU_CalibState(m, 9.805);
        if (i % 4 == 0)
            solver.push_Lidar_CalibState(Eye3d, V3D(std::sin(t), std::sin(2*t), std::cos(3*t)),
                                         Zero3d, 100. + t);
    }
    solver.downsample_interpolate_IMU(100.);
    check(solver.get_IMU_state().size() == 250, "interpolation count");
    double offset = 0;
    solver.LI_Initialization(frequency, cuts, offset, 100.);
    check(std::abs(solver.get_total_time_lag()) < 0.001 && solver.get_R_LI().isApprox(Eye3d, 1e-4),
          "synthetic zero-offset alignment");
    return 0;
}
