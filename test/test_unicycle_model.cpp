
#include "mpc/unicycle_model.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main()
{
    const double dt = 0.05;

    mpc::UnicycleModel model(dt);

    // TEST 1: Straight-line movement
    mpc::State state{0.0, 0.0, 0.0};
    mpc::Control control{1.0, 0.0};

    auto next = model.step(state, control);

    assert(std::abs(next.x - 0.05) < 1e-9);
    assert(std::abs(next.y) < 1e-9);
    assert(std::abs(next.theta) < 1e-9);

    std::cout << "[PASS] Straight-line motion\n";

    // TEST 2: Rotation in place
    control = {0.0, 1.0};

    next = model.step(state, control);

    assert(std::abs(next.x) < 1e-9);
    assert(std::abs(next.y) < 1e-9);
    assert(std::abs(next.theta - 0.05) < 1e-9);

    std::cout << "[PASS] Rotation in place\n";

    // TEST 3: Motion at 90 degrees
    state = {0.0, 0.0, M_PI / 2.0};
    control = {1.0, 0.0};

    next = model.step(state, control);

    assert(std::abs(next.x) < 1e-9);
    assert(std::abs(next.y - 0.05) < 1e-9);

    std::cout << "[PASS] Motion at 90 degrees\n";

    // TEST 4: Linearization
    Eigen::Matrix3d A;
    Eigen::Matrix<double, 3, 2> B;

    state = {0.0, 0.0, 0.0};
    control = {1.0, 0.0};

    model.linearize(state, control, A, B);

    assert(std::abs(A(1, 2) - 0.05) < 1e-9);
    assert(std::abs(B(0, 0) - 0.05) < 1e-9);
    assert(std::abs(B(2, 1) - 0.05) < 1e-9);

    std::cout << "[PASS] Linearization\n";

    std::cout << "\nAll unicycle tests passed!\n";

    return 0;
}
