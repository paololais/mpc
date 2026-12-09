
#include "mpc/mpc_solver.hpp"

#include <OsqpEigen/OsqpEigen.h>

#include <Eigen/Sparse>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mpc{

namespace{

double wrapAngle(double angle){
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool finiteState(const State& s){
    return std::isfinite(s.x) && std::isfinite(s.y) && std::isfinite(s.theta);
}

bool finiteControl(const Control& u){
    return std::isfinite(u.v) && std::isfinite(u.omega);
}

// Add weight * (sum(coeff[i] * z[i]) + constant)^2
// to the objective. OSQP uses 1/2 * z'Pz + q'z.
void addSquare(std::vector<Eigen::Triplet<double>>& triplets, Eigen::VectorXd& gradient, const std::vector<std::pair<int, double>>& coefficients, double constant, double weight){
    for (const auto& [i, ci] : coefficients){
        gradient(i) += 2.0 * weight * constant * ci;

        for (const auto& [j, cj] : coefficients){
            if (i <= j) triplets.emplace_back(i, j, 2.0 * weight * ci * cj);            
        }
    }
}

Eigen::Matrix3d stateMatrix(const State& ref,  double v_ref, double dt){
    Eigen::Matrix3d A = Eigen::Matrix3d::Identity();

    A(0, 2) = -dt * v_ref * std::sin(ref.theta);
    A(1, 2) =  dt * v_ref * std::cos(ref.theta);

    return A;
}

Eigen::Matrix<double, 3, 2> controlMatrix(const State& ref, double dt){
    Eigen::Matrix<double, 3, 2> B = Eigen::Matrix<double, 3, 2>::Zero();

    B(0, 0) = dt * std::cos(ref.theta);
    B(1, 0) = dt * std::sin(ref.theta);
    B(2, 1) = dt;

    return B;
}

Eigen::Vector3d stateVector(const State& s){
    return Eigen::Vector3d(s.x, s.y, s.theta);
}

}  // namespace

MPCSolver::MPCSolver(const MPCConfig& config) : config_(config){
    if (config_.horizon <= 0 || config_.dt <= 0.0 || config_.max_v <= 0.0 || config_.max_omega <= 0.0 || config_.max_accel_v <= 0.0 ||
        config_.max_accel_omega <= 0.0 || config_.q_x < 0.0 || config_.q_y < 0.0 || config_.q_theta < 0.0 || config_.r_v < 0.0 ||
        config_.r_omega < 0.0 || config_.s_v < 0.0 || config_.s_omega < 0.0 || config_.terminal_weight < 0.0){
        throw std::invalid_argument("Invalid MPC configuration");
    }
}

bool MPCSolver::solve(const State& current_state, const Control& previous_control, const std::vector<State>& reference_states, const std::vector<Control>& reference_controls, Control& optimal_control)
{
    const int N = config_.horizon;

    if (!finiteState(current_state) || !finiteControl(previous_control) || static_cast<int>(reference_states.size()) != N + 1 || static_cast<int>(reference_controls.size()) != N){
        return false;
    }

    for (const auto& s : reference_states)
        if (!finiteState(s)) return false;

    for (const auto& u : reference_controls)
        if (!finiteControl(u)) return false;

    // Decision variables:
    // [dx_1 ... dx_N, du_0 ... du_(N-1)]
    const int state_vars = 3 * N;
    const int control_vars = 2 * N;
    const int n_vars = state_vars + control_vars;

    // Constraints:
    // Dynamics: 3N
    // Input bounds: 2N
    // Acceleration bounds: 2N
    const int dynamics_rows = 3 * N;
    const int input_rows = 2 * N;
    const int accel_rows = 2 * N;
    const int n_constraints = dynamics_rows + input_rows + accel_rows;

    auto xIndex = [](int k, int component){
        return 3 * k + component;
    };

    auto uIndex = [state_vars](int k, int component){
        return state_vars + 2 * k + component;
    };

    Eigen::VectorXd gradient = Eigen::VectorXd::Zero(n_vars);

    std::vector<Eigen::Triplet<double>> P_triplets;
    std::vector<Eigen::Triplet<double>> A_triplets;

    Eigen::VectorXd lower = Eigen::VectorXd::Constant(n_constraints, -OsqpEigen::INFTY);
    Eigen::VectorXd upper = Eigen::VectorXd::Constant(n_constraints, OsqpEigen::INFTY);

    // --------------------------------------------------
    // 1. Objective: state tracking error
    // --------------------------------------------------

    const double Q[3] = {config_.q_x, config_.q_y, config_.q_theta};

    for (int k = 0; k < N; ++k){
        const double terminal_scale = (k == N - 1) ? config_.terminal_weight : 1.0;

        for (int j = 0; j < 3; ++j)
            addSquare(P_triplets, gradient, {{xIndex(k, j), 1.0}}, 0.0, terminal_scale * Q[j]);
    }

    // --------------------------------------------------
    // 2. Objective: control effort
    // --------------------------------------------------

    for (int k = 0; k < N; ++k){
        addSquare(P_triplets, gradient, {{uIndex(k, 0), 1.0}}, 0.0, config_.r_v);

        addSquare(P_triplets, gradient, {{uIndex(k, 1), 1.0}}, 0.0, config_.r_omega);
    }

    // --------------------------------------------------
    // 3. Objective: control smoothness
    // --------------------------------------------------

    for (int k = 0; k < N; ++k){
        const double previous_v = (k == 0) ? previous_control.v : reference_controls[k - 1].v;

        const double previous_omega = (k == 0) ? previous_control.omega : reference_controls[k - 1].omega;

        const double dv_ref = reference_controls[k].v - previous_v;

        const double domega_ref = reference_controls[k].omega - previous_omega;

        if (k == 0) {
            addSquare(P_triplets, gradient, {{uIndex(k, 0), 1.0}}, dv_ref, config_.s_v);

            addSquare(P_triplets, gradient, {{uIndex(k, 1), 1.0}}, domega_ref, config_.s_omega);
        }
        else{
            addSquare(P_triplets, gradient,{{uIndex(k, 0), 1.0},{uIndex(k - 1, 0), -1.0}}, dv_ref, config_.s_v);

            addSquare(P_triplets, gradient, {{uIndex(k, 1), 1.0}, {uIndex(k - 1, 1), -1.0}}, domega_ref, config_.s_omega);
        }
    }

    // --------------------------------------------------
    // 4. Dynamics constraints
    // --------------------------------------------------

    Eigen::Vector3d initial_error = stateVector(current_state) - stateVector(reference_states[0]);

    initial_error(2) = wrapAngle(initial_error(2));

    for (int k = 0; k < N; ++k){
        const State& ref = reference_states[k];
        const State& next_ref = reference_states[k + 1];
        const Control& ref_u = reference_controls[k];

        const Eigen::Matrix3d A = stateMatrix(ref, ref_u.v, config_.dt);
        const Eigen::Matrix<double, 3, 2> B = controlMatrix(ref, config_.dt);

        // Euler-discretized reference prediction.
        Eigen::Vector3d predicted(
            ref.x + config_.dt * ref_u.v * std::cos(ref.theta),
            ref.y + config_.dt * ref_u.v * std::sin(ref.theta),
            ref.theta + config_.dt * ref_u.omega);

        Eigen::Vector3d residual = predicted - stateVector(next_ref);

        residual(2) = wrapAngle(residual(2));

        Eigen::Vector3d rhs = residual;

        if (k == 0) rhs += A * initial_error;

        for (int i = 0; i < 3; ++i) {
            const int row = 3 * k + i;

            // Coefficient of dx_(k+1)
            A_triplets.emplace_back(row, xIndex(k, i), 1.0);

            // Coefficient of dx_k
            if (k > 0){
                for (int j = 0; j < 3; ++j){
                    if (A(i, j) != 0.0){
                        A_triplets.emplace_back(row, xIndex(k - 1, j), -A(i, j));
                    }
                }
            }

            // Coefficient of du_k
            for (int j = 0; j < 2; ++j){
                if (B(i, j) != 0.0){
                    A_triplets.emplace_back(row, uIndex(k, j), -B(i, j));
                }
            }

            lower(row) = rhs(i);
            upper(row) = rhs(i);
        }
    }

    // --------------------------------------------------
    // 5. Velocity constraints
    // --------------------------------------------------

    const int input_start = dynamics_rows;

    for (int k = 0; k < N; ++k){
        const int row_v = input_start + 2 * k;
        const int row_w = row_v + 1;

        A_triplets.emplace_back(row_v, uIndex(k, 0), 1.0);
        A_triplets.emplace_back(row_w, uIndex(k, 1), 1.0);

        lower(row_v) = -config_.max_v - reference_controls[k].v;
        upper(row_v) =  config_.max_v - reference_controls[k].v;

        lower(row_w) = -config_.max_omega - reference_controls[k].omega;
        upper(row_w) =  config_.max_omega - reference_controls[k].omega;
    }

    // --------------------------------------------------
    // 6. Acceleration constraints
    // --------------------------------------------------

    const int accel_start = dynamics_rows + input_rows;

    for (int k = 0; k < N; ++k){
        const int row_v = accel_start + 2 * k;
        const int row_w = row_v + 1;

        const double max_dv = config_.max_accel_v * config_.dt;

        const double max_dw = config_.max_accel_omega * config_.dt;

        double ref_dv;
        double ref_dw;

        if (k == 0){
            ref_dv = reference_controls[k].v - previous_control.v;

            ref_dw = reference_controls[k].omega - previous_control.omega;

            A_triplets.emplace_back(row_v, uIndex(k, 0), 1.0);
            A_triplets.emplace_back(row_w, uIndex(k, 1), 1.0);
        }
        else{
            ref_dv =  reference_controls[k].v - reference_controls[k - 1].v;

            ref_dw = reference_controls[k].omega - reference_controls[k - 1].omega;

            A_triplets.emplace_back(row_v, uIndex(k, 0), 1.0);
            A_triplets.emplace_back(row_v, uIndex(k - 1, 0), -1.0);

            A_triplets.emplace_back(row_w, uIndex(k, 1), 1.0);
            A_triplets.emplace_back(row_w, uIndex(k - 1, 1), -1.0);
        }

        lower(row_v) = -max_dv - ref_dv;
        upper(row_v) =  max_dv - ref_dv;

        lower(row_w) = -max_dw - ref_dw;
        upper(row_w) =  max_dw - ref_dw;
    }

    // --------------------------------------------------
    // 7. Build sparse matrices
    // --------------------------------------------------

    Eigen::SparseMatrix<double> P(n_vars, n_vars);
    P.setFromTriplets(P_triplets.begin(), P_triplets.end());
    P.makeCompressed();

    Eigen::SparseMatrix<double> A_qp(n_constraints, n_vars);

    A_qp.setFromTriplets(A_triplets.begin(), A_triplets.end());
    A_qp.makeCompressed();

    // Small diagonal regularization for numerical stability.
    for (int i = 0; i < n_vars; ++i)
        P.coeffRef(i, i) += 1e-8;

    P.makeCompressed();

    // --------------------------------------------------
    // 8. Configure and solve OSQP
    // --------------------------------------------------

    OsqpEigen::Solver solver;

    solver.settings()->setVerbosity(false);
    solver.settings()->setMaxIteration(4000);
    solver.settings()->setAbsoluteTolerance(1e-4);
    solver.settings()->setRelativeTolerance(1e-4);

    solver.data()->setNumberOfVariables(n_vars);
    solver.data()->setNumberOfConstraints(n_constraints);

    if (!solver.data()->setHessianMatrix(P))
        return false;

    if (!solver.data()->setGradient(gradient))
        return false;

    if (!solver.data()->setLinearConstraintsMatrix(A_qp))
        return false;

    if (!solver.data()->setLowerBound(lower))
        return false;

    if (!solver.data()->setUpperBound(upper))
        return false;

    if (!solver.initSolver()) return false;

    if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) return false;

    const Eigen::VectorXd solution = solver.getSolution();

    if (solution.size() != n_vars || !solution.allFinite())
        return false;

    // Return the first actual control:
    // u_0 = reference_control_0 + optimal_deviation_0
    optimal_control.v = reference_controls[0].v + solution(uIndex(0, 0));

    optimal_control.omega = reference_controls[0].omega + solution(uIndex(0, 1));

    return std::isfinite(optimal_control.v) && std::isfinite(optimal_control.omega);
}

}  // namespace mpc
