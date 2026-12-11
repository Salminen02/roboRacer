#include "controller.hpp"
#include "../../track.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace {
constexpr double controlInterval = 0.05;
// MPC:n tilan pituus: CarModel (6) + radan etenemismuuttuja theta_path (indeksi 6).
constexpr int kMpcNx = CarModel::nx + 1;
static_assert(kMpcNx == CAR_MPCC_NX, "acados.py:n tila ei vastaa CarModelia (+ theta_path)");
constexpr double maximumPredictionAge = 0.2;

track::Point predictionPosition(const std::vector<PredictedState>& trajectory, double elapsed)
{
    const double position = std::max(0.0, elapsed) / controlInterval;
    const std::size_t last = trajectory.size() - 1;
    const std::size_t first = position >= static_cast<double>(last)
        ? last - 1 : static_cast<std::size_t>(position);
    const double fraction = position - static_cast<double>(first);
    return {
        trajectory[first].x + fraction * (trajectory[first + 1].x - trajectory[first].x),
        trajectory[first].y + fraction * (trajectory[first + 1].y - trajectory[first].y),
    };
}
}

acadosNMPC::acadosNMPC(const State& initialState)
: timeSinceLastSolve(0.0f), consecutiveSolverFailures(0), currentTheta(0.0),
  lastU{0.0, 0.0, 0.0}, capsule(nullptr)
{
    capsule = car_mpcc_acados_create_capsule();
    car_mpcc_acados_create(capsule);

    nlp_config = car_mpcc_acados_get_nlp_config(capsule);
    nlp_dims = car_mpcc_acados_get_nlp_dims(capsule);
    nlp_out = car_mpcc_acados_get_nlp_out(capsule);
    nlp_in = car_mpcc_acados_get_nlp_in(capsule);
    N = nlp_dims->N;

    // Nopeudella 0 ohjauskulma ei vaikuta linearisoinnissa, joten alkuarvaus ei saa olla paikallaan
    currentTheta = track::project(initialState[CarModel::px], initialState[CarModel::py], 0.0) / kProgressScale;
    initializeWarmStart(unwrapYaw(initialState));
}

void acadosNMPC::initializeWarmStart(const State& state)
{
    const double v0 = std::max(2.0, static_cast<double>(state[CarModel::v]));
    double u0[3] = {};
    // MPC:n tila = CarModelin tila + radan etenemismuuttuja (acados.py: x_sym).
    double x0[kMpcNx] = {state[CarModel::px], state[CarModel::py], state[CarModel::yaw], state[CarModel::delta], v0,
                         state[CarModel::steer], currentTheta};
    for (int k = 0; k <= N; ++k)
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "x", x0);
    for (int k = 0; k < N; ++k)
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "u", u0);
}

acadosNMPC::~acadosNMPC()
{
    if (capsule) {
        car_mpcc_acados_free(capsule);
        car_mpcc_acados_free_capsule(capsule);
    }
}

void acadosNMPC::setOpponentPrediction(const State& state, const std::vector<PredictedState>& trajectory, double age)
{
    opponentState = state;
    opponentPredictionAge = std::max(0.0, age);
    if (trajectory.size() < 2 || !std::isfinite(age) || age < 0.0 || age > maximumPredictionAge ||
        !std::all_of(trajectory.begin(), trajectory.end(), [](const PredictedState& point) {
            return std::isfinite(point.x) && std::isfinite(point.y);
        })) {
        opponentTrajectory.clear();
        return;
    }
    opponentTrajectory = trajectory;
}

State acadosNMPC::unwrapYaw(const State& x)
{
    State out = x;
    if (hasYaw) {
        const double jump = out[CarModel::yaw] - lastYaw;
        out[CarModel::yaw] -= track::twoPi * std::round(jump / track::twoPi);
    }
    hasYaw = true;
    lastYaw = out[CarModel::yaw];
    return out;
}

CarModel::Input acadosNMPC::control(const State& measured, double dt)
{
    const State x = unwrapYaw(measured);
    currentTheta += lastU[2] * dt;

    timeSinceLastSolve += dt;
    if (timeSinceLastSolve + 1e-8 >= controlInterval) {
        timeSinceLastSolve = std::max(0.0, timeSinceLastSolve - controlInterval);
        if (hasSolution) shiftWarmStart();
        solveCurrentState(x);
    }
    return lastInput();
}

CarModel::Input acadosNMPC::solveImmediate(const State& measured)
{
    solveCurrentState(unwrapYaw(measured));
    return lastInput();
}

void acadosNMPC::solveCurrentState(const State& state)
{
    double x[kMpcNx] = {
        state[CarModel::px],
        state[CarModel::py],
        state[CarModel::yaw],
        state[CarModel::delta],
        state[CarModel::v],
        state[CarModel::steer],
        currentTheta
    };

    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "lbx", x);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "ubx", x);

    track::Point predictionStart{};
    if (!opponentTrajectory.empty()) {
        predictionStart = predictionPosition(opponentTrajectory, opponentPredictionAge);
    }
    const double opponentDistance = std::hypot(state[CarModel::px] - opponentState[CarModel::px], state[CarModel::py] - opponentState[CarModel::py]);
    const bool hardConstraintActive = hardSafetyRadius > 0.0 && opponentDistance <= hardConstraintActivationDistance;
    for (int k = 0; k <= N; ++k) {
        const double elapsed = k * controlInterval;
        track::Point opponentPosition{
            opponentState[CarModel::px] + elapsed * opponentState[CarModel::v] * std::cos(opponentState[CarModel::yaw]),
            opponentState[CarModel::py] + elapsed * opponentState[CarModel::v] * std::sin(opponentState[CarModel::yaw]),
        };
        if (!opponentTrajectory.empty()) {
            opponentPosition = predictionPosition(opponentTrajectory, opponentPredictionAge + elapsed);
            opponentPosition.x += opponentState[CarModel::px] - predictionStart.x;
            opponentPosition.y += opponentState[CarModel::py] - predictionStart.y;
        }
        double p[9] = {progressWeight, trackMargin, opponentPosition.x, opponentPosition.y,
                       safetyRadius, maxSpeed, hardConstraintActive ? opponentState[CarModel::px] : 0.0,
                       hardConstraintActive ? opponentState[CarModel::py] : 0.0, hardConstraintActive ? hardSafetyRadius : 0.0};
        car_mpcc_acados_update_params(capsule, k, p, 9);
    }

    int status = car_mpcc_acados_solve(capsule);
    ++solveCount;
    if (status != 0) {
        hasSolution = false;
        ++failureCount;
        ++consecutiveSolverFailures;
        if (consecutiveSolverFailures == 1 || consecutiveSolverFailures % 50 == 0) {
            std::cout << "Acados solver FAILED, status=" << status
                        << ", failures=" << consecutiveSolverFailures
                        << ", state=[x=" << state[CarModel::px]
                        << ", y=" << state[CarModel::py]
                        << ", psi=" << state[CarModel::yaw]
                        << ", delta=" << state[CarModel::delta]
                        << ", v=" << state[CarModel::v]
                        << ", theta_path=" << currentTheta << ']'
                        << ", params=[progressWeight=" << progressWeight
                        << ", trackMargin=" << trackMargin << ']'
                        << ", last_u=[a=" << lastU[0]
                        << ", d_delta=" << lastU[1]
                        << ", v_theta=" << lastU[2] << ']'
                        << std::endl;
            car_mpcc_acados_print_stats(capsule);
        }
        currentTheta = track::project(state[CarModel::px], state[CarModel::py], currentTheta * kProgressScale) /
                       kProgressScale;
        lastU[0] = state[CarModel::v] > 0.0f ? -4.0 : 0.0;
        lastU[1] = std::clamp(-static_cast<double>(state[CarModel::delta]) / 0.05, -1.0, 1.0);
        lastU[2] = 0.0;
        predictedTrajectory.clear();
        initializeWarmStart(state);
    } else {
        hasSolution = true;
        consecutiveSolverFailures = 0;
        double u_opt[3];
        ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, 0, "u", u_opt);
        lastU[0] = u_opt[0];
        lastU[1] = u_opt[1];
        lastU[2] = u_opt[2];

        // Tallennetaan ennustettu reitti
        predictedTrajectory.clear();
        predictedTrajectory.reserve(N + 1);
        for (int k = 0; k <= N; ++k) {
            double xk[kMpcNx];
            ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "x", xk);
            predictedTrajectory.push_back({(float)xk[0], (float)xk[1], (float)xk[2]});
        }

    }
}

void acadosNMPC::shiftWarmStart()
{
    for (int k = 0; k < N; ++k) {
        double nextX[kMpcNx];
        ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k + 1, "x", nextX);
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "x", nextX);
        if (k + 1 < N) {
            double nextU[3];
            ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k + 1, "u", nextU);
            ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "u", nextU);
        }
    }
}
