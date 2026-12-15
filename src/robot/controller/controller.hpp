#pragma once
#include "../car_model.hpp"
#include <vector>
#include "c_generated_code/acados_solver_car_mpcc.h"
#include "shared_constants.hpp"

using State = CarModel::State;

struct PredictedState {
    float x;
    float y;
    float theta;
};

// MPCC-säädin (acados, malli ja OCP: acados.py). Säädin ei tunne simulaattoria:
// se saa tilan ja palauttaa ohjauksen, joten samaa koodia käyttävät oma simulaatio
// (sim.cpp), benchmark ja Gazebo-solmu (gazebo/mpc_node.cpp).
//
//   tila  x = [px, py, yaw, delta, v, steer]   (CarModel::X; delta = servon asetusarvo,
//                                               steer = pyörien todellinen kulma)
//   ohjaus u = [accel, steerRate]        (CarModel::U)
// MPC:n sisäisessä tilassa on lisäksi radan etenemismuuttuja theta (currentTheta),
// yksikkönä kProgressScale metriä: kaarenpituus s [m] = kProgressScale * theta.
// Solverin etenemismuuttujan skaala [m / yksikkö], sama kuin solverissa (constants.py).
inline constexpr double kProgressScale = shared_constants::PROGRESS_SCALE;

class acadosNMPC {
 public:
   explicit acadosNMPC(const State& initialState);
   ~acadosNMPC();
   acadosNMPC(const acadosNMPC&) = delete;             // omistaa acados-kapselin
   acadosNMPC& operator=(const acadosNMPC&) = delete;

   // Kutsu jokaisella simulaatioaskeleella (dt = askeleen pituus). Ratkaisee uuden
   // MPC-ongelman controlInterval-välein (20 Hz) ja palauttaa viimeisimmän ohjauksen
   // (zero-order hold) muilla kutsuilla.
   CarModel::Input control(const State& x, double dt);
   // Ratkaisee heti ajoituksesta riippumatta (sim.cpp: kahden auton synkronointi).
   CarModel::Input solveImmediate(const State& x);

   double progressWeight = 1.0;
   // Marginaali [m] radan molemmista reunoista taka-akselin keskipisteelle (acados.py p[1]):
   // auton puolikas leveys (pyörät ulkoreunaan 0.14 m) + 1 cm, jotta koko auto pysyy
   // rataviivojen sisällä. Ennen 2026-12-11 maxPathDistance = 1.10 (= 1.25 − 0.15,
   // sallittu etäisyys nimellisleveydellä); sama käytävä, mutta toimii mille tahansa radalle.
   double trackMargin = 0.15;
   double maxSpeed = 200.0;
   double safetyRadius = 0.0;  // [m] vastustajan ennusteeseen, pehmeä rajoite; 0 = pois

   void setOpponentPrediction(const State& state, const std::vector<PredictedState>& trajectory, double age);

   const std::vector<PredictedState>& getPredictedTrajectory() const { return predictedTrajectory; }
   unsigned int getSolveCount() const { return solveCount; }
   unsigned int getFailureCount() const { return failureCount; }
 private:
   // Tekee suuntakulmasta jatkuvan: tilaestimaatit (Gazebo, oikea auto) antavat yaw:n
   // välillä [-π, π], mutta MPC:n lämmin aloitus on edellisen ratkaisun kulmassa. Ilman
   // tätä hyppy +π -> -π tekee ensimmäiseen ennusteaskeleeseen 2π:n aukon, jota SQP-RTI
   // (yksi iteraatio / ratkaisu) ei ehdi korjata, ja solveri epäonnistuu.
   State unwrapYaw(const State& x);
   bool hasYaw = false;
   double lastYaw = 0.0;
   void solveCurrentState(const State& x);
   void initializeWarmStart(const State& x);
   CarModel::Input lastInput() const { return CarModel::Input{lastU[0], lastU[1]}; }
   void shiftWarmStart();

   int N;
   double timeSinceLastSolve;
   unsigned int consecutiveSolverFailures;
   unsigned int solveCount = 0;
   unsigned int failureCount = 0;
   double currentTheta;
   // Ilman vastustajaa (setOpponentPrediction ei kutsuttu) vastustaja on "kaukana",
   // jolloin etäisyysrajoitteet eivät vaikuta. Ennen Eigen-muutosta oletus oli origo.
   State opponentState = farAwayOpponent();
   static State farAwayOpponent() { State s = State::Zero(); s[CarModel::px] = s[CarModel::py] = 1e6; return s; }
   std::vector<PredictedState> opponentTrajectory;
   double opponentPredictionAge = 0.0;
   double lastU[3];
   bool hasSolution = false;
   car_mpcc_solver_capsule* capsule;
   ocp_nlp_config *nlp_config;
   ocp_nlp_dims *nlp_dims;
   ocp_nlp_in *nlp_in;
   ocp_nlp_out *nlp_out;
   std::vector<PredictedState> predictedTrajectory;
};
