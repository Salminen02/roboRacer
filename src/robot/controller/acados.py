import os
import numpy as np
import sys
from pathlib import Path
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver
import casadi as ca

# Rata: CSV-tiedosto ympäristömuuttujasta RR_TRACK (CMake asettaa; oletus random22).
# Rata leivotaan generoituun solveriin: radan vaihto = uudelleengenerointi (CMake tekee).
ROBORACER_DIR = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROBORACER_DIR))
from tracklib import WHEELBASE, check_track, load_track  # noqa: E402

TRACK_PATH = Path(os.environ.get("RR_TRACK", ROBORACER_DIR / "tracks" / "random22.csv"))
track = load_track(TRACK_PATH)
_errors, _ = check_track(track)
if _errors:
    raise SystemExit(f"{TRACK_PATH}: " + "; ".join(_errors))

# --- 1. Asetukset ---
N  = 100
dt = 0.05

# Auton fyysiset vakiot (samat kuin Robot-luokassa)
wheelbase = WHEELBASE
# Ohjausservon aikavakio [s]. Huom: kopio CarModel::steerTimeConstant (car_model.hpp) ja
# Gazebon servosta (make_world.py 1 / STEER_P_GAIN); pidä samana.
steer_time_constant = 0.1
rolling_resistance = 0.45
quadratic_drag = 0.04

# --- 2. AcadosModel ---
model = AcadosModel()
model.name = 'car_mpcc'

# Tilamuuttujat: [x, y, psi, delta, v, steer, theta_path]
# delta = servon asetusarvo (integroidaan d_delta:sta), steer = pyörien todellinen kulma
# (1. kertaluvun viive). Kuusi ensimmäistä = CarModel (car_model.hpp), samassa järjestyksessä.
x_sym = ca.MX.sym('x', 7)
# Ohjausmuuttujat: [a, d_delta, v_theta]
u_sym = ca.MX.sym('u', 3)
# Parametrit: [progress_weight, track_margin, opponent_x, opponent_y, safety_radius, max_speed, actual_opponent_x, actual_opponent_y, hard_safety_radius]
p_sym = ca.MX.sym('p', 9)

model.x = x_sym
model.u = u_sym
model.p = p_sym

# --- 3. Rata ---
# tracklib: periodinen kuutiosplini s [m] -> [x, y, w_left, w_right], kaarenpituus-
# parametrointi (|dr/ds| ≈ 1). Sama data kuin C++:n track.hpp:ssa (generoitu header).
track_length = track.length
track_knots, track_coefficients = track.casadi_bspline_data()

# Solverin etenemismuuttujan skaala [m / yksikkö]: theta_path = s / PROGRESS_SCALE.
# Huom: numeriikka. Ennen 2026-12-11 theta oli kulma (yksi kierros = 2π, 55.47 m:n radalla
# 8.83 m / rad), ja painot sekä Levenberg–Marquardt-regularisointi (10) on viritetty sille.
# Suoraan metreinä LM jarrutti etenemistä ~78-kertaisesti: progress_weight 1 ajoi 1.9 eikä
# 3.4 kierrosta / 60 s. Kiinteä skaala (ei riipu radan pituudesta) säilyttää virityksen.
# Kopio: controller.hpp kProgressScale; pidä samana.
PROGRESS_SCALE = 55.467742092310985 / (2.0 * np.pi)

# --- 4. Dynamiikka (kinemaattinen polkupyörämalli, acados integroi itse) ---
def car_ode(x, u):
    psi   = x[2]
    delta = x[3]
    v     = x[4]
    steer = x[5]

    a       = u[0]
    d_delta = u[1]
    v_theta = u[2]

    return ca.vertcat(
        v * ca.cos(psi),
        v * ca.sin(psi),
        v * ca.tan(steer) / wheelbase,
        d_delta,
        a - rolling_resistance * v**2 / (v**2 + 0.01) - quadratic_drag * v**2,
        (delta - steer) / steer_time_constant,
        v_theta
    )

f_expl = car_ode(x_sym, u_sym)
model.f_expl_expr = f_expl

# --- 5. External cost and nonlinear constraint expressions ---
# These are CasADi symbolic expressions, not numerical evaluations. Acados
# generates functions and derivatives from them for use during optimization.
# At each horizon stage the solver chooses a state x and control u, while p
# supplies values set by the controller. In this section the important entries
# are x = [x, y, heading, steering, speed, path_progress] and
# u = [acceleration, steering_rate, path_progress_rate].
# Path progress is a virtual state: it identifies a reference point on the
# track, rather than being the car's heading or its measured position.

# p[0] controls how strongly the stage cost rewards forward progress. It is an
# online parameter, so the two cars can use different values without generating
# two different solvers.
progress_weight = p_sym[0]

# theta_path is arc length along the centerline in units of PROGRESS_SCALE meters
# (s = PROGRESS_SCALE * theta_path). It grows beyond one lap as the car completes laps.
# Keep it unwrapped for progress accounting and the terminal cost, but wrap the arc
# length into [0, length) when evaluating the closed track.
theta_path = x_sym[6]
arc_length = PROGRESS_SCALE * theta_path
path_parameter = arc_length - track_length * ca.floor(arc_length / track_length)

# Evaluate the four-column cubic B-spline [x, y, w_left, w_right] at that parameter.
# p_path is the reference point [x_ref, y_ref] corresponding to the chosen progress
# state; the widths are the track edges' distances left / right of the centerline.
track_values = ca.bspline(path_parameter, ca.DM(track_coefficients), [track_knots], [3], 4, {})
p_path = track_values[0:2]
width_left = track_values[2]
width_right = track_values[3]

# Differentiate the reference position with respect to the whole state, then
# select column 6: dp_path/dtheta_path. Its norm is the distance scale per unit
# of progress; multiplying it by u[2] gives the reference point's path speed.
# The normalized vector points along the track. This division assumes the
# spline tangent is nonzero. The periodic spline joins at the wrapping point,
# although floor itself is not differentiable at the wrap boundary.
path_tangent = ca.jacobian(p_path, x_sym)[:, 6]
path_speed_per_theta = ca.norm_2(path_tangent)
t_norm = path_tangent / path_speed_per_theta

# Decompose the vector from the reference point to the car into local track
# coordinates. A positive lag_error points along the forward tangent; a
# negative one means the car is behind the reference point. Rotating the unit
# tangent 90 degrees gives the left-facing normal, so contour_error is signed
# lateral displacement from the reference point. The reference is selected
# by theta_path; it is not necessarily the geometrically closest track point.
position_error = x_sym[0:2] - p_path
lag_error = ca.dot(t_norm, position_error)
normal = ca.vertcat(-t_norm[1], t_norm[0])
contour_error = ca.dot(normal, position_error)

# The optimizer minimizes the stage cost over the prediction horizon:
# - Squared lag and contour errors discourage deviation from the reference.
#   Their weights, 4.0 and 0.25, determine the relative trade-off.
# - The negative progress term rewards a higher forward reference speed.
# - The squared acceleration and steering-rate terms penalize control effort
#   and rapid steering changes. They do not directly penalize steering angle.
# The weights are tuning choices; changing one affects the resulting trade-off.
stage_cost = (
    4.0 * lag_error**2
    + 0.25 * contour_error**2
    - progress_weight * path_speed_per_theta * u_sym[2]
    + 0.04 * u_sym[0]**2
    + 0.5 * u_sym[1]**2
)

# The final state receives a separate terminal cost. It penalizes the same two
# position errors and rewards unwrapped progress at the end of the horizon.
# Terminal progress weight 20 per unit of theta_path (PROGRESS_SCALE meters). The
# terminal expression has no control input because there is no control at the
# final node. Additional penalties for soft-constraint violations are set in
# the AcadosOcp configuration below, not in these explicit expressions.
terminal_cost = 4.0 * lag_error**2 + 0.25 * contour_error**2 - 20.0 * theta_path

# Register the stage and terminal expressions as external costs. Acados will
# combine them with the configured constraints and solver options below.
model.cost_expr_ext_cost   = stage_cost
model.cost_expr_ext_cost_e = terminal_cost

# Build nonlinear constraint expressions h(x, u, p). These expressions alone
# are not inequalities: their lower/upper bounds and soft-constraint indices
# are configured later in ocp.constraints. A soft constraint can be violated
# using a penalized slack variable; a hard one has no such slack.

# Track corridor. p[1] = margin [m] kept from both edges (half the car's width; the
# reference point is the rear axle centre). The allowed lateral band is
# [-(w_right - margin), w_left - margin]; its centre is offset by
# (w_left - w_right) / 2 from the centerline and its half-width is
# (w_left + w_right) / 2 - margin. The constraint is the squared distance from the
# band's centre point, including lag error (as before: conservative when the
# reference point is not the projection):
#     (contour - centre)^2 + lag^2 <= half_band^2
# fmax prevents a negative half-band if the track is narrower than the margin.
# Huom: ennen 2026-12-11 symmetrinen: |p - p_path| <= halfWidth(theta) - (1.25 - p[1]).
track_margin = p_sym[1]
band_centre = 0.5 * (width_left - width_right)
band_half_width = ca.fmax(0.0, 0.5 * (width_left + width_right) - track_margin)
path_distance_squared = (contour_error - band_centre)**2 + lag_error**2
allowed_path_distance = band_half_width

# The reference point may not advance along the centerline faster than the car does.
# The car's speed along the centerline (curvilinear coordinates) is
#     ds/dt = v cos(psi - psi_path) / (1 - n kappa),
# n = signed lateral offset (contour_error, > 0 left), kappa = centerline curvature
# (> 0 = left turn). Multiplied through by (1 - n kappa) > 0 (inside the track,
# tracklib.check_track: inner wall radius > 0):
#     ||dp_path/dtheta|| theta_dot (1 - n kappa) - v cos(psi - psi_path) <= 0.
# Huom: ennen 2026-12-13 raja oli pelkkä v. Sisäkaarteessa (n kappa > 0) auto etenee
# keskiviivaa pitkin nopeammin kuin v, joten sisälinja ei tuottanut palkkiota: linja jäi
# pitkissä mutkissa ulos ja kierros oli 23.6 % hitaampi kuin optimi (tools/min_time_line.py).
# n on etäisyys vertailupisteestä (ei projektio), joten ehto on tarkka kun lag_error ≈ 0.
path_tangent_derivative = ca.jacobian(path_tangent, x_sym)[:, 6]
path_curvature = ((path_tangent[0] * path_tangent_derivative[1] - path_tangent[1] * path_tangent_derivative[0])
                  / path_speed_per_theta**3)
heading_alignment = ca.cos(x_sym[2]) * t_norm[0] + ca.sin(x_sym[2]) * t_norm[1]  # cos(psi - psi_path)
progress_speed_excess = (path_speed_per_theta * u_sym[2] * (1 - contour_error * path_curvature)
                         - x_sym[4] * heading_alignment)

# Lateral acceleration from the kinematic bicycle model: v^2*tan(steer)/L.
# Later bounds limit it in both directions. Here x[5] is the actual steering angle
# (servo output), x[4] is speed, and wheelbase is L. This constraint is configured as soft.
lateral_acceleration = x_sym[4]**2 * ca.tan(x_sym[5]) / wheelbase

# For each stage, p[2:4] holds the opponent's predicted position at that time.
# The squared-distance expression is nonnegative outside a circle of radius
# p[4]. Squaring avoids a square root; it does not model either car's shape.
# If the radius is zero, return 1 to make the lower-bound constraint inactive.
# This predicted-opponent constraint is soft, so clearance is not guaranteed.
opponent_distance_squared = ca.sumsqr(x_sym[0:2] - p_sym[2:4])
opponent_clearance = ca.if_else(p_sym[4] > 0.0, opponent_distance_squared - p_sym[4]**2, 1.0)

# p[6:8] is the opponent's measured current position; p[8] is the hard-circle
# radius, or zero when disabled. controller.cpp enables it when the cars are
# sufficiently close, and supplies the same measured position to every stage.
# Thus, when enabled, it is a stationary obstacle across this solve's horizon,
# distinct from the moving, soft prediction above. The controller refreshes it
# on the next solve. If the current state is already inside the hard circle,
# the fixed initial state can make the optimization problem infeasible.
actual_opponent_distance_squared = ca.sumsqr(x_sym[0:2] - p_sym[6:8])
actual_opponent_clearance = ca.if_else(p_sym[8] > 0.0, actual_opponent_distance_squared - p_sym[8]**2, 1.0)

# The upper bound of zero below makes this equivalent to v <= p[5]. Each car
# can supply its own maximum speed through this online parameter.
speed_excess = x_sym[4] - p_sym[5]

# Pitoympyrä (friction circle): pitkittäis- ja sivuttaiskiihtyvyyden yhteisvektori
# enintään max_total_accel (rajat alla). Kinemaattisessa mallissa ei ole renkaiden
# liukumista, joten ilman tätä MPC jarruttaa täysillä (-8) samalla kun kääntää rajalla (5):
# yhteensä ~9.7 m/s^2 ≈ μ·g (Gazebo μ = 1), ja Gazebossa auto liukui seinään (2026-12-11).
# Pitkittäiskiihtyvyytenä käytetään ohjausta u[0] (ei vastusta), sivuttaisena samaa
# lauseketta kuin yllä. Pehmeä rajoitus, ks. idxsh.
total_accel_squared = u_sym[0]**2 + lateral_acceleration**2

# Stack the intermediate-stage constraints in a fixed order. The bounds below
# correspond to these entries: path distance <= 0, progress excess <= 0,
# lateral acceleration within its limits, predicted clearance >= 0,
# speed excess <= 0, and measured-position clearance >= 0. Path distance,
# lateral acceleration, and predicted clearance are softened below. The
# initial-stage progress constraint is also softened for starts from rest.
model.con_h_expr = ca.vertcat(
    path_distance_squared - allowed_path_distance**2,
    progress_speed_excess,
    lateral_acceleration,
    opponent_clearance,
    speed_excess,
    actual_opponent_clearance,
    total_accel_squared,
)
model.con_h_expr_0 = model.con_h_expr

# The terminal node uses the final state and parameters but has no control u.
# Consequently, progress_speed_excess (which depends on u[2]) is omitted.
# The remaining entries keep the same meanings, with separate terminal bounds
# and soft-constraint indices configured below.
model.con_h_expr_e = ca.vertcat(
    path_distance_squared - allowed_path_distance**2,
    lateral_acceleration,
    opponent_clearance,
    speed_excess,
    actual_opponent_clearance,
)

# --- 6. AcadosOcp ---
ocp = AcadosOcp()
ocp.model = model

ocp.dims.N = N

# Kustannustyyppi
ocp.cost.cost_type   = 'EXTERNAL'
ocp.cost.cost_type_e = 'EXTERNAL'

# Rajoitukset
max_accel    = 4.0
# Jarrutus -8 -> -4 (2026-12-11): Gazebon auto on takavetoinen ja jarruttaa vain takapyörillä;
# niiden kuorma (~puolet, jarrutuksessa vähemmän) riittää μ = 1:llä ~4–5 m/s^2:iin. Kovempi
# jarrutus lukitsi takapyörät ja auto pyörähti kaarteessa seinään (progress_weight 8).
max_brake    = -4.0
max_steer_rate = 1.0
# Reference point speed along the track: 10 m/s in theta units (the former 1.0 rad/s
# was 8.8 m/s); the car's speed is limited by p[5] and progress <= v anyway.
max_vtheta   = 10.0 / PROGRESS_SCALE
max_steer    = 0.65    # sama kuin Robot::move
max_speed    = 200.0
# Sivukiihtyvyys ja pitoympyrä [m/s^2]; μ·g ≈ 9.8 Gazebossa. 2026-12-13: 5 / 7 -> 7 / 8.5,
# haettu omalla simulaatiolla dynaamisella fysiikalla (mpc_benchmark --dynamic, 30 s):
# 5/7 2.82, 6/8 2.95, 7/8.5 3.13, 7/9 3.13 kierrosta; 8/9.5 ajoi ulos (kinemaattisessa
# fysiikassa 8/9.5 oli nopein, 3.32: siksi rajat haetaan dynaamisella fysiikalla).
max_lateral_accel = 7.0
max_total_accel = 8.5

# Ohjausrajoitukset
ocp.constraints.lbu = np.array([max_brake, -max_steer_rate, 0.0])
ocp.constraints.ubu = np.array([max_accel,  max_steer_rate, max_vtheta])
ocp.constraints.idxbu = np.arange(3)

# Tilarajoitukset (delta=3, v=4)
ocp.constraints.lbx = np.array([-max_steer, 0.0])
ocp.constraints.ubx = np.array([ max_steer, max_speed])
ocp.constraints.idxbx = np.array([3, 4])

ocp.constraints.lh = np.array([-1e15, -1e15, -max_lateral_accel, 0.0, -1e15, 0.0, 0.0])
ocp.constraints.uh = np.array([0.0, 0.0, max_lateral_accel, 1e15, 0.0, 1e15, max_total_accel**2])
ocp.constraints.lh_0 = ocp.constraints.lh.copy()
ocp.constraints.uh_0 = ocp.constraints.uh.copy()
ocp.constraints.lh_e = np.array([-1e15, -max_lateral_accel, 0.0, -1e15, 0.0])
ocp.constraints.uh_e = np.array([0.0, max_lateral_accel, 1e15, 0.0, 1e15])

ocp.constraints.idxsh_0 = np.array([0, 1, 2, 3, 4, 5, 6])
ocp.constraints.idxsh = np.array([0, 2, 3, 6])
ocp.constraints.idxsh_e = np.array([0, 1, 2])
for suffix, weights in (('_0', [1000.0, 1000.0, 1000.0, 10000.0, 1000.0, 10000.0, 100.0]),
                        ('', [1000.0, 1000.0, 10000.0, 100.0]),
                        ('_e', [1000.0, 1000.0, 10000.0])):
    for penalty in ('Zl', 'Zu', 'zl', 'zu'):
        setattr(ocp.cost, penalty + suffix, np.array(weights))

# Alkutila (päivitetään joka iteraatio)
ocp.constraints.x0 = np.zeros(7)

# Online-parametrit
ocp.parameter_values = np.array([3.0, 0.15, 0.0, 0.0, 0.0, 200.0, 0.0, 0.0, 0.0])

# Aika-askel
ocp.solver_options.tf = N * dt

# --- 7. Solver-asetukset ---
ocp.solver_options.qp_solver        = 'PARTIAL_CONDENSING_HPIPM'
ocp.solver_options.hessian_approx   = 'GAUSS_NEWTON'   # EXTERNAL cost vaatii tämän
ocp.solver_options.integrator_type  = 'ERK'            # Explicit Runge-Kutta (= RK4)
ocp.solver_options.nlp_solver_type  = 'SQP_RTI'        # Reaaliaikaan sopiva
ocp.solver_options.nlp_solver_max_iter = 1             # RTI: 1 iteraatio / askel
ocp.solver_options.sim_method_num_stages = 4           # RK4
ocp.solver_options.sim_method_num_steps  = 1
ocp.solver_options.print_level      = 0
ocp.solver_options.levenberg_marquardt = 10.0
ocp.solver_options.qp_solver_iter_max = 50              # Enemmän QP-iteraatioita
ocp.solver_options.qp_tol            = 1e-4

# --- 8. Generoi & käännä C-koodi ---
ocp_solver = AcadosOcpSolver(ocp, json_file='nmpc_acados.json')
print("Acados solver generoitu ja käännetty.")
