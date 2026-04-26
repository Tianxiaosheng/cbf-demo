# CBF longitudinal following demo

This demo is intentionally narrowed to one easy-to-understand scenario:

- Ego vehicle follows a slower obstacle in the same lane.
- The nominal controller keeps accelerating.
- The CBF filter modifies only the longitudinal acceleration.

The safety function is:

`h = gap - d_min - T * max(v_ego - v_obs, 0)`

Meaning:

- `gap`: bumper-to-obstacle distance
- `d_min`: standstill safety buffer
- `T * max(v_ego - v_obs, 0)`: extra space needed when ego is closing in

When `h` gets small, the filter reduces acceleration. When the constraint becomes active, the solver projects the nominal acceleration onto the safe interval.

## Why this `h` works

This demo uses a longitudinal car-following interpretation of CBF.

We want the ego car to keep enough space to the obstacle ahead. A natural safe set is:

`h(x) >= 0`

where

`gap = x_obs - x_ego - r_obs`

and the safety function is defined as

`h(x) = gap - d_min - T * max(v_ego - v_obs, 0)`

This can be read in three parts:

- `gap`: the actual bumper-to-obstacle distance
- `d_min`: a static standstill safety margin
- `T * max(v_ego - v_obs, 0)`: an additional dynamic margin that appears only when the ego car is closing in on the obstacle

So this `h` says:

- if ego is not closing in, safety mainly depends on keeping at least `d_min`
- if ego is faster than the obstacle, the required safe distance grows with relative speed

That makes the constraint easier to understand than a more abstract barrier chosen only for mathematical convenience.

## State And Dynamics

The vehicle state in this demo is:

`x = [p_x, p_y, v, theta]^T`

The control is:

`u = [a, delta]^T`

with

- `a`: longitudinal acceleration
- `delta`: steering input

The kinematic model used in code is:

`dot(p_x) = v cos(theta)`

`dot(p_y) = v sin(theta)`

`dot(v) = a`

`dot(theta) = v tan(delta) / L`

In the current demo we only use a straight-lane scenario, so the key control effect is through `a`.

## From `h(x)` To The CBF Constraint

For a control-affine system

`dot(x) = f(x) + g(x)u`

the standard first-order CBF condition is:

`dot(h)(x, u) + alpha h(x) >= 0`

Using Lie derivatives, this becomes:

`L_f h(x) + L_g h(x) u + alpha h(x) >= 0`

This is the exact inequality enforced in the code.

## Deriving `L_f h` And `L_g h`

For the current implementation, let

`v_x = v cos(theta)`

`v_rel = max(v_x - v_obs, 0)`

Then

`h(x) = (x_obs - p_x - r_obs) - d_min - T v_rel`

When the ego vehicle is closing in, `v_x > v_obs`, the `max` term is active and we can differentiate directly:

`partial h / partial p_x = -1`

`partial h / partial v = -T cos(theta)`

`partial h / partial theta = T v sin(theta)`

so the gradient used in code is:

`nabla h = [-1, 0, -T cos(theta), T v sin(theta)]`

When the ego vehicle is not closing in, the relative-speed term is inactive, and the demo uses the simpler gradient:

`nabla h = [-1, 0, 0, 0]`

This is exactly what [src/barrier_function.cpp](src/barrier_function.cpp) implements.

Using the model dynamics:

`L_f h = partial h / partial x * f(x) + v_obs`

The extra `+ v_obs` appears because the obstacle position is moving forward with speed `v_obs`, so the gap itself changes over time.

The control-dependent part is:

`L_g h = partial h / partial x * g(x)`

In this demo, the dominant term is the coefficient multiplying acceleration `a`, so the constraint directly limits how much positive acceleration is still safe.

## Final Constraint Used By The Solver

For each obstacle, the code builds one linear inequality:

`L_f h + L_g h u + alpha h >= 0`

Since `u = [a, delta]^T`, this is:

`L_f h + L_g h[0] a + L_g h[1] delta + alpha h >= 0`

Rearranging for acceleration gives:

`L_g h[0] a >= -L_f h - alpha h - L_g h[1] delta`

Because this demo keeps steering fixed near zero, the inequality effectively becomes a bound on admissible acceleration.

That is the key educational point:

- nominal control wants to accelerate
- CBF translates safety into a linear inequality on acceleration
- the QP layer enforces that inequality while staying as close as possible to the nominal command

## How It Enters The QP Step

Conceptually, the controller solves:

`min ||u - u_nom||^2`

subject to

`L_f h + L_g h u + alpha h >= 0`

and actuator bounds.

In this teaching demo, because the scenario is intentionally one-dimensional in spirit, the solver is simplified even further:

- it first clamps the nominal control to actuator limits
- it converts each CBF inequality into a lower or upper bound on acceleration
- it intersects all these bounds with `[a_min, a_max]`
- it projects the nominal acceleration onto the resulting safe interval

So the implemented QP step is not a heavy generic optimizer. It is a transparent projection onto the feasible set induced by the CBF constraint. See [src/qp_solver.cpp](src/qp_solver.cpp).

## Intuition For `alpha h`

The term `alpha h` controls how aggressively the controller reacts as the system approaches the boundary.

- if `h` is large, the system is comfortably safe and the constraint is loose
- if `h` becomes small, `alpha h` shrinks and the inequality forces stronger intervention
- if `h` approaches zero, the controller must choose `u` so that `dot(h)` does not let the state leave the safe set

In other words, `alpha` controls how quickly the controller pushes the system back toward safer states.

## Straight-Line Simplification

The full state still contains `theta` and `delta`, but in this demo the scenario is straight-lane following, so you can mentally simplify to:

`theta = 0, delta = 0, v_x = v`

Then the barrier becomes:

`h = gap - d_min - T * max(v - v_obs, 0)`

and the CBF inequality is easiest to interpret as a direct restriction on longitudinal acceleration.

That is why this demo is useful for first understanding where CBF constraints come from before moving on to more general lateral or multi-obstacle cases.

## Flow From `h(x)` To Safe Acceleration

The whole constraint-generation path in this demo can be summarized as follows:

```mermaid
flowchart TD
		A[State and obstacle data<br/>p_x, v, theta, x_obs, v_obs] --> B[Compute gap<br/>gap = x_obs - p_x - r_obs]
		B --> C[Compute relative closing term<br/>v_rel = max(v cos(theta) - v_obs, 0)]
		C --> D[Build barrier function<br/>h = gap - d_min - T v_rel]
		D --> E[Compute gradient nabla h]
		E --> F[Compute Lie derivatives<br/>L_f h and L_g h]
		F --> G[Build CBF inequality<br/>L_f h + L_g h u + alpha h >= 0]
		G --> H[Rewrite as acceleration bound<br/>a_lower <= a <= a_upper]
		H --> I[Intersect with actuator limits<br/>a in a_min, a_max]
		I --> J[Project nominal control<br/>u_nom to closest safe control]
		J --> K[Apply safe acceleration]
```

If you only remember one line, it is this:

- `h(x)` defines what safe means
- `L_f h + L_g h u + alpha h >= 0` defines how control must act to stay safe
- the solver turns that into a directly usable acceleration interval

## Formula To Code Mapping

This section maps each mathematical object to the code that computes it.

### 1. Safety function `h(x)`

Mathematical definition:

`h = gap - d_min - T * max(v_ego - v_obs, 0)`

Code location:

- `gap`, `relative_speed`, and final `h` are built in [src/barrier_function.cpp](src/barrier_function.cpp)

In the code this is implemented as:

- `ego_speed_x = x(2) * cos(x(3))`
- `relative_speed = max(0, ego_speed_x - obs.vx)`
- `gap = obs.x - x(0) - obs.radius`

### 2. Gradient `nabla h`

Mathematical form when closing in:

`nabla h = [-1, 0, -T cos(theta), T v sin(theta)]`

Mathematical form when not closing in:

`nabla h = [-1, 0, 0, 0]`

Code location:

- the gradient is assembled in [src/barrier_function.cpp](src/barrier_function.cpp)

The implementation explicitly checks whether `ego_speed_x > obs.vx` and only activates the velocity-dependent terms in that case.

### 3. Drift term `L_f h`

Mathematical definition:

`L_f h = nabla h * f(x) + v_obs`

Code location:

- `model.f(x)` comes from [src/vehicle_model.cpp](src/vehicle_model.cpp)
- `Lf_h = obs.vx + grad_h * model.f(x)` is computed in [src/barrier_function.cpp](src/barrier_function.cpp)

Interpretation:

- `nabla h * f(x)` is how the ego vehicle dynamics change the barrier without control
- `+ v_obs` accounts for the obstacle moving forward and changing the gap

### 4. Control term `L_g h`

Mathematical definition:

`L_g h = nabla h * g(x)`

Code location:

- `model.g(x)` comes from [src/vehicle_model.cpp](src/vehicle_model.cpp)
- `Lg_h = grad_h * model.g(x)` is computed in [src/barrier_function.cpp](src/barrier_function.cpp)

Interpretation:

- this term tells us how the control input affects the barrier growth rate
- in this demo the most important component is `Lg_h(0)`, the coefficient of acceleration `a`

### 5. CBF constraint itself

Mathematical inequality:

`L_f h + L_g h u + alpha h >= 0`

Code location:

- the constraint object is created in [src/cbf_filter.cpp](src/cbf_filter.cpp)
- each constraint stores `Lf_h`, `Lg_h`, `h`, and `alpha`

This is where the mathematical derivation first becomes an actual machine-usable inequality.

### 6. Conversion from CBF inequality to acceleration bounds

Starting from:

`L_f h + L_g h[0] a + L_g h[1] delta + alpha h >= 0`

the solver rearranges it into a bound on `a`:

`L_g h[0] a >= -L_f h - alpha h - L_g h[1] delta`

Code location:

- this rearrangement happens in [src/qp_solver.cpp](src/qp_solver.cpp)
- the right-hand side is stored as
	`rhs = -cons.Lf_h - cons.alpha * cons.h - cons.Lg_h(1) * u(1)`
- the bound is then divided by `accel_coeff = cons.Lg_h(0)`

Depending on the sign of `accel_coeff`, the inequality becomes either:

- a lower bound on acceleration, or
- an upper bound on acceleration

### 7. QP-style projection step

Conceptual optimization problem:

`min ||u - u_nom||^2`

subject to CBF and actuator constraints.

Code location:

- the teaching version solves this by interval projection in [src/qp_solver.cpp](src/qp_solver.cpp)

Implementation steps:

- clamp `u_nom` to actuator limits
- collect all lower and upper bounds on acceleration
- intersect them with `a_min` and `a_max`
- project the nominal acceleration onto the resulting feasible interval

So while the README talks in QP language, the implemented solver is intentionally simpler and easier to inspect than a full generic QP package.

### 8. Constraint construction and control output path

The end-to-end runtime path is:

- [src/main.cpp](src/main.cpp): sets scenario, nominal control, and simulation loop
- [src/safety_manager.cpp](src/safety_manager.cpp): calls the CBF filter and exposes summary metrics
- [src/cbf_filter.cpp](src/cbf_filter.cpp): builds one CBF constraint per obstacle and calls the solver
- [src/qp_solver.cpp](src/qp_solver.cpp): computes the safe acceleration interval and projected control
- [src/vehicle_model.cpp](src/vehicle_model.cpp): propagates the state with the returned control

That means the mathematical pipeline maps almost one-to-one to the source tree:

- define `h`
- differentiate `h`
- build `L_f h + L_g h u + alpha h >= 0`
- convert it into acceleration bounds
- apply the closest safe control

Architecture:

- `VehicleModel`: kinematic propagation
- `BarrierFunction`: computes `h`, `Lf h`, `Lg h`
- `QPSolver`: projects nominal acceleration onto the safe interval
- `CBFFilter`: builds constraints and returns safe control
- `SafetyManager`: small facade that exposes `computeSafeControl()` and `getSafetyReport()`

The earlier phase / reversibility scaffolding has been removed from the public path so the code now matches the demo story directly.

Run:

```bash
mkdir -p build
cd build
cmake ..
make -j4
./cbf_demo
```

Outputs:

- Console summary comparing nominal control and CBF-filtered control
- `cbf_trace.csv` in the current working directory for plotting or spreadsheet inspection

CSV columns:

- `time`
- `obstacle_x`
- `dist_no_cbf`
- `dist_with_cbf`
- `v_no_cbf`
- `v_with_cbf`
- `a_no_cbf`
- `a_with_cbf`

Optional plot helper:

```bash
python3 tools/plot_trace.py cbf_trace.csv
```


