# Minimum snap for repeated replanning

This solver implements the reduced formulation and active-set optimizer proposed in [the review of PR #747](https://github.com/pennaerial/monorepo/pull/747#issuecomment-8218253915). The fixed-time solver uses one group of three unknowns at each interior waypoint. The time optimizer uses damped BFGS and an active-set quadratic program. The optional C++ module accelerates the repeated numerical work. The public mission configuration, normalized coefficients, trajectory samples and timing result keep their existing interfaces.

## Build and test

Use the flight package’s Python environment with NumPy, SciPy, Pydantic 2 and DAQP. The optional extension requires pybind11, Python development headers and a C++17 compiler. Run these commands from the repository root on the target machine.

```sh
cd ros_ws/src/iarc/iarc_flight
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
(
  cd iarc_flight/trajectories
  suffix=$(python -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
  c++ -std=c++17 -O3 -fPIC -shared -fvisibility=hidden $(python -m pybind11 --includes) \
      _min_snap_native.cpp -o "_min_snap_native$suffix"
)
python -c 'from iarc_flight.trajectories import _min_snap_native as kernel; print(kernel.__file__)'
python -m pytest -q test/test_min_snap.py test/test_min_snap_optimized.py
```

Build once per Python ABI and target architecture. For an installed ROS package, place the extension alongside the imported trajectory modules. Without the extension, the solver uses NumPy and LAPACK. Without DAQP, multi-leg timing uses SciPy SLSQP.

## Start with the two questions

1. **Given the times, how should the vehicle move?** The inner solver chooses the smoothest motion through the waypoints by minimizing the integral of squared snap. Snap is the rate of change of jerk. In this step the durations are fixed.
2. **Which times should we use?** The outer solver tries to shorten the flight while respecting sampled speed and acceleration limits. Each proposed set of times requires a new answer to the first question.

The word **reduced** refers to the inner problem. **Active-set SQP** refers to the outer problem. The C++ extension accelerates the arithmetic shared by both. The important idea for replanning is to reuse the same small building blocks across routes and reuse each numerical factorization within a trial. The search still starts from a fresh timing estimate on each new route.

For an overview, read the two-leg example and the mission trace. Sections 1–5 derive the equations. The symbol ᵀ means transpose, M is the leg count, and T denotes duration in seconds. We use T for one leg or the full vector of durations, depending on context.

## What runs once and what runs again?

| When | Work |
| --- | --- |
| Build or deployment | Compile the optional C++ module for the target CPU and Python ABI. The solver never invokes a compiler. |
| First use in a process | Construct the unit-leg Hermite and cost tables for position and yaw. Construct the 12- and 400-sample tables on demand. These tables depend on derivative order and grid size, independently of route shape and leg count. |
| New route | Read displacements, limits and yaw differences. Form an initial duration vector, reset the optimizer's curvature matrix and penalty weights, and allocate the outputs. |
| Every new candidate time vector | Update local matrix entries, factor the reduced system and solve it. The shape, constraint values and time sensitivities can all change. DAQP sets up and solves a local subproblem at each outer iteration. |
| After the final candidate | Check the denser grid and rescale. Build the output position and yaw polynomials when constructing a trajectory. |
| Query a finished trajectory | Locate one leg, reuse its clock and powers for position, velocity, acceleration and yaw. No optimizer runs here. |

The native Cholesky solver retains scratch capacity per thread. It grows as needed and clears numerical contents before reuse. Its largest sensitivity buffer grows quadratically with the largest leg count seen. NumPy still creates arrays for the returned data, the Jacobian and optimizer state. Cached Python tables have bounded sizes. A different waypoint count alone never evicts the Hermite or sample tables. Repeated calls in a process benefit from the cache even when every coordinate is new. A process restart pays import and first-use costs again.

We deliberately start each route with a new timing guess. Reusing the last route's durations, multipliers or factorization would require knowing which legs still correspond and what changed. The benchmarks include the cost of starting each new route independently.

## A two-leg example you can solve by hand

Fly in one dimension from A at 0 m, through B at 1 m, to C at 2 m. Give each leg one second. At A and C, velocity, acceleration and jerk are zero. At B, position is known, so **only three numbers are missing**. How fast should we cross B, what acceleration should we have there, and how fast should that acceleration be changing?

The two seventh-degree curves together have 16 coefficients. After we express them in terms of their endpoint states, the three unknowns at B satisfy the following system. These numbers come from the actual unit-time cost table in `_hermite(4)`. Sections 2 and 3 below explain where that table comes from.

```text
[ 51840     0   960 ] [ v ]   [ 100800 ]
[     0  2400     0 ] [ a ] = [      0 ]
[   960     0    32 ] [ j ]   [   1680 ]
```

The middle row gives `a = 0`. Dividing the last row by 32 gives `j = 52.5 − 30v`. Substitute that into the first row and solve. The crossing state is **2.1875 m/s, 0 m/s² and −13.125 m/s³**. The vehicle is moving fastest at the midpoint. Its acceleration passes through zero as it switches from speeding up to slowing down. The negative jerk describes that transition.

Using those three values, the first leg has position

```text
p(s) = 4.375s⁴ − 5.25s⁵ + 2.1875s⁶ − 0.3125s⁷
```

At `s = 0` the position and first three derivatives vanish. At `s = 1` the coefficients add to 1 m. Differentiating once and substituting 1 gives 2.1875 m/s because this leg lasts one second. The second leg starts with that same physical velocity, acceleration and jerk. We have solved for the best motion through B without requiring a stop there.

### Now change just the second leg

The implementation produced these crossing states with the same three positions.

| Durations A–B and B–C | Velocity at B | Acceleration at B | Jerk at B |
| --- | ---: | ---: | ---: |
| 1.0 s and 1.0 s | 2.1875 m/s | 0 m/s² | −13.1250 m/s³ |
| 1.0 s and 1.2 s | 2.0548 m/s | −0.3647 m/s² | −11.0916 m/s³ |

Even though the first duration did not change, the best first curve changed. The two legs share B. Giving the second leg extra time lets the vehicle begin slowing down before B. Reusing the old first polynomial would force the wrong crossing state.

At the original times the solver also gives `∂v(B)/∂T₂ = −1.09375 m/s²`. A 0.01 s increase in the second duration should therefore lower the crossing speed by about 0.01094 m/s. That is a **local prediction**. The time optimizer uses these slopes to propose changes, then solves the actual equations again to check the proposal. This is why obtaining all the slopes cheaply matters.

## 1. Choose the unknowns at each waypoint

Imagine four positions A, B, C and D, with a duration for each of the three legs. The vehicle is at rest at A and D. It has to hit B and C, but we can choose how it flies through them. For one spatial coordinate, put

```text
uB = [vB, aB, jB]ᵀ          uC = [vC, aC, jC]ᵀ
```

These are velocity, acceleration and jerk. The curve entering B and the one leaving B use the same triple. Matching these derivatives is automatic. For three legs this leaves **six** scalar unknowns per coordinate. A coefficient-based solve uses 24. The dense formulation adds multipliers as well.

Why are six enough? A degree-seven polynomial has eight coefficients. Position, velocity, acceleration and jerk at each of its endpoints give eight conditions. Once we know the two interior triples, every leg is completely determined.

## 2. Turn endpoint motion into a polynomial

For a leg lasting `T` seconds use `s = (t − t₀)/T`. Position at the start is a constant offset. The remaining data for one axis are listed below. L and R denote the left and right endpoints.

```text
z = [pR − pL, T vL, T² aL, T³ jL, T vR, T² aR, T³ jR]ᵀ
```

The factors of `T` convert physical derivatives into derivatives with respect to the unit clock. For example, at a shared waypoint with velocity 3 m/s and adjacent durations 2 s and 4 s, the two derivatives with respect to `s` are 6 and 12. Dividing by the appropriate duration recovers 3 m/s on both sides.

A Hermite basis is a collection of polynomials, each designed to set one endpoint condition to one and the others to zero. Stack their coefficient columns into `H`. Then `c = H z` with `pL` added to the constant term. For example the displacement column corresponds to `35s⁴ − 84s⁵ + 70s⁶ − 20s⁷`. It moves from zero to one with zero first, second and third derivatives at both ends.

In `_hermite`, a left-end basis includes `(1 − s)ʳ` to force the first `r` endpoint conditions at the right to vanish. Near zero, a truncated expansion of `1/(1 − s)ʳ` cancels that factor through the required order. Multiplying by `sʲ / j!` chooses the left derivative to set. Reflecting the polynomial about `s=1/2` gives the right-end basis, with a sign change for odd derivatives. The coefficient sums use integers before division. All routes share the resulting table. Yaw uses order two and a single unknown yaw rate per interior waypoint.

## 3. Build the equations from neighboring legs

Snap is the fourth time derivative of position. Squaring it and integrating over a leg gives

```text
J for one leg = (1/T⁷) × ∫₀¹ ‖d⁴p/ds⁴‖² ds
```

Four derivatives give `1/T⁴`, squaring gives `1/T⁸`, and changing the integration variable gives back one `T`. Since the polynomial is linear in `z`, its squared derivative integrates to a quadratic in `z`. Holding positions fixed, sum over the legs and write the cost for one coordinate as

```text
J(u) = uᵀ K u − 2 bᵀ u + constant
```

Setting its gradient to zero gives `K u = b`. One can build the local quadratic by integrating products of differentiated basis functions. The implementation gets the same gradient more directly. Integration by parts gives the right endpoint's half-gradient with respect to velocity, acceleration and jerk as `[p⁽⁶⁾, −p⁽⁵⁾, p⁽⁴⁾]ᵀ`. The left endpoint contributes its negative evaluated at the left. `Q` stores those six linear expressions on the unit leg. Its displacement column supplies the load on the right side. The other columns supply matrix entries.

Leg A–B contributes only to B. B–C couples B and C. C–D contributes only to C. With four interior waypoints, the pattern becomes

```text
[ D₁   E₁    0    0  ] [ u₁ ]   [ b₁ ]
[ E₁ᵀ  D₂    E₂   0  ] [ u₂ ] = [ b₂ ]
[ 0    E₂ᵀ   D₃   E₃ ] [ u₃ ]   [ b₃ ]
[ 0    0     E₃ᵀ  D₄ ] [ u₄ ]   [ b₄ ]
```

Every block is `3 × 3`. The three entries in a block refer to **velocity, acceleration and jerk**. Spatial coordinates form separate right-hand sides. The matrix is symmetric because it comes from a quadratic cost. It is positive definite because a zero-cost change would require a cubic perturbation on every leg. Matching through jerk makes that a single cubic, and the fixed initial state forces it to vanish.

Cholesky factors `K = L Lᵀ` without pivoting for this positive-definite system. We solve `L y = b` forwards, then `Lᵀ u = y` backwards. Only six diagonals including the main one are needed for position. The work and storage for the fixed-time solve grow linearly in the leg count `M`. The Python path uses LAPACK's `dpbtrf` and `dpbtrs`. The native path specializes the same band operations for position and yaw, stores reciprocal pivots, and processes contiguous columns together.

## 4. Differentiate without perturbing every time

Changing the duration of leg B–C affects its two endpoint contributions directly. After solving the coupled equations, motion elsewhere can change too. Differentiate `K u = b` with respect to `Tⱼ`.

```text
K (∂u/∂Tⱼ) = ∂b/∂Tⱼ − (∂K/∂Tⱼ) u
```

The right side starts with at most two nonzero blocks. All columns reuse the factorization from the shape solve. A matrix term coupling derivative orders `i` and `j` scales as `T^(i + j − 7)` for snap. Treat displacement as order zero. For instance a velocity–acceleration term scales as `1/T⁴`, so its derivative is the term times `-4/T`. The table `dQ` stores these exponent multipliers. The code also differentiates the `Tⁱ` factors used to form `z`.

The cached sample rows combine the Hermite basis with a derivative operator. At a sample, write `X = Bₘ z / Tᵐ` for velocity or acceleration and `g = Xᵀ X / ℓ²` for the squared fraction of its limit. Here ℓ is that leg’s speed or acceleration limit. A value of 0.81 means 90% of the limit. The differential is `2 Xᵀ dX / ℓ²`, including the clock contribution `−2mg/T` when differentiating that leg's own duration. The native loop accumulates this dot product directly. The Python path combines the sample weights before multiplying by all duration columns.

The full Jacobian has `24M` rows and `M` columns. Even a fast implementation needs quadratic output space to return it. The fixed-time linear complexity does not extend to the full planner.

## 5. Find shorter times

Start from the distances, per-leg speed and acceleration limits, a minimum of 0.1 seconds and any yaw floor. For each leg, the initial guess takes the largest of its time floor, 1.5 times distance divided by the speed limit, and the square root of six times distance divided by the acceleration limit. A dense peak check adjusts that estimate. For one leg the normalized curve is already known. Its unit-time peak speed `v` and acceleration `a` give the dense-grid answer directly as `max(0.1 s, yaw floor, v / speed limit, √(a / acceleration limit))`, omitting the yaw term if disabled.

The yaw floor is the absolute shortest angular difference divided by the configured yaw rate. For several legs we minimize `sum(T)`. A negative step shortens a duration. Suppose a speed ratio squared is 1.08, and its derivative with respect to one duration is `-0.4` per second. Changing only that duration by `+0.20` s moves the linear approximation to 1.00. Many checks depend on several times at once, so we solve for all the changes together.

A **quadratic program**, or QP, minimizes a quadratic expression subject to linear constraints. **Sequential quadratic programming** means solving a succession of these simpler problems as our estimate improves. There are two matrices worth keeping separate. The shape matrix K comes exactly from the smoothness cost. The matrix B estimates how the constrained timing problem bends near the current durations.

At each step let `G` be the Jacobian of the squared ratios `g`. Sequential quadratic programming (SQP) solves a local model for a step `d`.

```text
Minimize    sum(d) + ½ dᵀ B d
Subject to  G d ≤ 1 − g
            T + d ≥ lower bounds
```

The first term adds up the time changes. The second discourages large changes in directions where the model predicts strong curvature. The inequalities are the tangent-plane estimates of the sampled limits and the lower bounds on time.

* **Active set.** DAQP solves this quadratic program. An active inequality is tight at the proposed solution. For example, the vehicle might just reach the speed limit on one leg while remaining well below the acceleration limit. An active-set solver adjusts which inequalities it treats as equalities until the constrained optimum is consistent with the other inequalities. The Python code first screens the rows sent to DAQP. The first attempt includes checks with `g > 0.75` and all time bounds. We then check the proposed step against every linearized row. If one fails beyond tolerance, we solve again with the full set. This saves work when only a few samples matter.
* **Line search.** The planes are local approximations. Evaluate the true sampled ratios at the trial durations. Score total time plus a weighted sum of positive violations. Weights track the QP multipliers, which measure how costly each binding constraint is. If a full step makes insufficient progress, quadratic interpolation shortens the step and we try again.
* **Curvature.** `B` starts at the identity. The objective is linear, but the constraints curve. With fixed multipliers `λ`, the change in the gradient of the constrained objective is `y = (G_new − G_old)ᵀ λ`. For the accepted step `s`, BFGS, a rule for learning curvature from successive gradients, updates `B` so it predicts that observed change.

```text
B_new = B − (Bs)(Bs)ᵀ / (sᵀBs) + yyᵀ / (sᵀy)
```

If `sᵀ y` is too small, Powell damping mixes `y` with `Bs` to keep the quadratic model positive definite. No second derivatives of the full trajectory are required.

The active solver stops at the current times when the proposed step is below `0.00001` seconds in maximum absolute component with maximum sampled ratio squared at most `1.0000001`. The implementation allows 40 outer iterations and 10 trial step lengths per iteration. If DAQP is absent, the QP reports failure, the line search fails or the iteration budget runs out, the allocator retries SciPy SLSQP from the original guess. If SLSQP also reports failure, the result flags failure and uses the initial estimate.

## 6. Follow a real 16-leg replan

This trace came from running the compiled implementation on the repository's boustrophedon mission, starting from (0, 0, −3) m at yaw zero. The numbers below are **seconds of planned flight**, distinct from the milliseconds the computer spends finding that plan.

At 16 legs there are 16 duration variables and 384 sampled inequalities, from two limits at 12 points on each leg. Each trial with a Jacobian solves a 45-row system for the three axes. Its derivative calculation solves 48 more right-hand sides with the same factor, one per axis per duration.

| Candidate evaluated | Total flight time | Largest squared ratio | Rows sent to DAQP for the next step, excluding time bounds |
| --- | ---: | ---: | ---: |
| Initial guess | 69.9044 s | 0.99754 | 12 |
| After first step | 56.1953 s | 1.00202 | 16, then all 384 |
| After second step | 39.3489 s | 1.63867 | 154 |
| After third step | 43.1629 s | 1.16987 | 134 |
| After fourth step | 45.1029 s | 1.01733 | 129 |
| After fifth step | 45.3504 s | 1.00029 | 126 |
| Last trial on the 12-point grid | 45.3548 s | 1.0000000015 | 126 |

**Why the second QP ran twice.** The first attempt with 16 near-limit rows proposed shortening total time by 30.69 s. At least one omitted linearized inequality would have failed. The code therefore solved the model again with all 384 rows. That reduced the proposed saving to 16.85 s. At the final trial, 126 rows passed the initial screen and only 13 sampled inequalities had a positive multiplier above 0.00000001. Screening rows and identifying the binding constraints are two distinct steps.

**Why the time jumped back up.** A linear model is accurate only nearby. Even the full linearized QP led to a 39.35 s candidate with a worst ratio of about √1.63867, or 128% of a limit. A merit function trades flight time against the current violation penalties during the search. Intermediate candidates can violate limits. The next iterations put time back into the legs that needed it. The planner never returned the 39.35 s trial.

**What finally got returned.** The 400-point check found a peak between coarse samples. A uniform stretch of 1.0020592 changed 45.3548 s to **45.4482 s**. In this run the search used 10 evaluations of the full ratio table and its Jacobian, and 11 DAQP calls including the retry. Different routes can take different numbers of steps.

## 7. What makes repeated solves faster?

There are three different kinds of reuse. The distinction matters when the vehicle receives a new route while the program is running.

| Situation | What stays useful | What the implementation computes again |
| --- | --- | --- |
| Same trial durations, many partial derivatives | One factorization of the shape matrix | New right-hand sides and triangular solves |
| New trial durations in one plan | Unit-time tables, scratch capacity, current BFGS matrix and penalty history | Duration-dependent matrix entries, factors, curve, Jacobian and QP |
| Fresh route in the same process | Compiled code, unit-time tables, sample tables and available scratch capacity | Initial guess, optimizer state, numerical solves and final checks |

If only positions change and durations stay identical, the matrix is mathematically reusable because it depends on durations. The current code still factors it again on a fresh call. It does not cache numeric factors across plans or warm-start from the preceding flight. The biggest measured gain comes from making each solve cheaper, including solves for routes the process has never seen.

### How the implementation divides the work

| Source | Responsibility | Why it matters |
| --- | --- | --- |
| [min_snap.py](min_snap.py) | `_hermite` constructs reusable tables. `_solve_endpoints` selects the compiled or LAPACK path. `solve_min_derivative` reconstructs coefficients. | Keeps the mission API unchanged. The repeated limit checks use endpoint data directly. |
| [_min_snap_native.cpp](_min_snap_native.cpp) | `endpoints` assembles the band, `System::factor` computes Cholesky, and `System::solve` sweeps through all columns. | No full matrix of zeros. Each row stores at most six consecutive values for position. Divisions by the same pivot become multiplies by a stored reciprocal. |
| [_min_snap_native.cpp](_min_snap_native.cpp) | `ratios` combines sampling and differentiation. `peaks` keeps running maxima. | Avoids storing a 3D derivative vector per sample and duration, and a dense array of every sampled vector for peak checking. |
| [min_snap_time.py](min_snap_time.py) | Python runs `_active_sqp`, chooses trial steps, updates BFGS and calls DAQP. | The compiled module accelerates the repeated arithmetic. DAQP handles the small constrained QPs. Python controls acceptance, stopping and fallback. |

In the local paired measurements on an Intel i7-13700H with a single BLAS thread, new 16-leg inputs with alternating route lengths took **24.58 ms** at the median with the review version. Keeping SLSQP and using the reduced native kernel took **12.05 ms**. Using that kernel with the active-set optimizer took **6.01 ms**. At a constant count of 16 legs with fresh coordinates each time, the last configuration took **5.83 ms**. The two groups used different routes, so subtracting the medians would not isolate setup time.

The fixed-time shape calculation by itself took only about 0.04 ms for 16 legs in the native version. Faster linear algebra is useful because the planner revisits it repeatedly, but speeding up the Jacobian and the constrained optimizer matters too.

## 8. What the result guarantees

Every candidate returned for a multi-leg route gets a final check on 400 samples per leg. Stretching the whole clock by `k` divides speed by `k` and acceleration by `k²`. A single factor covers the worst sampled violation, with no extra optimization. The single-leg shortcut uses the dense grid directly. Runtime sampling locates one leg and evaluates position, velocity, acceleration and yaw together.

The fixed-time shape has a unique mathematical minimum. The nonlinear time problem can have several local minima. Dense sampling can miss extrema between grid points. The yaw duration floor controls the average yaw change per second, while instantaneous cubic yaw rate can be larger. Very unequal durations can also amplify floating-point error through the powers of time. These limits apply when interpreting the benchmark and before testing on hardware.
