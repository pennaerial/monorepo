# How the banded minimum-snap solver works

## The short version for PR #747

Here M counts the legs, T gives their durations in seconds, and a superscript in parentheses gives a derivative order. For example, p⁽⁴⁾ means the fourth derivative of position. The superscript ᵀ means matrix transpose.

The trajectory passes through the same waypoint positions, with velocity, acceleration and jerk fixed to zero at both ends. Between waypoints we minimize the integral of squared snap. At an interior waypoint the shared velocity, acceleration and jerk are free to vary. At the minimum their three cost derivatives vanish. This makes derivatives 6, 5 and 4 match across the join, respectively. Together with the interpolation, rest and smoothness conditions, that gives eight equations per leg on average. Each equation touches one leg or two neighbors.

Ordering these equations by leg gives a fixed-width band of nonzeros. We solve this system directly for the polynomial coefficients. For a fixed derivative order and number of axes, this takes linear time and storage in the number of legs. We reuse the same factorization when differentiating with respect to leg times. Forming **all** duration derivatives costs quadratic time and space. The outer time optimizer is a separate nonlinear problem.

## Two decisions inside a plan

Imagine flying through A, B and C. A and C are stops. At B you must pass through a particular location, but you can carry velocity through it. Giving each leg its own stop at B would force a particular motion that might cost more.

1. **Shape.** Suppose A to B takes two seconds and B to C takes three. Choose a smooth curve for those times. This is what `solve_min_derivative` does.
2. **Timing.** If the mission enables `time_optimal`, try other durations to reduce the sum of the times while respecting the sampled limits. Every trial needs a shape. This is what `optimize_times` does.

Each spatial coordinate can be solved separately because the squared vector norm adds the costs for x, y and z. They share the same linear system. Speed and acceleration limits use vector norms, so the timing problem sees all three axes together.

## What the shape objective measures

For one coordinate, write position as `p(t)`. The first four time derivatives are velocity, acceleration, jerk and snap. Snap measures how quickly jerk changes. Squaring it penalizes large changes and prevents positive and negative values from canceling. The cost is

```text
J = sum over legs of ∫ [p⁽⁴⁾(t)]² dt
```

This is a smoothness criterion. It does not directly measure battery use or flight time.

On leg `k` we use a local clock `s = (t − tₖ)/Tₖ` ranging from 0 to 1. We store eight coefficients in increasing powers, `pₖ(s) = cₖ₀ + cₖ₁s + … + cₖ₇s⁷`. Every physical time derivative brings a factor `1/Tₖ` by the chain rule. At B, comparing the first derivatives with respect to `s` alone would be wrong. The left derivative must be divided by two and the right by three.

For a single leg from 0 to 1 the answer is `35s⁴ − 84s⁵ + 70s⁶ − 20s⁷`. It hits both endpoints, has three zero derivatives at each end and reaches 0.5 at the midpoint. Give the same motion twice as much time and its speed halves, its acceleration falls to a quarter and its snap falls to a sixteenth.

## Why seventh degree and six matching derivatives?

Take any small, allowed change `h(t)` to the curve. At a minimum, the slope of `J(p + εh)` at `ε = 0` must vanish. This is the multivariable zero-gradient test applied to a change in the whole path. Differentiating the square and dropping a factor of two gives `∫ p⁽⁴⁾ h⁽⁴⁾ dt` on each leg. Integrating by parts four times moves the derivatives off `h`.

```text
∫ p⁽⁴⁾ h⁽⁴⁾ dt = [p⁽⁴⁾ h⁽³⁾ − p⁽⁵⁾ h″ + p⁽⁶⁾ h′ − p⁽⁷⁾ h] at end
              − [p⁽⁴⁾ h⁽³⁾ − p⁽⁵⁾ h″ + p⁽⁶⁾ h′ − p⁽⁷⁾ h] at start
              + ∫ p⁽⁸⁾ h dt
```

Inside a leg we may change the curve while leaving both ends untouched. For the expression to vanish for every such change, the eighth derivative must be zero. That gives degree at most seven. At the first and last endpoints all four boundary variations vanish. At B, the two legs contribute boundary terms with opposite signs.

| What can change at B? | What the boundary terms require |
| --- | --- |
| Jerk, shared by both sides | Fourth derivative (snap) matches |
| Acceleration, shared by both sides | Fifth derivative matches |
| Velocity, shared by both sides | Sixth derivative matches |
| Position is fixed, so `h(B)=0` | No requirement that the seventh derivative match |

Velocity, acceleration and jerk already match because the allowed paths share those values at each join. The three additional matches come from minimizing the cost. The old dense formulation also explicitly imposed snap continuity, which the optimum already satisfies.

This stationary point is a minimum. Expanding the square around it leaves only the nonnegative extra cost `∫ (h⁽⁴⁾)² dt` after the linear term cancels. Equality would require a cubic change on every leg. Matching derivatives through jerk joins these cubics into one, and the four zero initial conditions make it identically zero. This also establishes uniqueness for positive durations.

## How the matrix gets smaller

The dense approach represents the cost by `cᵀ H c` and the constraints by `A c = b`. It introduces a multiplier for each constraint, then solves for the coefficients and multipliers together. The banded method uses the matching conditions just derived to eliminate the multipliers.

| Equations for `M` legs | Count |
| --- | ---: |
| Start and end positions of each leg | `2M` |
| Velocity, acceleration and jerk at the two outer ends | `6` |
| Derivatives 1 through 6 at each join | `6(M − 1)` |
| Total | `8M` |

For A–B–C there are 16 unknowns and 16 equations. The row for continuity of velocity is `(c₀₁ + 2c₀₂ + … + 7c₀₇)/2 − c₁₁/3 = 0`. It only uses those two legs even if another hundred follow C.

In `min_snap.py`, `_derivative_system` caches the locations, signs and constant factors of rows like this by leg count and derivative order. `_solve_min_derivative` fills in the duration factors. LAPACK's `dgbtrf` records elimination steps in banded storage. `dgbtrs` applies them to the x, y and z columns. Fixed bandwidth bounds the work per row as the path grows. A general dense factorization would take cubic time.

Yaw uses the same argument with order two. Its cost is squared angular acceleration, each leg is cubic, the end yaw rates are zero and the first two derivatives match at interior knots. Unwrapping takes the short angular difference across the `±π` boundary.

## Where the time gradient comes from

Call the new square matrix `L(T)`. Its right side contains fixed waypoint values and zeros. Differentiate `L(T) c(T) = b` with the product rule.

```text
L (∂c/∂Tⱼ) = −(∂L/∂Tⱼ) c
```

The left side uses the same matrix we just factored. On the right, only entries belonging to leg `j` change. An entry proportional to `1/Tⱼᵐ` contributes its value times `−m/Tⱼ` before the outer minus sign. The solution can affect distant legs because they are connected by the join equations.

At each sample, let `X = Bₘ cₖ / Tₖᵐ` be the velocity or acceleration vector and `ℓ` its limit. The ratio `g = Xᵀ X / ℓ²` must be at most one. Its slope is `2 Xᵀ (∂X/∂Tⱼ) / ℓ²`. Two effects enter `∂X`.

* The coefficients move, contributing `Bₘ (∂cₖ/∂Tⱼ) / Tₖᵐ`.
* When `j=k`, the clock changes too, contributing `−mX/Tₖ`.

`_limit_ratios` returns these ratios and their Jacobian, a table with one row per check and one column per duration. SLSQP uses this table to approximate nearby constraints by planes, proposes a step that reduces total time, and checks the nonlinear problem again. The objective gradient is simply a vector of ones.

## What changed after review

The 12-point optimization grid and 400-point verification grid use cached derivative tables. Matrix products apply the tables to batches of coefficients and derivatives. The allocator no longer changes process-wide BLAS thread limits on every call. It also avoids a duplicate final solve.

The last optimization step checks the candidate on 400 points per leg. If the largest speed ratio is 1.10 and the largest acceleration ratio is 1.44, stretching all durations by `max(1, 1.10, √1.44) = 1.20` suffices at those points. Under uniform scaling by `k`, all feasible curves map to the stretched clock and all snap costs scale by the same `1/k⁷`. The normalized optimum therefore stays the same. Divide the measured speed by `k` and acceleration by `k²` to report the final peaks.

SLSQP can settle on a local solution. On failure the allocator uses the initial estimate and still runs the final stretch. A finite grid can miss an extremum between samples. The yaw rule imposes a duration floor from average rotation and does not certify peak yaw rate.

The regression tests in `test/test_min_snap.py` evaluate both sides of joins independently, compare each Jacobian column against centered time perturbations, and recompute the stretched peaks.
