# MATLAB Copilot session, 2026-12-02 (MATLAB Online, Copilot Chat, context: src/plan_min_energy.m)

Verbatim prompt and answer. What we did with it is at the end.

## Prompt
In plan_min_energy.m, explain in 5 bullet points what the nonlinear constraint function enforces, then write one matlab.unittest test method that plans hop50 and verifies cos(roll).*cos(pitch) >= cos(35 deg) - 1e-6 at every node.

## Copilot answer (verbatim)
The nonlinear constraints enforce the trajectory dynamics and the attitude limit; the rest of the limits are handled by bounds in `plan_min_energy.m`.

### Nonlinear Constraints

- Trapezoidal collocation defects for all 13 states between consecutive nodes: `X(k+1) - X(k) - h/2*(F_k + F_kp1) = 0`.
- SoC dynamics defects are included in the same equality constraints and scaled by 100 for numerical conditioning.
- A nodewise tilt constraint is enforced via `cos(tilt_max) - cos(roll).*cos(pitch) <= 0`, which keeps total tilt within the limit.
- If `opts.soh_cap_C` is set, a nodewise battery current cap is enforced: `I/Imax - 1 <= 0`.
- The function returns inequalities `c <= 0` and equalities `ceq = 0`; endpoint states, SoC floor, rotor-speed bounds, and time bounds come from variable bounds, not `constraints_fn`.

### Test Method

Use this `matlab.unittest` method in your test class; replace the mission-construction line with however your project defines `hop50`:

```matlab
methods (Test)
    function testHop50TiltConstraint(testCase)
        mission = hop50;  % replace with your hop50 mission/constructor if needed
        p = quad_params();
        opts = struct('objective', 'energy', 'display', 'off', 'tilt_max', deg2rad(35));

        sol = plan_min_energy(mission, p, opts);

        roll = sol.X(7, :);
        pitch = sol.X(8, :);
        testCase.verifyGreaterThanOrEqual( ...
            cos(roll) .* cos(pitch), ...
            cos(deg2rad(35)) - 1e-6);
    end
end
```

## What we did with it
- Checked the explanation against the code: all 5 bullets match `constraints_fn` in `src/plan_min_energy.m`.
- The test did not run as written (`mission = hop50;` is not defined in this repo). We replaced that line with the
  hop50 mission struct used in `run_all.m` and added it to `tests/test_energy_model.m` as `hop50RespectsTotalTilt`,
  then ran the full suite (result in the README test count).
