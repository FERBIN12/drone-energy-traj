classdef test_energy_model < matlab.unittest.TestCase
    %TEST_ENERGY_MODEL Unit tests for the power, battery, dynamics and planner.
    %   Run from the repo root:  results = runtests('tests');

    properties
        p
    end

    methods (TestClassSetup)
        function addSource(testCase)
            src = fullfile(fileparts(mfilename('fullpath')), '..', 'src');
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(src));
            testCase.p = quad_params();
        end
    end

    methods (Test)
        function hoverPowerPositiveAndPlausible(testCase)
            p = testCase.p;
            P = rotor_power(p.w_hover*ones(4, 1), p);
            testCase.verifyGreaterThan(P, 0);
            % Wide plausibility band for a 1.5 kg quadrotor: 50 to 200 W/kg
            testCase.verifyGreaterThan(P, 50*p.m);
            testCase.verifyLessThan(P, 200*p.m);
        end

        function rotorPowerRejectsWrongShape(testCase)
            p = testCase.p;
            testCase.verifyError(@() rotor_power(ones(1, 4)*p.w_hover, p), 'rotor_power:shape');
        end

        function hoverEnergyMonotoneInTime(testCase)
            p = testCase.p;
            Ts = [5 10 20];
            E = zeros(size(Ts));
            for k = 1:numel(Ts)
                r = trajectory_energy([0 Ts(k)], p.u_hover*ones(4, 2), p, 1.0);
                E(k) = r.E_Wh;
            end
            testCase.verifyGreaterThan(diff(E), 0);
        end

        function batterySocDecreasesAndVoltageSags(testCase)
            bp = testCase.p.batt;
            [soc1, V, I, ocv] = battery_step(1.0, 200, 1.0, bp);
            testCase.verifyLessThan(soc1, 1.0);
            testCase.verifyGreaterThan(I, 0);
            testCase.verifyLessThan(V, ocv);
            testCase.verifyEqual(V*I, 200, 'RelTol', 1e-9);
        end

        function hoverIsEquilibrium(testCase)
            p = testCase.p;
            x = [0; 0; 10; zeros(9, 1)];
            xd = quad_dynamics(x, p.u_hover*ones(4, 1), p);
            testCase.verifyEqual(xd, zeros(12, 1), 'AbsTol', 1e-6);
        end

        function optimizerEndpointsAndBeatsBaseline(testCase)
            p = testCase.p;
            mission = struct('p0', [0; 0; 10], 'pf', [10; 0; 10], 'soc0', 0.95);
            Tf = 5;
            opts = struct('objective', 'energy', 'N', 12, 'Tf', Tf, 'display', 'off');
            sol = plan_min_energy(mission, p, opts);
            testCase.verifyGreaterThan(sol.exitflag, 0);
            testCase.verifyLessThan(sol.endpoint_err, 1e-6);
            testCase.verifyLessThan(sol.max_defect, 1e-3);
            testCase.verifyEqual(sol.X(1:3, end), mission.pf, 'AbsTol', 1e-6);
            base = plan_baseline(mission, Tf, p);
            % Same evaluator for both; allow 1% to count as "matches"
            testCase.verifyLessThanOrEqual(sol.E_eval_Wh, base.E_Wh*1.01);
        end

        function hop50RespectsTotalTilt(testCase)
            % First draft written by MATLAB Copilot (2026-12-02, see docs/genai/matlab_copilot_1202.md);
            % mission construction adapted to this repo, then run and checked.
            p = testCase.p;
            mission = struct('p0', [0; 0; 10], 'pf', [50; 0; 10], 'soc0', 0.95);
            opts = struct('objective', 'energy', 'display', 'off', 'tilt_max', deg2rad(35));
            sol = plan_min_energy(mission, p, opts);
            roll = sol.X(7, :);
            pitch = sol.X(8, :);
            testCase.verifyGreaterThanOrEqual(cos(roll) .* cos(pitch), cos(deg2rad(35)) - 1e-6);
        end
    end
end
