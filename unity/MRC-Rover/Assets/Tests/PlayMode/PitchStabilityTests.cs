// Pitch-over sweep: how hard can the simulated rover brake / accelerate before it tips forwards or backwards,
// and does it tip with the real drive limits at higher speeds? Compare with the rigid-body estimate from the
// URDF mass distribution (COM 0.50 m high, ~0.38-0.42 m from the front/rear axles -> ~7.4-8.3 m/s^2).
// Explicit (not part of the normal suite). Run headless with:
//   Unity -batchmode -projectPath unity/MRC-Rover -runTests -testPlatform PlayMode -testFilter PitchStabilityTests
// Results: FeasibilityResults/<variant>/pitch.json
using System.Collections.Generic;
using System.Linq;
using MRC.Feasibility;
using Newtonsoft.Json.Linq;
using NUnit.Framework;
using UnityEngine;

namespace MRC.Feasibility.Tests
{
    /// <summary>Braking / acceleration / speed sweeps measuring pitch, bogie travel and tip-over (results in pitch.json).</summary>
    [Explicit("Sweep for investigating tip-over; run with -testFilter PitchStabilityTests")]
    public class PitchStabilityTests
    {
        /// <summary>Physics time step (s).</summary>
        static readonly float Dt = PhysicsTuning.Timestep;
        /// <summary>Tilt (deg) above which the rover counts as tipped over.</summary>
        const float TippedDegrees = 60f;

        /// <summary>Robot variant under test (set by the run script).</summary>
        static string variant;
        /// <summary>Pipeline manifest of the variant.</summary>
        static JObject manifest;
        /// <summary>Imported robot prefab.</summary>
        static GameObject prefab;
        /// <summary>Measurements collected for results JSON.</summary>
        static JObject results;
        /// <summary>Rover currently under test.</summary>
        RoverRig rig;
        /// <summary>Physics simulation mode to restore after the tests.</summary>
        SimulationMode previousMode;

        /// <summary>Loads the manifest and prefab once before the tests.</summary>
        [OneTimeSetUp]
        public void LoadRobot()
        {
            (variant, manifest, prefab) = TestRobot.Load();
            results = new JObject { ["variant"] = variant, ["dt"] = Dt, ["physics_settings"] = PhysicsTuning.Describe() };
        }

        /// <summary>Writes the collected results to the variant's results folder.</summary>
        [OneTimeTearDown]
        public void SaveResults()
        {
            if (results != null) FeasibilityPaths.WriteResult(variant, "pitch.json", results);
        }

        /// <summary>Spawns a fresh rover on flat ground before each test.</summary>
        [SetUp]
        public void Spawn()
        {
            previousMode = Physics.simulationMode;
            Physics.simulationMode = SimulationMode.Script;
        }

        /// <summary>Destroys the rover and restores the physics mode.</summary>
        [TearDown]
        public void Cleanup()
        {
            rig?.Destroy();
            rig = null;
            Physics.simulationMode = previousMode;
        }

        /// <summary>Fresh rover on fresh ground, settled for 5 s.</summary>
        void FreshRover()
        {
            rig?.Destroy();
            rig = new RoverRig(manifest);
            rig.Spawn(prefab);
            PhysicsTuning.ApplySolverIterations(rig);
            rig.CreateGround();
            rig.ConfigureDrives();
            rig.PlaceAboveGround(0.2f);
            rig.Simulate(Mathf.RoundToInt(5f / Dt), Dt);
        }

        /// <summary>Rounds to `digits` decimals for the results file.</summary>
        static float R(float v, int digits = 3) => (float)System.Math.Round(v, digits);

        /// <summary>Rover heading projected on the horizontal plane.</summary>
        Vector3 Forward() => Vector3.ProjectOnPlane(rig.Root.transform.forward, Vector3.up).normalized;
        /// <summary>Forward speed of the rover body (m/s).</summary>
        float Speed() => Vector3.Dot(rig.Root.linearVelocity, Forward());
        /// <summary>Body pitch angle (degrees, nose-up positive).</summary>
        float Pitch() => Mathf.DeltaAngle(0f, rig.Root.transform.eulerAngles.x);
        /// <summary>Names of the suspension (bogie) joints that have a body.</summary>
        IEnumerable<string> Bogies() => rig.JointsWithRole("suspension").Where(j => rig.JointBody(j) != null);

        /// <summary>Measurements over one phase of a run.</summary>
        class Track
        {
            /// <summary>Largest pitch change from the start (degrees).</summary>
            public float PeakPitch;
            /// <summary>Largest tilt from upright (degrees).</summary>
            public float PeakTilt;
            /// <summary>Largest deceleration of the body (m/s²).</summary>
            public float PeakDecel;
            /// <summary>Largest acceleration of the body (m/s²).</summary>
            public float PeakAccel;
            /// <summary>Lowest forward speed seen (m/s).</summary>
            public float MinSpeed = float.MaxValue;
            /// <summary>Highest forward speed seen (m/s).</summary>
            public float MaxSpeed = float.MinValue;
            /// <summary>Min and max angle seen per bogie joint (degrees).</summary>
            public readonly Dictionary<string, (float min, float max)> Bogie = new Dictionary<string, (float, float)>();
            /// <summary>True if the rover tipped over.</summary>
            public bool Tipped;
            /// <summary>True if any value became NaN.</summary>
            public bool NaN;
        }

        /// <summary>Step `seconds`, tracking pitch change from `pitch0`, tilt, body accel and bogie angles; stop early when tipped.</summary>
        Track Run(float seconds, float pitch0, Track t = null)
        {
            t ??= new Track();
            float last = Speed();
            for (int i = 0; i < Mathf.RoundToInt(seconds / Dt); i++)
            {
                rig.Simulate(1, Dt);
                if (rig.AnyNaN()) { t.NaN = true; return t; }
                float v = Speed(), a = (v - last) / Dt;
                last = v;
                t.PeakPitch = Mathf.Max(t.PeakPitch, Mathf.Abs(Mathf.DeltaAngle(pitch0, Pitch())));
                t.PeakTilt = Mathf.Max(t.PeakTilt, rig.TiltDegrees());
                t.PeakAccel = Mathf.Max(t.PeakAccel, a);
                t.PeakDecel = Mathf.Max(t.PeakDecel, -a);
                t.MinSpeed = Mathf.Min(t.MinSpeed, v);
                t.MaxSpeed = Mathf.Max(t.MaxSpeed, v);
                foreach (var b in Bogies())
                {
                    float d = rig.JointDegrees(b);
                    t.Bogie[b] = t.Bogie.TryGetValue(b, out var mm) ? (Mathf.Min(mm.min, d), Mathf.Max(mm.max, d)) : (d, d);
                }
                if (rig.TiltDegrees() > TippedDegrees) { t.Tipped = true; return t; }
            }
            return t;
        }

        /// <summary>Converts a track into the JSON written to the results.</summary>
        JObject Describe(Track t) => new JObject
        {
            ["tipped"] = t.Tipped, ["nan"] = t.NaN,
            ["peak_pitch_change_deg"] = R(t.PeakPitch, 2), ["peak_tilt_deg"] = R(t.PeakTilt, 2),
            ["peak_body_decel_mps2"] = R(t.PeakDecel), ["peak_body_accel_mps2"] = R(t.PeakAccel),
            ["speed_range_mps"] = new JArray(R(t.MinSpeed == float.MaxValue ? 0 : t.MinSpeed), R(t.MaxSpeed == float.MinValue ? 0 : t.MaxSpeed)),
            ["bogie_range_deg"] = new JObject(t.Bogie.Select(kv => new JProperty(kv.Key, new JArray(R(kv.Value.min, 1), R(kv.Value.max, 1))))),
        };

        /// <summary>Accelerate to `speed` with the real limits and cruise 1.5 s. Returns false if it tipped or failed on the way.</summary>
        bool CruiseAt(float speed, JObject into)
        {
            var dc = rig.DriveControl;
            dc.Command(speed, 0f);
            var up = Run(speed / 2f + 3f, Pitch());
            into["reach"] = Describe(up);
            return !up.Tipped && !up.NaN;
        }

        /// <summary>A. From 3 m/s, brake at increasing rates (drive-controller decel; motor ramp opened up).</summary>
        [Test, Order(1)]
        public void BrakingRateSweep()
        {
            var sweep = new JObject();
            float? threshold = null;
            foreach (float decel in new[] { 2f, 3f, 4f, 5f, 6f, 8f, 12f })
            {
                FreshRover();
                var run = new JObject();
                var dc = rig.DriveControl;
                if (CruiseAt(3f, run))
                {
                    dc.LinearDecel = decel;
                    dc.WheelAccelRevS2 = 1000f;   // let the controller decel be the only limit
                    float pitch0 = Pitch();
                    dc.Command(0f, 0f);
                    var stop = Run(4f, pitch0);
                    run["stop"] = Describe(stop);
                    if (stop.Tipped && threshold == null) threshold = decel;
                }
                sweep[$"decel_{decel:0}_mps2"] = run;
            }
            results["braking_from_3mps"] = sweep;
            results["braking_tip_threshold_mps2"] = threshold.HasValue ? (JToken)threshold.Value : "none up to 12";
        }

        /// <summary>B. From rest, accelerate to 3 m/s at increasing rates.</summary>
        [Test, Order(2)]
        public void AccelerationRateSweep()
        {
            var sweep = new JObject();
            float? threshold = null;
            foreach (float accel in new[] { 2f, 3f, 4f, 5f, 6f, 8f, 12f })
            {
                FreshRover();
                var dc = rig.DriveControl;
                dc.LinearAccel = accel;
                dc.WheelAccelRevS2 = 1000f;
                float pitch0 = Pitch();
                dc.Command(3f, 0f);
                var up = Run(4f, pitch0);
                sweep[$"accel_{accel:0}_mps2"] = Describe(up);
                if (up.Tipped && threshold == null) threshold = accel;
            }
            results["accelerating_to_3mps"] = sweep;
            results["acceleration_tip_threshold_mps2"] = threshold.HasValue ? (JToken)threshold.Value : "none up to 12";
        }

        /// <summary>C. Real drive limits: reach each speed, then (1) stop, (2) stop and turn in place (waypoint corner), (3) halve speed while turning.</summary>
        [Test, Order(3)]
        public void RealLimitsSpeedSweep()
        {
            var sweep = new JObject();
            var tipped = new List<string>();
            foreach (float speed in new[] { 1.0f, 1.5f, 1.9f, 2.2f, 2.5f, 3.0f, 3.7f })
            {
                foreach (var (name, linear, angular) in new[] { ("stop", 0f, 0f), ("corner_turn_in_place", 0f, 1f), ("turn_at_half_speed", 0.5f, 1f) })
                {
                    FreshRover();
                    var run = new JObject();
                    if (CruiseAt(speed, run))
                    {
                        float pitch0 = Pitch();
                        rig.DriveControl.Command(linear * speed, angular);
                        var phase = Run(5f, pitch0);
                        run[name] = Describe(phase);
                        if (phase.Tipped) tipped.Add($"{speed:0.0} m/s {name}");
                    }
                    else tipped.Add($"{speed:0.0} m/s while accelerating");
                    sweep[$"{speed:0.0}_mps_{name}"] = run;
                }
            }
            results["real_limits"] = sweep;
            results["real_limits_tipped"] = new JArray(tipped);
        }
    }
}
