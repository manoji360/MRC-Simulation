// Named arm poses (manifest.physics.arm_poses, from the rover's MoveIt SRDF): the arm reaches the retract
// ("stow") pose within the real joint limits, ends up where URDF forward kinematics puts it, and can be
// spawned in it. Results: FeasibilityResults/<variant>/arm_poses.json
// Run alone: Unity -batchmode -projectPath unity/MRC-Rover -runTests -testPlatform PlayMode -testFilter ArmPoseTests
using System.Linq;
using MRC.Feasibility;
using Newtonsoft.Json.Linq;
using NUnit.Framework;
using UnityEngine;

namespace MRC.Feasibility.Tests
{
    /// <summary>Moving to, and spawning in, the named arm poses (stow = retract).</summary>
    public class ArmPoseTests
    {
        /// <summary>Physics step: 0.01 s (100 Hz) unless -dt is given.</summary>
        static readonly float Dt = PhysicsTuning.Timestep;
        /// <summary>The pose under test: the retract pose the rover drives in.</summary>
        const string Stow = "stow";
        /// <summary>A joint may end this far from its pose angle (degrees), like ArmReachesTargets.</summary>
        const float AngleTolerance = 2f;
        /// <summary>A posed link may end this far from its forward-kinematics position (m). Looser than the 1 mm of
        /// CoordinatesMatchManifest: the arm hangs on stiff but not rigid position drives.</summary>
        const float PositionTolerance = 0.02f;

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
            results = new JObject { ["variant"] = variant, ["dt"] = Dt };
        }

        /// <summary>Writes the collected results to the variant's results folder.</summary>
        [OneTimeTearDown]
        public void SaveResults()
        {
            if (results != null) FeasibilityPaths.WriteResult(variant, "arm_poses.json", results);
        }

        /// <summary>Before each test: manual stepping, a fresh rover on fresh ground, drives configured; skip if the manifest has no stow pose.</summary>
        [SetUp]
        public void Spawn()
        {
            previousMode = Physics.simulationMode;
            Physics.simulationMode = SimulationMode.Script;
            rig = new RoverRig(manifest);
            rig.Spawn(prefab);
            PhysicsTuning.ApplySolverIterations(rig);
            rig.CreateGround();
            rig.ConfigureDrives();
            if (!rig.ArmPoses.ContainsKey(Stow))
                Assert.Ignore("Manifest has no 'stow' arm pose; re-run prepare with urdf-pipeline/config/osu_rover.json.");
        }

        /// <summary>Destroys the rover and restores the physics mode.</summary>
        [TearDown]
        public void Cleanup()
        {
            rig?.Destroy();
            rig = null;
            Physics.simulationMode = previousMode;
        }

        /// <summary>Rounds to `digits` decimals for the results file.</summary>
        static float R(float v, int digits = 3) => (float)System.Math.Round(v, digits);
        /// <summary>Reads a [x, y, z] JSON array as a Vector3.</summary>
        static Vector3 V3(JToken t) => new Vector3((float)t[0], (float)t[1], (float)t[2]);

        /// <summary>Longest trapezoidal-profile move time (s) from the current targets to the pose.</summary>
        float ProfileSeconds(string pose)
        {
            float longest = 0f;
            foreach (var kv in rig.ArmPoses[pose].Where(kv => rig.ArmControl.Manages(kv.Key)))
            {
                float d = Mathf.Abs(kv.Value - rig.ArmTarget(kv.Key));
                float v = rig.ArmControl.MaxVelocity(kv.Key), a = rig.ArmControl.MaxAcceleration(kv.Key);
                float t = float.IsInfinity(a) ? d / v : (d >= v * v / a ? d / v + v / a : 2f * Mathf.Sqrt(d / a));
                longest = Mathf.Max(longest, t);
            }
            return longest;
        }

        /// <summary>Worst |joint angle - pose angle| over the pose's joints (degrees), with the joint name.</summary>
        (float error, string joint) WorstAngleError(string pose)
        {
            float worst = 0f; string name = null;
            foreach (var kv in rig.ArmPoses[pose])
            {
                float e = Mathf.Abs(Mathf.DeltaAngle(rig.JointDegrees(kv.Key), kv.Value));
                if (e > worst) { worst = e; name = kv.Key; }
            }
            return (worst, name);
        }

        /// <summary>Worst distance (m) between a posed link and its forward-kinematics position (relative to the root).</summary>
        (float error, string link, int compared) WorstLinkError(string pose)
        {
            Transform root = rig.Links[rig.RootLinkName].transform;
            float worst = 0f; string name = null; int n = 0;
            var linkPoses = manifest["physics"]["arm_poses"][pose]["link_poses"] as JObject;
            foreach (var link in linkPoses?.Properties() ?? Enumerable.Empty<JProperty>())
            {
                if (!rig.Links.TryGetValue(link.Name, out var body)) continue;
                Vector3 actual = Quaternion.Inverse(root.rotation) * (body.transform.position - root.position);
                float e = (actual - V3(link.Value["unity"]["position"])).magnitude;
                n++;
                if (e > worst) { worst = e; name = link.Name; }
            }
            return (worst, name, n);
        }

        /// <summary>
        /// From the settled zero (home) pose, "stow" retracts the arm within the real joint limits: every joint ends
        /// at its SRDF angle, every arm link where URDF forward kinematics puts it (proves the angle signs), the
        /// move takes the profile time, and the rover stays upright.
        /// </summary>
        [Test, Order(1)]
        public void StowIsReachedFromHome()
        {
            rig.PlaceAboveGround(0.2f);
            rig.Simulate(Mathf.RoundToInt(5f / Dt), Dt);
            float expected = ProfileSeconds(Stow);
            Assert.IsTrue(rig.SetArmPose(Stow));
            Assert.AreEqual(Stow, rig.CurrentArmPose(), "The arm's targets should be the stow pose right after the command.");

            float arrived = float.NaN, maxTilt = 0f;
            int steps = Mathf.RoundToInt((expected + 2f) / Dt);
            for (int i = 0; i < steps; i++)
            {
                rig.Simulate(1, Dt);
                maxTilt = Mathf.Max(maxTilt, rig.TiltDegrees());
                if (float.IsNaN(arrived) && rig.ArmPoseReached(Stow)) arrived = (i + 1) * Dt;
            }
            var (angle, angleJoint) = WorstAngleError(Stow);
            var (pos, posLink, compared) = WorstLinkError(Stow);
            results["stow_from_home"] = new JObject
            {
                ["expected_profile_s"] = R(expected), ["profile_finished_s"] = float.IsNaN(arrived) ? null : (JToken)R(arrived),
                ["worst_angle_error_deg"] = R(angle), ["worst_angle_joint"] = angleJoint,
                ["worst_link_error_mm"] = R(pos * 1000f, 1), ["worst_link"] = posLink, ["links_compared"] = compared,
                ["max_tilt_deg"] = R(maxTilt, 2), ["nan"] = rig.AnyNaN(),
                // -1 = imported normally (anchor axis = -converted URDF axis): Unity angle = URDF angle.
                ["anchor_axis_dot_urdf_axis"] = new JObject(rig.ArmPoseAxisDots.Select(kv => new JProperty(kv.Key, R(kv.Value)))),
                ["unity_target_deg"] = new JObject(rig.ArmPoses[Stow].Select(kv => new JProperty(kv.Key, R(kv.Value, 2)))),
            };
            Assert.IsFalse(rig.AnyNaN(), "The simulation produced NaN while stowing.");
            Assert.IsFalse(float.IsNaN(arrived), $"The stow move did not finish within {expected + 2f:F1} s.");
            Assert.AreEqual(expected, arrived, 0.05f * expected + 2f * Dt, "The stow move should take the real joint-limit profile time.");
            Assert.Less(angle, AngleTolerance, $"'{angleJoint}' ended {angle:F2} deg from its stow angle.");
            Assert.Greater(compared, 0, "No posed links to compare with forward kinematics.");
            Assert.Less(pos, PositionTolerance, $"'{posLink}' is {pos * 1000f:F0} mm from where forward kinematics puts it (wrong joint sign?).");
            Assert.Less(maxTilt, 10f, "The rover tilted while stowing the arm.");
        }

        /// <summary>
        /// OSU's set_joint_angles (six URDF angles in radians, the retract values from iris_controller): the arm ends at those
        /// angles (read back through ArmAnglesRad, as /joint_states reports them) and its targets equal the "stow" pose. Wrong
        /// lengths and non-finite values are refused without moving anything.
        /// </summary>
        [Test, Order(4)]
        public void JointAnglesCommandReachesTheAngles()
        {
            float[] stowRad = { 0.17453f, 1.22173f, -2.61799f, 0f, -0.17453f, 0f };
            rig.PlaceAboveGround(0.2f);
            rig.Simulate(Mathf.RoundToInt(5f / Dt), Dt);

            float expected = ProfileSeconds(Stow);   // from the current targets, so before commanding
            var before = rig.ArmAnglesRad();
            Assert.IsFalse(rig.SetArmAnglesRad(new float[5]), "Five angles must be refused.");
            Assert.IsFalse(rig.SetArmAnglesRad(new float[] { 0f, 0f, float.NaN, 0f, 0f, 0f }), "NaN must be refused.");
            Assert.IsFalse(rig.SetArmAnglesRad(null), "Null must be refused.");
            Assert.IsTrue(rig.SetArmAnglesRad(stowRad));
            Assert.AreEqual(Stow, rig.CurrentArmPose(), "Commanding the stow angles should put the targets on the stow pose.");

            rig.Simulate(Mathf.RoundToInt((expected + 2f) / Dt), Dt);
            var after = rig.ArmAnglesRad();
            float worst = 0f;
            for (int i = 0; i < stowRad.Length; i++) worst = Mathf.Max(worst, Mathf.Abs(after[i] - stowRad[i]) * Mathf.Rad2Deg);
            results["joint_angles_command"] = new JObject
            {
                ["worst_angle_error_deg"] = R(worst), ["reported_rad"] = new JArray(after.Select(a => (object)R(a, 4))),
                ["before_rad"] = new JArray(before.Select(a => (object)R(a, 4))),
            };
            Assert.IsFalse(rig.AnyNaN(), "The simulation produced NaN.");
            Assert.Less(worst, AngleTolerance, $"The arm ended {worst:F2} deg from the commanded joint angles.");
        }

        /// <summary>
        /// Spawning in "stow" (SnapArmPose, as the test environment does): the arm starts there at rest, stays there
        /// while the rover settles, nothing touches the ground but the wheels, and "home" then raises it again.
        /// </summary>
        [Test, Order(2)]
        public void SpawnsStowedAndReturnsHome()
        {
            Assert.IsTrue(rig.SnapArmPose(Stow));
            rig.PlaceAboveGround(0.2f);
            rig.Simulate(Mathf.RoundToInt(5f / Dt), Dt);
            var (angle, angleJoint) = WorstAngleError(Stow);
            var (pos, posLink, _) = WorstLinkError(Stow);
            // Lowest arm collider above the ground: a stowed arm must not rest on (or in) the ground.
            float armLowest = rig.JointsWithRole("arm").Select(rig.JointBody).Where(b => b != null)
                .SelectMany(b => b.GetComponentsInChildren<Collider>()).Where(c => c.enabled)
                .Select(c => c.bounds.min.y).DefaultIfEmpty(float.PositiveInfinity).Min();
            float tilt = rig.TiltDegrees();

            if (!rig.ArmPoses.ContainsKey("home")) Assert.Fail("Manifest has stow but no home pose.");
            float homeSeconds = ProfileSeconds("home");   // before the command: it measures from the current targets
            Assert.IsTrue(rig.SetArmPose("home"));
            rig.Simulate(Mathf.RoundToInt((homeSeconds + 2f) / Dt), Dt);
            var (homeAngle, homeJoint) = WorstAngleError("home");
            results["spawn_stowed"] = new JObject
            {
                ["settled_angle_error_deg"] = R(angle), ["worst_angle_joint"] = angleJoint,
                ["settled_link_error_mm"] = R(pos * 1000f, 1), ["worst_link"] = posLink,
                ["arm_lowest_point_m"] = R(armLowest), ["tilt_deg"] = R(tilt, 2),
                ["home_angle_error_deg"] = R(homeAngle), ["nan"] = rig.AnyNaN(),
            };
            Assert.IsFalse(rig.AnyNaN(), "The simulation produced NaN.");
            Assert.Less(angle, 1f, $"'{angleJoint}' drifted {angle:F2} deg from stow after spawning there.");
            Assert.Less(pos, PositionTolerance, $"'{posLink}' is {pos * 1000f:F0} mm from its stowed position.");
            Assert.Greater(armLowest, 0.05f, "The stowed arm reaches the ground.");
            Assert.Less(tilt, 5f, "The rover is not level after spawning with the arm stowed.");
            Assert.Less(homeAngle, AngleTolerance, $"'{homeJoint}' ended {homeAngle:F2} deg from home after leaving stow.");
        }

        /// <summary>Unknown pose names are rejected and leave the arm's targets alone; names are case-insensitive.</summary>
        [Test, Order(3)]
        public void UnknownPoseIsRejected()
        {
            var joint = rig.ArmPoses[Stow].Keys.First();
            float before = rig.ArmTarget(joint);
            Assert.IsFalse(rig.SetArmPose("tucked"));
            Assert.IsFalse(rig.SetArmPose(null));
            Assert.IsFalse(rig.SnapArmPose(""));
            Assert.AreEqual(before, rig.ArmTarget(joint));
            Assert.IsTrue(rig.SetArmPose("STOW"));
            Assert.AreEqual(Stow, rig.CurrentArmPose());
        }
    }
}
