using System.Linq;
using MRC.Feasibility;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

namespace MRC.Environment
{
    /// <summary>
    /// Connects the simulated rover to ROS 2 through Unity's ROS-TCP-Connector
    /// (ROS side: ros_tcp_endpoint, see ros2/README.md).
    ///   /cmd_vel  geometry_msgs/Twist   in : linear.x (m/s, + forward), angular.z (rad/s, + left)
    ///                                        -> the rover's drive chain (same acceleration limits as the real rover)
    ///   /odom     nav_msgs/Odometry     out: pose in the "odom" frame (ROS axes: x forward, y left, z up; origin =
    ///                                        where the bridge started or the rover was last teleported) and body-frame velocity
    ///   /waypoint_demo/status  std_msgs/String  in : progress text from the demo node (shown on the HUD, read by the test)
    /// UseOsuInterface() switches to the real OSU rover's drive-controller topics instead (ros2/README.md, mrc_osu_autonomy):
    ///   /drive_controller/cmd_vel  geometry_msgs/TwistStamped in (m/s, from joy_to_drive), /drive_controller/odom out.
    /// Missions (MissionPanel, M key):
    ///   /mission/waypoints  geometry_msgs/PoseArray out: a new route for the driver (odom frame; empty = stop)
    ///   /mission/command    std_msgs/String         out: "stop", "pause", "resume", "speed &lt;m/s&gt;"
    ///   /mission/route      geometry_msgs/PoseArray in : the driver's active route (ActiveRoute)
    /// Arm (simulation only; the real rover uses MoveIt named targets):
    ///   /arm/named_pose     std_msgs/String         in : "stow" (retract) or "home" -> RoverRig.SetArmPose
    ///   /arm/joint_target   std_msgs/Float32MultiArray in : 6 joint angles (URDF radians, OSU's set_joint_angles order) -> RoverRig.SetArmAnglesRad
    ///   /joint_states       sensor_msgs/JointState  out: the six arm joints (URDF radians), what OSU's groundstation and MoveIt read
    /// Safety: if /cmd_vel goes quiet for cmdTimeout seconds the rover is commanded to stop (like a real watchdog).
    /// Keyboard driving overrides ROS while a drive key is held.
    /// </summary>
    public class RosRoverBridge : MonoBehaviour
    {
        /// <summary>IP address of ROS (the TCP endpoint); with WSL2 mirrored networking ROS is on localhost.</summary>
        public string rosIp = "127.0.0.1";   // WSL2 mirrored networking: ROS is on localhost
        /// <summary>TCP port of the ROS endpoint (ros_tcp_endpoint's ROS_TCP_PORT).</summary>
        public int rosPort = 10000;
        /// <summary>Topic the rover takes drive commands from (geometry_msgs/Twist).</summary>
        public string cmdVelTopic = "/cmd_vel";
        /// <summary>True: cmdVelTopic carries geometry_msgs/TwistStamped (what OSU's joy_to_drive publishes) instead of Twist.</summary>
        public bool cmdVelStamped = false;
        /// <summary>Topic the rover's odometry is published on (nav_msgs/Odometry).</summary>
        public string odomTopic = "/odom";
        /// <summary>Topic with the demo node's progress text (std_msgs/String).</summary>
        public string statusTopic = "/waypoint_demo/status";
        /// <summary>Topic new routes are sent on (geometry_msgs/PoseArray, odom frame).</summary>
        public string missionWaypointsTopic = "/mission/waypoints";
        /// <summary>Topic mission commands are sent on (std_msgs/String: stop, pause, resume, speed &lt;m/s&gt;).</summary>
        public string missionCommandTopic = "/mission/command";
        /// <summary>Topic the driver reports its active route on (geometry_msgs/PoseArray).</summary>
        public string missionRouteTopic = "/mission/route";
        /// <summary>Topic that moves the arm to a named pose (std_msgs/String: "stow", "home"). Simulation only: the real
        /// rover reaches the same poses through MoveIt's named targets (rover2_arm rover.srdf).</summary>
        public string armPoseTopic = "/arm/named_pose";
        /// <summary>Topic with arm joint angles to move to (std_msgs/Float32MultiArray, 6 radians; osu_command_handler republishes OSU's /set_joint_angles here).</summary>
        public string armJointTargetTopic = "/arm/joint_target";
        /// <summary>Topic the arm's joint angles are published on (sensor_msgs/JointState).</summary>
        public string jointStatesTopic = "/joint_states";
        /// <summary>How often /joint_states is published (Hz).</summary>
        public float jointStatesRateHz = 30f;
        /// <summary>frame_id of the odometry (the odom frame).</summary>
        public string odomFrame = "odom";
        /// <summary>child_frame_id of the odometry: base_frame_id in the rover's rover_drive.yaml.</summary>
        public string baseFrame = "rover_base_origin";   // base_frame_id in the rover's rover_drive.yaml
        /// <summary>How often /odom is published (Hz); the real drive controller publishes at 30 Hz.</summary>
        public float odomRateHz = 30f;                    // the real drive controller publishes at 30 Hz
        /// <summary>Seconds without /cmd_vel before the rover is told to stop (watchdog).</summary>
        public float cmdTimeout = 0.5f;                   // s without /cmd_vel before stopping

        /// <summary>The rover being driven.</summary>
        public RoverRig Rig { get; private set; }
        /// <summary>Keyboard driving in the scene, or null in tests (then this component steps the drive chain itself).</summary>
        public RoverTeleop Teleop { get; private set; }
        /// <summary>The ROS-TCP-Connector connection.</summary>
        public ROSConnection Connection { get; private set; }

        /// <summary>Number of /cmd_vel messages received.</summary>
        public int CmdCount { get; private set; }
        /// <summary>Number of /odom messages published.</summary>
        public int OdomCount { get; private set; }
        /// <summary>Latest text from /waypoint_demo/status.</summary>
        public string Status { get; private set; } = "";
        /// <summary>Latest commanded forward speed from /cmd_vel (m/s).</summary>
        public float CmdLinear { get; private set; }
        /// <summary>Latest commanded turn rate from /cmd_vel (rad/s, + = left).</summary>
        public float CmdAngular { get; private set; }
        /// <summary>The driver's active route from /mission/route (odom x, y in metres; empty = none).</summary>
        public System.Collections.Generic.List<Vector2> ActiveRoute { get; } = new System.Collections.Generic.List<Vector2>();
        /// <summary>Index of the waypoint being driven to, parsed from the status ("running 2/4" -> 1); -1 if none.</summary>
        public int ActiveTarget
        {
            get
            {
                var m = System.Text.RegularExpressions.Regex.Match(Status ?? "", @"^(running|paused) (\d+)/\d+");
                return m.Success ? int.Parse(m.Groups[2].Value) - 1 : -1;
            }
        }
        /// <summary>True while ROS is steering (a /cmd_vel arrived within cmdTimeout).</summary>
        public bool ExternalActive => CmdCount > 0 && Time.time - lastCmdTime < cmdTimeout;
        /// <summary>True while the TCP connection to ROS is up without errors.</summary>
        public bool Connected => Connection != null && Connection.HasConnectionThread && !Connection.HasConnectionError;

        /// <summary>Time.time of the last /cmd_vel (for the watchdog).</summary>
        float lastCmdTime = float.NegativeInfinity;
        /// <summary>Time.time of the last /odom publish (for the publish rate).</summary>
        float lastOdomTime = float.NegativeInfinity;
        /// <summary>Whether ROS was driving on the previous step (to stop the rover once when /cmd_vel goes quiet).</summary>
        bool wasActive;
        /// <summary>World position of the odom origin (where the bridge started or the rover was last teleported).</summary>
        Vector3 originPosition;
        /// <summary>Heading of the odom origin (yaw only, so the odom frame stays level).</summary>
        Quaternion originRotation = Quaternion.identity;

        /// <summary>Attach to a rover. `teleop` is optional: without it this component also steps the drive chain.</summary>
        public void Init(RoverRig rig, RoverTeleop teleop = null)
        {
            Rig = rig;
            Teleop = teleop;
            if (Teleop != null) Teleop.Teleported += ResetOrigin;
            ResetOrigin();
            // Keep simulating while another window (the ROS terminal) has focus; otherwise Play mode stalls,
            // /odom stops and the rover ignores the autonomy's commands.
            Application.runInBackground = true;

            Connection = ROSConnection.GetOrCreateInstance();
            Connection.RosIPAddress = rosIp;   // set before its Start() connects
            Connection.RosPort = rosPort;
            if (cmdVelStamped) Connection.Subscribe<TwistStampedMsg>(cmdVelTopic, msg => OnCmdVel(msg.twist));
            else Connection.Subscribe<TwistMsg>(cmdVelTopic, OnCmdVel);
            Connection.Subscribe<StringMsg>(statusTopic, msg => Status = msg.data);
            Connection.RegisterPublisher<OdometryMsg>(odomTopic);
            Connection.Subscribe<PoseArrayMsg>(missionRouteTopic, OnRoute);
            Connection.RegisterPublisher<PoseArrayMsg>(missionWaypointsTopic);
            Connection.RegisterPublisher<StringMsg>(missionCommandTopic);
            Connection.Subscribe<StringMsg>(armPoseTopic, OnArmPose);
            Connection.Subscribe<Float32MultiArrayMsg>(armJointTargetTopic, OnArmJointTarget);
            Connection.RegisterPublisher<JointStateMsg>(jointStatesTopic);
        }

        /// <summary>Number of /arm/joint_target messages received.</summary>
        public int ArmJointTargetCount { get; private set; }

        /// <summary>/arm/joint_target callback: move the arm to the six joint angles (URDF radians) along the real joint limits.</summary>
        void OnArmJointTarget(Float32MultiArrayMsg msg)
        {
            ArmJointTargetCount++;
            if (Rig.SetArmAnglesRad(msg.data)) ArmPoseStatus = "arm -> joint angles";
            else
            {
                ArmPoseStatus = "bad joint angles";
                Debug.LogWarning($"[ROS] {armJointTargetTopic}: expected {RoverRig.OsuArmJoints.Length} finite angles (rad), got {msg.data?.Length ?? 0}.");
            }
        }

        /// <summary>Number of /arm/named_pose messages received.</summary>
        public int ArmPoseCount { get; private set; }
        /// <summary>Latest /arm/named_pose request and whether it was a known pose (shown on the HUD).</summary>
        public string ArmPoseStatus { get; private set; } = "";

        /// <summary>/arm/named_pose callback: move the arm to the named pose along the real joint limits.</summary>
        void OnArmPose(StringMsg msg)
        {
            ArmPoseCount++;
            string name = (msg.data ?? "").Trim();
            if (Rig.SetArmPose(name)) ArmPoseStatus = $"arm -> {name}";
            else
            {
                ArmPoseStatus = $"unknown arm pose '{name}'";
                Debug.LogWarning($"[ROS] {armPoseTopic}: unknown arm pose '{name}'. Known: {string.Join(", ", Rig.ArmPoses.Keys)}.");
            }
        }

        /// <summary>/mission/route callback: store the driver's active route.</summary>
        void OnRoute(PoseArrayMsg msg)
        {
            ActiveRoute.Clear();
            foreach (var pose in msg.poses) ActiveRoute.Add(new Vector2((float)pose.position.x, (float)pose.position.y));
        }

        /// <summary>Send a new route (odom x, y in metres) to the driver; an empty list stops it.</summary>
        public void SendRoute(System.Collections.Generic.IReadOnlyList<Vector2> odomPoints)
        {
            var poses = new PoseMsg[odomPoints.Count];
            for (int i = 0; i < poses.Length; i++)
                poses[i] = new PoseMsg(new PointMsg(odomPoints[i].x, odomPoints[i].y, 0), new QuaternionMsg(0, 0, 0, 1));
            Connection.Publish(missionWaypointsTopic, new PoseArrayMsg(Header(), poses));
        }

        /// <summary>Send a mission command: "stop", "pause", "resume" or "speed &lt;m/s&gt;".</summary>
        public void SendCommand(string command) => Connection.Publish(missionCommandTopic, new StringMsg(command));

        /// <summary>A world position as odom-frame x, y (metres; x = forward, y = left of the odom origin).</summary>
        public Vector2 WorldToOdom(Vector3 world)
        {
            Vector3 flu = FLU.ConvertFromRUF(Quaternion.Inverse(originRotation) * (world - originPosition));
            return new Vector2(flu.x, flu.y);
        }

        /// <summary>An odom-frame x, y as a world position at the odom origin's height (callers drop it onto the ground).</summary>
        public Vector3 OdomToWorld(Vector2 odom) =>
            originPosition + originRotation * FLU.ConvertToRUF(new Vector3(odom.x, odom.y, 0f));

        /// <summary>
        /// Before Init: take the topics of the real rover's diff_drive_controller (Rover_2026_2027 rover2_control):
        /// /drive_controller/cmd_vel (TwistStamped, m/s) in, /drive_controller/odom out. Unity then plays the
        /// drive controller + hardware, and ROS runs joy_to_drive (or mrc_osu_autonomy's joy_to_drive_sim).
        /// </summary>
        public void UseOsuInterface()
        {
            cmdVelTopic = "/drive_controller/cmd_vel";
            cmdVelStamped = true;
            odomTopic = "/drive_controller/odom";
        }

        /// <summary>Make the rover's current position and heading the odom origin (0, 0, heading 0).</summary>
        public void ResetOrigin()
        {
            if (Rig == null) return;
            originPosition = Rig.Root.transform.position;
            originRotation = Quaternion.Euler(0f, Rig.Root.transform.eulerAngles.y, 0f); // heading only, keep odom level
        }

        /// <summary>/cmd_vel callback (runs on Unity's main thread): store the command and refresh the watchdog.</summary>
        void OnCmdVel(TwistMsg msg)   // called on the main thread by ROSConnection
        {
            CmdLinear = (float)msg.linear.x;
            CmdAngular = (float)msg.angular.z;
            lastCmdTime = Time.time;
            CmdCount++;
        }

        /// <summary>Each physics step: pass the ROS command to the drive chain (unless a key is held); stop once if /cmd_vel went quiet; step the controllers when there is no teleop.</summary>
        void FixedUpdate()
        {
            if (Rig == null) return;
            bool manual = Teleop != null && Teleop.ManualActive;
            if (!manual)
            {
                if (ExternalActive) Rig.DriveControl.Command(CmdLinear, CmdAngular);
                else if (wasActive) Rig.DriveControl.Command(0f, 0f);   // watchdog: /cmd_vel stopped
            }
            wasActive = ExternalActive;
            if (Teleop == null)   // no teleop in the scene (tests): step the drive chain here
            {
                Rig.StepControllers(Time.fixedDeltaTime);
            }
        }

        /// <summary>Each frame: publish /odom at odomRateHz and /joint_states at jointStatesRateHz.</summary>
        void Update()
        {
            if (Rig == null || Connection == null) return;
            if (Time.time - lastJointStatesTime >= 1f / jointStatesRateHz)
            {
                lastJointStatesTime = Time.time;
                Connection.Publish(jointStatesTopic, BuildJointStates());
            }
            if (Time.time - lastOdomTime < 1f / odomRateHz) return;
            lastOdomTime = Time.time;
            Connection.Publish(odomTopic, BuildOdometry());
            OdomCount++;
        }

        /// <summary>Time.time of the last /joint_states publish.</summary>
        float lastJointStatesTime = float.NegativeInfinity;

        /// <summary>The arm joints as sensor_msgs/JointState (URDF names and radians, OSU's joint order).</summary>
        public JointStateMsg BuildJointStates()
        {
            double[] positions = Rig.ArmAnglesRad().Select(a => (double)a).ToArray();
            return new JointStateMsg(Header(), RoverRig.OsuArmJoints, positions, new double[positions.Length], new double[positions.Length]);
        }

        /// <summary>The rover's odometry in ROS conventions (FLU axes, odom frame = origin pose).</summary>
        public OdometryMsg BuildOdometry()
        {
            var root = Rig.Root;
            Quaternion toOdom = Quaternion.Inverse(originRotation);
            Vector3 position = FLU.ConvertFromRUF(toOdom * (root.transform.position - originPosition));
            Quaternion rotation = FLU.ConvertFromRUF(toOdom * root.transform.rotation);
            Quaternion toBody = Quaternion.Inverse(root.transform.rotation);
            Vector3 linear = FLU.ConvertFromRUF(toBody * root.linearVelocity);
            Vector3 angular = FLU.ConvertAngularVelocityFromRUF(toBody * root.angularVelocity);

            return new OdometryMsg(
                Header(), baseFrame,
                new PoseWithCovarianceMsg(
                    new PoseMsg(new PointMsg(position.x, position.y, position.z),
                                new QuaternionMsg(rotation.x, rotation.y, rotation.z, rotation.w)),
                    new double[36]),
                new TwistWithCovarianceMsg(
                    new TwistMsg(new Vector3Msg(linear.x, linear.y, linear.z), new Vector3Msg(angular.x, angular.y, angular.z)),
                    new double[36]));
        }

        /// <summary>Header in the odom frame, stamped with Unity's time.</summary>
        HeaderMsg Header()
        {
            double t = Time.timeAsDouble;
            int sec = (int)System.Math.Floor(t);
            return new HeaderMsg(new TimeMsg(sec, (uint)((t - sec) * 1e9)), odomFrame);
        }

        /// <summary>Stop listening to ROS topics when this component is removed.</summary>
        void OnDestroy()
        {
            if (Teleop != null) Teleop.Teleported -= ResetOrigin;
            if (Connection != null)
            {
                Connection.Unsubscribe(cmdVelTopic);
                Connection.Unsubscribe(statusTopic);
                Connection.Unsubscribe(missionRouteTopic);
                Connection.Unsubscribe(armPoseTopic);
                Connection.Unsubscribe(armJointTargetTopic);
            }
        }

        /// <summary>True if Unity was started with -ros on the command line.</summary>
        public static bool RequestedOnCommandLine() =>
            System.Environment.GetCommandLineArgs().Any(a => string.Equals(a, "-ros", System.StringComparison.OrdinalIgnoreCase));

        /// <summary>The pose name after -arm-pose on the command line ("stow", "home", "none" = zero pose), or null if not given.</summary>
        public static string ArmPoseFromCommandLine()
        {
            var args = System.Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
                if (string.Equals(args[i], "-arm-pose", System.StringComparison.OrdinalIgnoreCase)) return args[i + 1].Trim();
            return null;
        }

        /// <summary>True if Unity was started with -ros-osu (use the OSU drive-controller topics, see UseOsuInterface).</summary>
        public static bool OsuInterfaceRequested() =>
            System.Environment.GetCommandLineArgs().Any(a => string.Equals(a, "-ros-osu", System.StringComparison.OrdinalIgnoreCase));
    }
}
