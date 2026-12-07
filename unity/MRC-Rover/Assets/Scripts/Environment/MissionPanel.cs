using System.Collections.Generic;
using System.Globalization;
using MRC.Feasibility;
using UnityEngine;
using UnityEngine.InputSystem;

namespace MRC.Environment
{
    /// <summary>
    /// In-game mission panel (IMGUI, M toggles): give the ROS 2 driver destinations and tasks.
    ///   - Plan a route: tick "Click to add", then left-click the ground; or type odom x, y and press Add.
    ///   - Send route / Go to start / 5 m square: publish /mission/waypoints (odom frame) at the chosen speed.
    ///   - Pause / Resume / Stop: publish /mission/command.
    ///   - Stow / Home: move the arm to the named pose (same as the X / Z keys and /arm/named_pose).
    /// The planned route is drawn in yellow; the driver's active route (/mission/route) in cyan, with the
    /// current target in green. Needs the ROS bridge (EnvironmentGenerator "Enable Ros").
    /// </summary>
    public class MissionPanel : MonoBehaviour
    {
        /// <summary>Speed range offered by the slider (m/s); the top is the rover's real limit (joy_to_drive).</summary>
        const float MinSpeed = 0.2f, MaxSpeed = 3.7f;
        /// <summary>Height of the waypoint markers above the ground (m).</summary>
        const float MarkerHeight = 0.8f;

        /// <summary>ROS bridge the missions go through.</summary>
        public RosRoverBridge Ros { get; private set; }
        /// <summary>Rover (its colliders are ignored when clicking the ground).</summary>
        public RoverRig Rig { get; private set; }
        /// <summary>Camera used to turn clicks into ground points.</summary>
        public Camera Cam { get; private set; }
        /// <summary>Planned (not yet sent) waypoints, in world coordinates so teleports don't move them.</summary>
        public List<Vector3> Planned { get; } = new List<Vector3>();

        /// <summary>Whether the panel window is shown (M toggles).</summary>
        bool visible = true;
        /// <summary>When true, left-clicking the ground adds a waypoint.</summary>
        bool clickToAdd = true;
        /// <summary>Route speed chosen on the slider (m/s).</summary>
        float speed = 1.0f;
        /// <summary>Text of the x field (odom frame, m).</summary>
        string xText = "5";
        /// <summary>Text of the y field (odom frame, m).</summary>
        string yText = "0";
        /// <summary>Last message shown to the user in the panel.</summary>
        string feedback = "";
        /// <summary>Window rectangle of the panel.</summary>
        Rect window = new Rect(0, 10, 330, 10);   // x set on first draw (right edge); height auto
        /// <summary>True once the window has been moved to the right edge of the screen.</summary>
        bool placed;
        /// <summary>Scroll position of the waypoint list.</summary>
        Vector2 listScroll;
        /// <summary>Style used for the world-space waypoint labels.</summary>
        GUIStyle label;

        /// <summary>Markers drawn at the planned waypoints.</summary>
        readonly List<GameObject> plannedMarkers = new List<GameObject>();
        /// <summary>Markers drawn at the driver's active route.</summary>
        readonly List<GameObject> activeMarkers = new List<GameObject>();
        /// <summary>Yellow line through the planned route.</summary>
        LineRenderer plannedLine;
        /// <summary>Cyan line through the driver's active route.</summary>
        LineRenderer activeLine;
        /// <summary>Material of planned markers.</summary>
        Material plannedMat;
        /// <summary>Material of active-route markers.</summary>
        Material activeMat;
        /// <summary>Material of the current target marker.</summary>
        Material targetMat;
        /// <summary>Material of already reached markers.</summary>
        Material doneMat;

        /// <summary>Attach to the bridge, rover and camera; create the route lines.</summary>
        public void Init(RosRoverBridge ros, RoverRig rig, Camera cam)
        {
            Ros = ros;
            Rig = rig;
            Cam = cam;
            plannedMat = EnvMaterials.Color(new Color(1f, 0.85f, 0.1f));
            activeMat = EnvMaterials.Color(new Color(0.1f, 0.8f, 1f));
            targetMat = EnvMaterials.Color(new Color(0.2f, 1f, 0.3f));
            doneMat = EnvMaterials.Color(new Color(0.45f, 0.45f, 0.45f));
            plannedLine = MakeLine("Planned route", new Color(1f, 0.85f, 0.1f));
            activeLine = MakeLine("Active route", new Color(0.1f, 0.8f, 1f));
        }

        /// <summary>False once the bridge or rover is gone (e.g. after scripts were recompiled during Play mode).</summary>
        bool Ready => Ros != null && Rig != null && Rig.Root != null;

        /// <summary>Handles the M toggle, ground clicks and redraws the route lines.</summary>
        void Update()
        {
            if (!Ready) return;
            var kb = Keyboard.current;
            if (kb != null && kb.mKey.wasPressedThisFrame) visible = !visible;

            var mouse = Mouse.current;
            if (visible && clickToAdd && mouse != null && mouse.leftButton.wasPressedThisFrame)
            {
                Vector2 m = mouse.position.ReadValue();
                bool overPanel = window.Contains(new Vector2(m.x, Screen.height - m.y));
                if (!overPanel && GroundUnderScreenPoint(m, out Vector3 point)) Planned.Add(point);
            }
            UpdateDrawing();
        }

        // ---------- world drawing ----------
        /// <summary>Refreshes the markers and lines for the planned and active routes.</summary>
        void UpdateDrawing()
        {
            // Planned route: rover -> planned points (yellow).
            Sync(plannedMarkers, Planned.Count, plannedMat);
            var planned = new List<Vector3>();
            if (Planned.Count > 0) planned.Add(Rig.Root.transform.position);
            for (int i = 0; i < Planned.Count; i++)
            {
                Vector3 p = OnGround(Planned[i]);
                Place(plannedMarkers[i], p, plannedMat);
                planned.Add(p + Vector3.up * 0.1f);
            }
            SetLine(plannedLine, planned);

            // Active route from ROS: reached = grey, target = green, rest = cyan; line from the rover through the rest.
            var route = Ros.ActiveRoute;
            int target = Ros.ActiveTarget;
            Sync(activeMarkers, route.Count, activeMat);
            var active = new List<Vector3>();
            if (target >= 0 && route.Count > 0) active.Add(Rig.Root.transform.position);
            for (int i = 0; i < route.Count; i++)
            {
                Vector3 p = OnGround(Ros.OdomToWorld(route[i]));
                Place(activeMarkers[i], p, i == target ? targetMat : (target >= 0 && i < target ? doneMat : activeMat));
                if (target < 0 || i >= target) active.Add(p + Vector3.up * 0.1f);
            }
            SetLine(activeLine, active);
        }

        /// <summary>Makes `markers` hold exactly `count` markers using `material`.</summary>
        void Sync(List<GameObject> markers, int count, Material material)
        {
            while (markers.Count < count)
            {
                var marker = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                marker.name = "Waypoint marker";
                Destroy(marker.GetComponent<Collider>());     // markers must not touch the physics
                marker.transform.SetParent(transform, false);
                marker.transform.localScale = new Vector3(0.35f, MarkerHeight / 2f, 0.35f);
                marker.GetComponent<Renderer>().sharedMaterial = material;
                markers.Add(marker);
            }
            for (int i = 0; i < markers.Count; i++) markers[i].SetActive(i < count);
        }

        /// <summary>Puts a marker at a ground point with the given material.</summary>
        static void Place(GameObject marker, Vector3 ground, Material material)
        {
            marker.transform.position = ground + Vector3.up * (MarkerHeight / 2f);
            var r = marker.GetComponent<Renderer>();
            if (r.sharedMaterial != material) r.sharedMaterial = material;
        }

        /// <summary>Creates a thin line renderer with the given name and colour.</summary>
        LineRenderer MakeLine(string name, Color color)
        {
            var line = new GameObject(name).AddComponent<LineRenderer>();
            line.transform.SetParent(transform, false);
            var shader = Shader.Find("Sprites/Default");
            line.sharedMaterial = shader != null ? new Material(shader) : EnvMaterials.Color(color);
            line.startColor = line.endColor = color;
            line.startWidth = line.endWidth = 0.08f;
            line.positionCount = 0;
            return line;
        }

        /// <summary>Sets a line renderer to run through the given points.</summary>
        static void SetLine(LineRenderer line, List<Vector3> points)
        {
            line.positionCount = points.Count;
            line.SetPositions(points.ToArray());
        }

        // ---------- ground queries ----------
        /// <summary>True if the collider belongs to the rover (such clicks are ignored).</summary>
        bool IsRover(Collider c) => Rig.Robot != null && c.transform.IsChildOf(Rig.Robot.transform);

        /// <summary>Nearest non-rover surface under a screen point.</summary>
        bool GroundUnderScreenPoint(Vector2 screen, out Vector3 point)
        {
            point = default;
            if (Cam == null) return false;
            float best = float.PositiveInfinity;
            foreach (var hit in Physics.RaycastAll(Cam.ScreenPointToRay(screen), 2000f, ~0, QueryTriggerInteraction.Ignore))
                if (!IsRover(hit.collider) && hit.distance < best) { best = hit.distance; point = hit.point; }
            return best < float.PositiveInfinity;
        }

        /// <summary>`p` moved onto the highest non-rover surface below/above it (unchanged if there is none).</summary>
        Vector3 OnGround(Vector3 p)
        {
            float best = float.NegativeInfinity;
            foreach (var hit in Physics.RaycastAll(new Vector3(p.x, p.y + 500f, p.z), Vector3.down, 1000f, ~0, QueryTriggerInteraction.Ignore))
                if (!IsRover(hit.collider) && hit.point.y > best) best = hit.point.y;
            return float.IsNegativeInfinity(best) ? p : new Vector3(p.x, best, p.z);
        }

        // ---------- panel ----------
        /// <summary>Draws the panel window and the waypoint labels.</summary>
        void OnGUI()
        {
            if (!Ready) return;
            label ??= new GUIStyle(GUI.skin.label) { richText = true, wordWrap = true };
            if (!visible)
            {
                GUI.Box(new Rect(Screen.width - 170, 10, 160, 24), "Mission panel: M");
                return;
            }
            if (!placed) { window.x = Screen.width - window.width - 10; placed = true; }   // start at the right edge
            window = GUILayout.Window(GetInstanceID(), window, DrawWindow, "Mission  (M hides)");

            // Number the markers on screen.
            if (Cam == null) return;
            for (int i = 0; i < Planned.Count; i++) Tag(OnGround(Planned[i]), $"{i + 1}", "yellow");
            for (int i = 0; i < Ros.ActiveRoute.Count; i++) Tag(OnGround(Ros.OdomToWorld(Ros.ActiveRoute[i])), $"{i + 1}", "cyan");
        }

        /// <summary>Draws a text label at a world position in the given colour.</summary>
        void Tag(Vector3 world, string text, string color)
        {
            Vector3 s = Cam.WorldToScreenPoint(world + Vector3.up * (MarkerHeight + 0.4f));
            if (s.z <= 0) return;
            GUI.Label(new Rect(s.x - 10, Screen.height - s.y - 10, 40, 20), $"<b><color={color}>{text}</color></b>", label);
        }

        /// <summary>Contents of the panel window (buttons, slider, waypoint list).</summary>
        void DrawWindow(int id)
        {
            Vector2 here = Ros.WorldToOdom(Rig.Root.transform.position);
            GUILayout.Label($"ROS {(Ros.Connected ? "<color=lime>connected</color>" : "<color=red>not connected</color>")}" +
                            $"   driver: <b>{(string.IsNullOrEmpty(Ros.Status) ? "no status yet" : Ros.Status)}</b>", label);
            GUILayout.Label($"Rover at odom ({here.x:F1}, {here.y:F1}) m   (x forward, y left of the start)", label);

            GUILayout.Space(4);
            GUILayout.Label("<b>Plan a route</b>", label);
            clickToAdd = GUILayout.Toggle(clickToAdd, " Click the ground to add waypoints");
            GUILayout.BeginHorizontal();
            GUILayout.Label("x", GUILayout.Width(12));
            xText = GUILayout.TextField(xText, GUILayout.Width(60));
            GUILayout.Label("y", GUILayout.Width(12));
            yText = GUILayout.TextField(yText, GUILayout.Width(60));
            if (GUILayout.Button("Add (odom m)"))
            {
                if (TryParse(xText, out float x) && TryParse(yText, out float y)) Planned.Add(Ros.OdomToWorld(new Vector2(x, y)));
                else feedback = "x and y must be numbers (metres).";
            }
            GUILayout.EndHorizontal();

            listScroll = GUILayout.BeginScrollView(listScroll, GUILayout.Height(Mathf.Clamp(22 * Planned.Count + 6, 30, 140)));
            if (Planned.Count == 0) GUILayout.Label("<i>No planned waypoints.</i>", label);
            for (int i = 0; i < Planned.Count; i++)
            {
                Vector2 o = Ros.WorldToOdom(Planned[i]);
                GUILayout.BeginHorizontal();
                GUILayout.Label($"{i + 1}.  ({o.x:F1}, {o.y:F1})   {Vector2.Distance(here, o):F1} m away", label);
                if (GUILayout.Button("x", GUILayout.Width(24))) { Planned.RemoveAt(i); GUILayout.EndHorizontal(); break; }
                GUILayout.EndHorizontal();
            }
            GUILayout.EndScrollView();
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Undo last") && Planned.Count > 0) Planned.RemoveAt(Planned.Count - 1);
            if (GUILayout.Button("Clear plan")) Planned.Clear();
            GUILayout.EndHorizontal();

            GUILayout.Space(4);
            GUILayout.Label($"<b>Speed</b>  {speed:F1} m/s  (rover max {MaxSpeed} m/s)", label);
            speed = Mathf.Round(GUILayout.HorizontalSlider(speed, MinSpeed, MaxSpeed) * 10f) / 10f;

            GUILayout.Space(4);
            GUILayout.Label("<b>Tasks</b>", label);
            GUI.enabled = Planned.Count > 0;
            if (GUILayout.Button($"Send planned route ({Planned.Count} point{(Planned.Count == 1 ? "" : "s")})"))
            {
                var points = new List<Vector2>();
                foreach (var p in Planned) points.Add(Ros.WorldToOdom(p));
                Send(points, "Planned route sent.");
                Planned.Clear();
            }
            GUI.enabled = true;
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Go to start (0, 0)")) Send(new List<Vector2> { Vector2.zero }, "Returning to the start.");
            if (GUILayout.Button("5 m square here"))
            {
                // A square relative to the rover's current position and odom axes.
                var square = new List<Vector2> { here + new Vector2(5, 0), here + new Vector2(5, 5), here + new Vector2(0, 5), here };
                Send(square, "5 m square sent.");
            }
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Pause")) Command("pause");
            if (GUILayout.Button("Resume")) Command("resume");
            GUI.backgroundColor = new Color(1f, 0.45f, 0.45f);
            if (GUILayout.Button("STOP")) Command("stop");
            GUI.backgroundColor = Color.white;
            GUILayout.EndHorizontal();

            GUILayout.Space(4);
            GUILayout.Label($"<b>Arm</b>  {ArmState()}", label);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Stow (retract)")) MoveArm("stow");
            if (GUILayout.Button("Home (upright)")) MoveArm("home");
            GUILayout.EndHorizontal();

            GUILayout.Label($"Active route: {(Ros.ActiveRoute.Count == 0 ? "none" : $"{Ros.ActiveRoute.Count} points")}" +
                            (string.IsNullOrEmpty(feedback) ? "" : $"\n<i>{feedback}</i>"), label);
            GUILayout.Label("<size=11>Holding a drive key overrides ROS. Left click = add point, right drag = orbit.</size>", label);
            GUI.DragWindow();
        }

        /// <summary>Current arm state for the panel: the named pose it is commanded to (or "manual"), and whether it is still moving.</summary>
        string ArmState()
        {
            string pose = Rig.CurrentArmPose();
            if (pose == null) return "manual";
            return Rig.ArmPoseReached(pose) ? pose : pose + " (moving)";
        }

        /// <summary>Move the arm to a named pose from the panel (same call as the X / Z keys and /arm/named_pose).</summary>
        void MoveArm(string pose) =>
            feedback = Rig.SetArmPose(pose) ? $"Arm -> {pose}." : $"No '{pose}' pose in the manifest.";

        /// <summary>Publishes a route of odom-frame points with the chosen speed, and reports it in the panel.</summary>
        void Send(List<Vector2> odomPoints, string message)
        {
            if (!Ros.Connected) { feedback = "Not connected to ROS - is the ros2 launch running?"; return; }
            Ros.SendCommand(string.Format(CultureInfo.InvariantCulture, "speed {0:0.0}", speed));   // speed first, then the route
            Ros.SendRoute(odomPoints);
            feedback = message;
        }

        /// <summary>Publishes a pause, resume or stop command to /mission/command.</summary>
        void Command(string command)
        {
            if (!Ros.Connected) { feedback = "Not connected to ROS - is the ros2 launch running?"; return; }
            Ros.SendCommand(command);
            feedback = $"Sent '{command}'.";
        }

        /// <summary>Parses a number typed in a text field (invariant culture).</summary>
        static bool TryParse(string s, out float value) =>
            float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out value) && float.IsFinite(value);
    }
}
