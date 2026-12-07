using System;
using System.IO;
using MRC.Environment;
using UnityEditor;
using UnityEditor.Recorder;
using UnityEditor.Recorder.Encoder;
using UnityEditor.Recorder.Input;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// Records the Game view to MP4 with Unity Recorder (Editor only). In Play mode, F9 (or menu
/// MRC → Toggle Recording) starts and stops a recording; leaving Play mode stops it too.
/// Files go to unity/MRC-Rover/Recordings/ (not in git). The HUD shows "REC" while recording.
/// The frame rate is variable, so the simulation keeps running in real time (important with ROS in the loop).
/// </summary>
[InitializeOnLoad]
public static class GameViewRecorder
{
    /// <summary>Folder the videos are written to (project root/Recordings).</summary>
    public static string OutputFolder => Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Recordings"));

    /// <summary>Video frame rate. Rendering is capped to this while recording: uncapped, the Recorder would read back
    /// and encode every rendered frame (100+ fps in the Editor), which makes Unity crawl. Physics keeps its fixed
    /// 100 Hz step (several steps per frame), so the simulation stays real time.</summary>
    const float RecordFps = 30f;

    /// <summary>The running recording, or null.</summary>
    static RecorderController controller;
    /// <summary>Path of the file being recorded (with extension).</summary>
    static string currentFile;
    /// <summary>True while a recording is running.</summary>
    public static bool IsRecording => controller != null && controller.IsRecording();

    /// <summary>Registers the F9 start/stop hook when the editor loads.</summary>
    static GameViewRecorder()
    {
        // F9 is read by RoverHud.Update (player loop): Game view key presses don't reach editor callbacks.
        RoverHud.RecordToggleRequested -= Toggle;   // static events survive play mode without a domain reload
        RoverHud.RecordToggleRequested += Toggle;
        EditorApplication.playModeStateChanged += state =>
        {
            if (state == PlayModeStateChange.ExitingPlayMode) Stop();
        };
    }

    /// <summary>Start or stop recording (Play mode only).</summary>
    [MenuItem("MRC/Toggle Recording (F9)")]
    public static void Toggle()
    {
        if (IsRecording) Stop();
        else Start();
    }

    /// <summary>Start an MP4 recording of the Game view.</summary>
    public static void Start()
    {
        if (!EditorApplication.isPlaying)
        {
            Debug.LogWarning("Recording works in Play mode only: press Play, then F9 (or this menu item).");
            return;
        }
        if (IsRecording) return;
        Directory.CreateDirectory(OutputFolder);
        string scene = SceneManager.GetActiveScene().name;
        string file = Path.Combine(OutputFolder, $"rover_{scene}_{DateTime.Now:yyyyMMdd_HHmmss}");

        var movie = ScriptableObject.CreateInstance<MovieRecorderSettings>();
        movie.name = "Rover video";
        movie.Enabled = true;
        movie.EncoderSettings = new CoreEncoderSettings
        {
            Codec = CoreEncoderSettings.OutputCodec.MP4,
            EncodingQuality = CoreEncoderSettings.VideoEncodingQuality.Medium,   // lighter on the encoder; no visible loss at Game view sizes
        };
        movie.AudioInputSettings.PreserveAudio = false;
        movie.ImageInputSettings = new GameViewInputSettings
        {
            OutputWidth = Even(Screen.width),     // H.264 needs even dimensions
            OutputHeight = Even(Screen.height),
        };
        movie.OutputFile = file;                  // the recorder adds .mp4

        var settings = ScriptableObject.CreateInstance<RecorderControllerSettings>();
        settings.AddRecorderSettings(movie);
        settings.SetRecordModeToManual();
        settings.FrameRatePlayback = FrameRatePlayback.Variable;   // don't touch Time.captureDeltaTime
        settings.FrameRate = RecordFps;
        settings.CapFrameRate = true;                               // render/capture at most RecordFps (see RecordFps)

        Debug.Log($"Starting recording ({Even(Screen.width)}x{Even(Screen.height)} @ {RecordFps:0} fps)...");
        try
        {
            controller = new RecorderController(settings);
            controller.PrepareRecording();
            if (!controller.StartRecording())
            {
                Debug.LogError("Unity Recorder refused to start (see its message above in the Console).");
                controller = null;
                return;
            }
        }
        catch (Exception e)
        {
            Debug.LogError($"Unity Recorder failed to start: {e}");
            controller = null;
            return;
        }
        currentFile = file + ".mp4";
        RoverHud.RecordingSince = Time.time;
        Debug.Log($"Recording the Game view to {currentFile} (F9 stops).");
    }

    /// <summary>Stop the recording (if any) and finish the file.</summary>
    public static void Stop()
    {
        RoverHud.RecordingSince = null;
        if (controller == null) return;
        if (controller.IsRecording()) controller.StopRecording();
        controller = null;
        Debug.Log($"Recording saved: {currentFile}");
    }

    /// <summary>Largest even number not above n (video encoders need even frame sizes), at least 2.</summary>
    static int Even(int n) => Mathf.Max(2, n - (n % 2));
}
