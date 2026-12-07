// Builds the Windows standalone player: the test environment with the imported rover baked in.
// The editor finds the rover through AssetDatabase, which does not exist in a player, so the build
// writes the rover prefab and manifest into a temporary copy of the scene before building it.
//
// Menu: MRC > Build Windows Player
// Batch: Unity -batchmode -projectPath unity/MRC-Rover -executeMethod BuildStandalone.BuildFromCommandLine
//        [-variant tuned] [-output <folder>/MRC-Rover.exe]   (normally run through unity/build_standalone.ps1)
using System.IO;
using System.Linq;
using MRC.Environment;
using MRC.Feasibility;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Builds the Windows standalone player with the imported rover baked into the scene.</summary>
public static class BuildStandalone
{
    /// <summary>Temporary scene the build runs from; deleted afterwards so the committed scene stays untouched.</summary>
    const string TempScenePath = "Assets/Scenes/_BuildTemp.unity";

    /// <summary>Default location of the built executable, relative to the Unity project folder.</summary>
    const string DefaultOutput = "Builds/MRC-Rover-win64/MRC-Rover.exe";

    /// <summary>Menu MRC &gt; Build Windows Player (robot variant 'tuned', default output folder).</summary>
    [MenuItem("MRC/Build Windows Player")]
    public static void BuildFromMenu()
    {
        if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
        Build("tuned", DefaultOutput);
    }

    /// <summary>Batch entry point: [-variant name] [-output path.exe]; exits Unity with 0 on success, 1 on failure.</summary>
    public static void BuildFromCommandLine()
    {
        int code = 0;
        try { Build(FeasibilityPaths.Arg("-variant") ?? "tuned", FeasibilityPaths.Arg("-output") ?? DefaultOutput); }
        catch (System.Exception e) { Debug.LogException(e); code = 1; }
        EditorApplication.Exit(code);
    }

    /// <summary>Bake the rover of Assets/Robots/&lt;variant&gt;/ into a copy of the test-environment scene and build it to `output`; throws if anything is missing or the build fails.</summary>
    public static void Build(string variant, string output)
    {
        string folder = $"Assets/Robots/{variant}";
        var prefab = AssetDatabase.FindAssets("t:Prefab", new[] { folder })
            .Select(AssetDatabase.GUIDToAssetPath)
            .Where(p => Path.GetDirectoryName(p).Replace('\\', '/') == folder)
            .Select(AssetDatabase.LoadAssetAtPath<GameObject>)
            .FirstOrDefault();
        var manifest = AssetDatabase.LoadAssetAtPath<TextAsset>($"{folder}/manifest.json");
        if (prefab == null || manifest == null)
            throw new System.Exception($"No imported rover in {folder}/. Run unity/run_feasibility first (it imports the rover).");
        if (!File.Exists(EnvironmentSceneBuilder.ScenePath))
            throw new System.Exception($"{EnvironmentSceneBuilder.ScenePath} is missing. Run MRC > Create Test Environment Scene.");

        AssetDatabase.DeleteAsset(TempScenePath);
        if (!AssetDatabase.CopyAsset(EnvironmentSceneBuilder.ScenePath, TempScenePath))
            throw new System.Exception($"Could not copy the scene to {TempScenePath}.");
        try
        {
            var scene = EditorSceneManager.OpenScene(TempScenePath, OpenSceneMode.Single);
            var generator = scene.GetRootGameObjects().Select(g => g.GetComponent<EnvironmentGenerator>()).FirstOrDefault(g => g != null);
            if (generator == null) throw new System.Exception("The scene has no EnvironmentGenerator.");
            generator.robotVariant = variant;
            generator.robotPrefab = prefab;
            generator.robotManifest = manifest;
            generator.enableRos = false;          // the player runs standalone; -ros / -ros-osu on the command line turn ROS on
            generator.rosOsuInterface = false;
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);

            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(output)));
            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { TempScenePath },
                locationPathName = output,
                target = BuildTarget.StandaloneWindows64,
                options = BuildOptions.None,
            });
            if (report.summary.result != BuildResult.Succeeded)
                throw new System.Exception($"Build {report.summary.result}: {report.summary.totalErrors} error(s). See the Unity log.");
            Debug.Log($"[Build] {report.summary.outputPath}: {report.summary.totalSize / (1024 * 1024)} MB in {report.summary.totalTime.TotalSeconds:F0} s.");
        }
        finally
        {
            EditorSceneManager.OpenScene(EnvironmentSceneBuilder.ScenePath, OpenSceneMode.Single);
            AssetDatabase.DeleteAsset(TempScenePath);
        }
    }
}
