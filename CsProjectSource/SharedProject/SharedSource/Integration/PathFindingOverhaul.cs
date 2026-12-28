using Barotrauma;
using Barotrauma.Plugins;
using HarmonyLib;
using System.Runtime.CompilerServices;

[assembly: IgnoresAccessChecksTo("Barotrauma")]
[assembly: IgnoresAccessChecksTo("DedicatedServer")]

namespace PathFindingOverhaul;

public sealed partial class PathFindingOverhaul : IBarotraumaPlugin
{
    internal const string HarmonyId = "NotAlwaysTrue.PathFindingOverhaul";
    private readonly Harmony harmony = new(HarmonyId);
    internal static IDebugConsole Console { get; private set; } = null!;
    internal static IGameNetwork Network { get; private set; } = null!;
    private bool ready;

    public void Init()
    {
        NavigationSettings.Register(PluginServiceProvider.GetService<ISettingsService>());
    }

    public void OnContentLoaded()
    {
        // The game normally loads settings after this callback, but a live reload can prepare meshes here.
        if (!ready && GameMain.GameSession != null)
        {
            PluginServiceProvider.GetService<ISettingsService>().Load();
            NavigationSettings.BeginRound();
        }
        ResetRound();
        if (Level.Loaded is { Generating: false })
        {
            // Content can be reloaded in an already running round, after StartRound.
            if (GameMain.GameSession?.IsRunning == true) { NavigationWorld.Instance.PrepareRound(); }
        }
        if (ready) { PrepareSubEditorTest(); return; }
        Console = PluginServiceProvider.GetService<IDebugConsole>();
        Network = PluginServiceProvider.GetService<IGameNetwork>();
        harmony.PatchAll(typeof(PathFindingOverhaul).Assembly);
        PluginServiceProvider.GetService<ISimpleHookService>().RegisterHook<PluginRoundStartedDelegate>(PrepareNavigation);
        Network.RegisterNetworkHeaders<DebugHeader>();
        InitPlatform();
        RegisterDebugCommands();
        ready = true;
        PrepareSubEditorTest();
    }

    public void Dispose()
    {
        harmony.UnpatchSelf();
        if (ready)
        {
            PluginServiceProvider.GetService<ISimpleHookService>().DeregisterHook<PluginRoundStartedDelegate>(PrepareNavigation);
            DeregisterDebugCommands();
            DisposePlatform();
        }
        ready = false;
        ResetRound();
    }

    private static void PrepareNavigation(GameSession session) => NavigationWorld.Instance.PrepareRound();

    internal static void ResetRound()
    {
        NavigationWorld.Instance.Clear();
        Navigator.Reset();
        StuckRecovery.Clear();
        ObstacleSteering.Clear();
        FrameBudget.Clear();
        RouteInvalidation.Clear();
        Swimming.Clear();
        EnvironmentCostWorld.Clear();
        AvoidanceWorld.Clear();
        EnvironmentReview.Clear();
        VesselNavigation.Reset();
        NavMeshQuery.Reset();
        NavigationMetrics.Clear();
        ResetDebugProbes();
        SimulationTime.Clear();
        ResetPlatform();
    }

    static partial void ResetDebugProbes();
    static partial void InitPlatform();
    static partial void PrepareSubEditorTest();
    static partial void DisposePlatform();
    static partial void ResetPlatform();
}
