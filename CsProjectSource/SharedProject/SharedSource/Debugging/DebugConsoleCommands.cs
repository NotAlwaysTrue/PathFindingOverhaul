using Barotrauma;
using Barotrauma.Plugins;
#if CLIENT
using Barotrauma.Networking;
using HarmonyLib;
#endif

namespace PathFindingOverhaul;

internal sealed class TimingSamples
{
    private readonly double[] values = new double[512];
    private int count, next;

    internal void Add(double milliseconds)
    {
        values[next] = milliseconds;
        next = (next + 1) % values.Length;
        count = Math.Min(count + 1, values.Length);
    }

    internal void Clear() => next = count = 0;

    internal double P95 => count == 0 ? 0 :
        values.Take(count).Order().ElementAt((int)Math.Ceiling(count * 0.95) - 1);
}

public sealed partial class PathFindingOverhaul
{
#if CLIENT
    // This local command is absent from the server's list of grantable console commands.
    [HarmonyPatch(typeof(DebugConsole), "IsCommandPermitted")]
    private static class LocalRouteCommandPermission
    {
        static void Postfix(Identifier command, GameClient client, ref bool __result)
        {
            if (command == "navmesh" && (client.IsServerOwner || client.HasPermission(ClientPermissions.ManageSettings)))
            {
                __result = true;
            }
        }
    }
#endif
    private static void RegisterDebugCommands()
    {
        Console.RegisterCommand("navmeshstats", "Show NavMesh timings and managed heap usage.", CommandFlags.None, ShowPerformance);
#if CLIENT
        Console.RegisterCommand("navmesh", "With debugai enabled: navmesh select | clear | invalid | <character, helm or submarine ID>",
            CommandFlags.DoNotRelayToServer, SelectDebugRoute);
#endif
    }

    private static void DeregisterDebugCommands()
    {
#if CLIENT
        Console.DeregisterCommand("navmesh");
#endif
        Console.DeregisterCommand("navmeshstats");
    }

    private static void ShowPerformance(string[] args)
    {
        var world = NavigationWorld.Instance;
        Console.NewMessage($"Path query P95 {Navigator.P95:F2} ms ({Navigator.Queries} queries). " +
            $"Round navigation preparation {world.PreparationMilliseconds:F1} ms. " +
            $"Includes {world.PreparedProfiles} character profiles and indexes {world.IndexMilliseconds:F1} ms, " +
            $"warmup wait {world.CompileWaitMilliseconds:F1} ms. " +
            NavigationCompilation.Stats + NavigationMetrics.QueryStats +
            $"Mesh builds {world.Builds}, frozen {world.Frozen}. " +
            $"Mesh build time {world.BuildMilliseconds:F1} ms total, {world.PeakBuildMilliseconds:F2} ms peak. " +
            $"Simulation update P95 {SimulationTime.P95:F2} ms, peak {SimulationTime.Peak:F2} ms; " +
            $"{SimulationTime.OverBudget}/{SimulationTime.Ticks} ticks over 16 ms. Timed navigation peak {SimulationTime.NavigationPeak:F2} ms, " +
            $"{SimulationTime.NavigationOverBudget} ticks over 16 ms. " +
            $"Managed heap {GC.GetTotalMemory(false) / 1048576.0:F1} MiB. " + NavigationMetrics.Stats);
    }
}
