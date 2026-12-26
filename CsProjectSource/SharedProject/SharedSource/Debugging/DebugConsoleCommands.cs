using Barotrauma;
using Barotrauma.Plugins;
#if CLIENT
using Barotrauma.Networking;
using HarmonyLib;
#endif

namespace PathFindingOverhaul;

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
        Console.NewMessage(NavigationMetrics.QueryStats +
            $"Round navigation preparation {world.PreparationMilliseconds:F1} ms. " +
            $"Includes {world.PreparedProfiles} character profiles and indexes {world.IndexMilliseconds:F1} ms, " +
            $"warmup wait {world.CompileWaitMilliseconds:F1} ms. " +
            NavigationCompilation.Stats + NavigationMetrics.ReadyStats +
            $"Mesh builds {world.Builds}, frozen {world.Frozen}. " +
            $"Mesh build time {world.BuildMilliseconds:F1} ms total, {world.PeakBuildMilliseconds:F2} ms peak. " +
            NavigationMetrics.TickStats +
            $"Managed heap {GC.GetTotalMemory(false) / 1048576.0:F1} MiB. " + NavigationMetrics.Stats);
    }
}
