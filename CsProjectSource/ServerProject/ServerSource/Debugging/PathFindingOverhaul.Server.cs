using Barotrauma;
using Barotrauma.Networking;
using HarmonyLib;

namespace PathFindingOverhaul;

public sealed partial class PathFindingOverhaul
{
    private static readonly Dictionary<Client, Selection> subscriptions = new();
    private static double nextUpdate;
    private static bool Authorized(Client c) => GameMain.Server != null &&
        (c.Connection == GameMain.Server.OwnerConnection || c.HasPermission(ClientPermissions.ManageSettings));

    static partial void InitPlatform()
    {
        Network.RegisterHandler<DebugHeader, Selection>(DebugHeader.Subscribe, (selection, client) =>
        {
            if (selection.Target == 0 || !Authorized(client)) { subscriptions.Remove(client); return; }
            subscriptions[client] = selection;
        });
    }
    static partial void ResetPlatform() { subscriptions.Clear(); nextUpdate = 0; }
    static partial void DisposePlatform() => subscriptions.Clear();

    [HarmonyPatch(typeof(GameScreen), nameof(GameScreen.Update))]
    private static class DebugFeed
    {
        static void Postfix()
        {
            if (subscriptions.Count == 0 || Timing.TotalTime < nextUpdate || GameMain.Server == null) { return; }
            nextUpdate = Timing.TotalTime + 0.4;
            foreach (var (client, selection) in subscriptions.ToArray())
            {
                if (!GameMain.Server.ConnectedClients.Contains(client) || !Authorized(client))
                { subscriptions.Remove(client); continue; }
                var entity = Entity.FindEntityByID(selection.Target);
                Network.SendToClient(client, DebugHeader.Route, DebugRoutes.Snapshot(selection,entity));
                if (entity is Character c && !c.IsDead)
                { Network.SendToClient(client,DebugHeader.Local,LocalDiagnostics.Capture(selection,c)); }
                if (entity == null) { subscriptions.Remove(client); }
            }
        }
    }
}
