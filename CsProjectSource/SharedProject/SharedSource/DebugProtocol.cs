using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal enum DebugHeader : byte { Subscribe, Route }
[NetworkSerialize]
internal readonly record struct Selection(ushort Target, uint Generation) : INetSerializableStruct;
[NetworkSerialize]
internal readonly record struct RoutePacket(ushort Target, uint Generation, Vector2 Position, Vector2[] Points, byte[] Actions, ushort[] Interactions, string Reason) : INetSerializableStruct;

internal static class DebugRoutes
{
    internal static Steering? Helm(Entity? entity) => entity switch
    {
        Item item => item.GetComponent<Steering>(),
        Submarine sub => Powered.PoweredList.OfType<Steering>().FirstOrDefault(s => s.ControlledSub == sub && s.AutoPilot),
        _ => null
    };

    internal static bool SteeringActive(Steering helm) => helm.AutoPilot && helm.ControlledSub is { Removed: false } &&
        !helm.Item.Removed && helm.HasPower && helm.lastReceivedSteeringSignalTime < Timing.TotalTime - 1 &&
        !(helm.AIRamTimer > 0 && helm.aiTacticalTarget.HasValue);

    internal static string HelmStatus(Steering helm)
    {
        if (!SteeringActive(helm)) { return "Autopilot inactive"; }
        if (helm.posToMaintain.HasValue) { return "Autopilot | Hold position"; }
        var path = helm.SteeringPath;
        if (path == null) { return "Autopilot | Awaiting route"; }
        if (path.Unreachable) { return "Autopilot | Unreachable"; }
        return path.Finished ? "Autopilot | Arrived" : $"Autopilot | Waypoint {path.CurrentIndex+1}/{path.Nodes.Count}";
    }

    internal static RoutePacket Snapshot(Selection selection)
    {
        var entity = Entity.FindEntityByID(selection.Target);
        if (Helm(entity) is Steering helm)
        {
            Vector2[] remaining = [];
            if (SteeringActive(helm))
            {
                if (helm.posToMaintain is Vector2 hold) { remaining = [hold]; }
                else if (helm.SteeringPath is { Unreachable:false, Finished:false } active)
                { remaining = active.Nodes.Skip(active.CurrentIndex).Take(96).Select(n => n.WorldPosition).ToArray(); }
            }
            return new(selection.Target,selection.Generation,helm.ControlledSub?.WorldPosition ?? helm.Item.WorldPosition,
                remaining,[],[],HelmStatus(helm));
        }
        var path = entity switch
        {
            Character c when c.AIController?.SteeringManager is IndoorsSteeringManager m => m.CurrentPath,
            Character c => Swimming.Current(c),
            _ => null
        };
        var pos = entity?.WorldPosition ?? Vector2.Zero;
        string state;
        if (path is { Unreachable: true })
        {
            state = Navigator.Failures.TryGetValue(path, out var failure) ? $"Unreachable ({failure})" : "Unreachable";
        }
        else if (entity is Character { AIController.SteeringManager: IndoorsSteeringManager { IsPathDirty: true } })
        {
            state = "Awaiting replan";
        }
        else { state = path == null ? "No active route" : path.Finished ? "Arrived" : "Following route"; }
        if (path?.CurrentNode != null) { state += $" | Waypoint {path.CurrentIndex + 1}/{path.Nodes.Count}"; }
        if (path != null && !path.Unreachable && !path.Finished && Navigator.Routes.TryGetValue(path, out var r))
        { state += $"\n{r.Reason}"; }
        string? activity = (entity as Character)?.AIController switch
        {
            HumanAIController human => human.ObjectiveManager?.CurrentObjective?.Identifier.Value,
            EnemyAIController enemy => enemy.State.ToString(),
            _ => null
        };
        string reason = string.IsNullOrEmpty(activity) ? state : $"{activity} | {state}";
        // Bound each update, showing the next section of the actual route even for very long level paths.
        Vector2[] points = path?.Nodes.Skip(path.CurrentIndex).Take(96).Select(n => n.WorldPosition).ToArray() ?? [];
        RouteStep[] steps = path != null && Navigator.Routes.TryGetValue(path, out var info) ?
            info.Steps.Skip(path.CurrentIndex).Take(points.Length).ToArray() : [];
        return new(selection.Target, selection.Generation, pos, points, steps.Select(s => (byte)s.Action).ToArray(),
            steps.Select(s => s.Interaction?.ID ?? Entity.NullEntityID).ToArray(), reason);
    }
}
