using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal enum DebugHeader : byte { Subscribe, Route, Local }
[NetworkSerialize]
internal readonly record struct Selection(ushort Target, uint Generation) : INetSerializableStruct;
[NetworkSerialize]
internal readonly record struct RoutePacket(ushort Target, uint Generation, Vector2 Position, Vector2[] Points, byte[] Actions, ushort[] Interactions, string Reason) : INetSerializableStruct;

internal static class DebugRoutes
{
    // Keep the route packet layout stable. Reserve two high bits for independent action modifiers.
    internal const byte OneWay = 0x80;
    internal const byte Crouched = 0x40;
    internal const byte ActionMask = 0x3f;
    private static byte EncodeAction(RouteStep step) => (byte)((byte)step.Action |
        (step.RequiresCrouch ? Crouched : 0) |
        ((step.Direction & VerticalDirection.OneWay) != 0 ? OneWay : 0));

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

    // Capture only the active plan. Reading debug data must never ask the pathfinder to replan.
    internal static RoutePacket Snapshot(Selection selection) => Snapshot(selection,Entity.FindEntityByID(selection.Target));

    internal static RoutePacket Snapshot(Selection selection, Entity? entity)
    {
        if (Helm(entity) is Steering helm)
        {
            var position = helm.ControlledSub?.WorldPosition ?? helm.Item.WorldPosition;
            var status = HelmStatus(helm);
            if (!SteeringActive(helm)) { return Packet(position, null, status); }
            if (helm.posToMaintain is Vector2 hold)
            { return new(selection.Target, selection.Generation, position, [hold], [(byte)NavAction.Steer], [], status); }
            return Packet(position, helm.SteeringPath, status, steering: true);
        }
        if (entity is not Character actor)
        { return Packet(entity?.WorldPosition ?? Vector2.Zero, null, "No active autopilot"); }

        var manager = actor.AIController?.SteeringManager as IndoorsSteeringManager;
        var path = manager != null ? manager.CurrentPath : Swimming.Current(actor);
        string state = path switch
        {
            { Unreachable: true } => Navigator.Failures.TryGetValue(path, out var failure)
                ? $"Unreachable ({failure})" : "Unreachable",
            _ when manager?.IsPathDirty == true => "Awaiting replan",
            null => "No active route",
            { Finished: true } => "Arrived",
            _ => $"Waypoint {path.CurrentIndex + 1}/{path.Nodes.Count}"
        };
        if (path is { Finished: false, Unreachable: false } && Navigator.Routes.TryGetValue(path, out var route))
        {
            if (!string.IsNullOrWhiteSpace(route.Reason)) { state += $" | {route.Reason}"; }
            if (route.BlockedDoor is { } door) { state += $" | Blocked by door #{door.Item.ID}"; }
            if (selection.Generation != 0 && EnvironmentReview.Describe(actor,path) is { } cost) { state += "\n" + cost.Describe(); }
        }
        return Packet(actor.WorldPosition, path, $"{Activity(actor)}\n{state}");

        RoutePacket Packet(Vector2 origin, SteeringPath? plan, string reason, bool steering = false)
        {
            if (plan is not { Finished: false, Unreachable: false, CurrentNode: not null })
            { return new(selection.Target, selection.Generation, origin, [], [], [], reason); }
            int first = plan.CurrentIndex;
            int count = Math.Min(96, plan.Nodes.Count - first);
            var points = new Vector2[count];
            var actions = new byte[count];
            var targets = new ushort[count];
            Navigator.Routes.TryGetValue(plan, out var record);
            for (int i = 0; i < count; i++)
            {
                int index = first + i;
                var node = plan.Nodes[index];
                points[i] = node.WorldPosition;
                if (steering) { actions[i] = (byte)NavAction.Steer; }
                else if (record != null && index < record.Steps.Length && record.Steps[index].Target == node)
                {
                    var step = record.Steps[index];
                    actions[i] = EncodeAction(step);
                    targets[i] = step.Interaction?.ID ?? Entity.NullEntityID;
                }
                else { actions[i] = ActionMask; }
            }
            return new(selection.Target, selection.Generation, origin, points, actions, targets, reason);
        }
    }

    private static string Activity(Character actor)
    {
        if (actor.IsDead) { return "Dead"; }
        if (actor.AIController is not { Enabled: true } ai) { return "AI inactive"; }
        if (ai is EnemyAIController enemy) { return enemy.State.ToString(); }
        if (ai is not HumanAIController human || human.ObjectiveManager?.CurrentObjective is not { } objective)
        { return "Idle"; }
        var active = human.ObjectiveManager.GetActiveObjective();
        string task = Name(objective);
        return active != null && active != objective && Name(active) != task ? $"{task} > {Name(active)}" : task;

        static string Name(AIObjective item) => string.IsNullOrWhiteSpace(item.Identifier.Value)
            ? item.GetType().Name.Replace("AIObjective", "") : item.Identifier.Value;
    }
}
