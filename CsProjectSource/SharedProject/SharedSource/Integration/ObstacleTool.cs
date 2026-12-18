using Barotrauma;
using Barotrauma.Extensions;
using Barotrauma.Items.Components;
using FarseerPhysics.Dynamics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// The crew must carry a working cutter. Keep the game's equip, aiming,
// component requirements, hit detection and OnUse effects in the loop.
internal sealed class ObstacleTool
{
    private const double NoProgressTimeout = 4;
    private static readonly Identifier CuttingEquipment = "cuttingequipment".ToIdentifier();
    private static readonly Identifier WeldingFuel = "weldingtoolfuel".ToIdentifier();
    private RepairTool? selected;
    private double lastUpdate = -1;
    private double? lastProgress;
    private Vector2? workPosition;

    internal void HoldPosition(IndoorsSteeringManager steering, AIObjectiveGoTo move, ExteriorApproach obstacle)
    {
        // Keep a stable working distance from the surface even while the
        // path is being refreshed. Use normal swimming to counter drift.
        var actor = steering.character;
        var away = actor.WorldPosition - obstacle.Contact;
        if (away.LengthSquared() < 1) { return; }
        if (workPosition == null || Vector2.DistanceSquared(workPosition.Value,obstacle.Contact) > 140*140)
        { workPosition = obstacle.Contact + Vector2.Normalize(away)*88; }
        var correction = (workPosition.Value-actor.WorldPosition)*0.026f -
            actor.AnimController.Collider.LinearVelocity * 0.4f;
        if (correction.LengthSquared() > 1) { correction.Normalize(); }
        steering.SteeringManual((float)Timing.Step,correction);
        // The periodic scooter check would otherwise stow the active cutter.
        move.checkScooterTimer = Math.Max(move.checkScooterTimer,0.2f);
    }

    internal bool Operate(Character actor, RouteRecord route, double now, out bool progress)
    {
        progress = false;
        if (lastUpdate == now) { return true; }
        lastUpdate = now;
        lastProgress ??= now;
        if (now - lastProgress > NoProgressTimeout) { return false; }

        if (selected == null || !actor.HasItem(selected.Item) || !Ready(selected,actor,route))
        {
            selected = Select(actor,route);
            if (selected == null) { return false; }
        }
        var item = selected.Item;
        if (!actor.HeldItems.Contains(item))
        {
            var hands = item.AllowedSlots.Where(s => (s & (InvSlotType.RightHand | InvSlotType.LeftHand)) != 0);
            // CharacterInventory stows the previous item if there is room.
            // Never drop the cargo of a transport task to free up a hand.
            if (!actor.Inventory.TryPutItem(item,actor,hands) || !actor.HeldItems.Contains(item)) { return false; }
        }

        var target = route.BlockedDoor?.Item.WorldPosition ??
            (route.BlockedWall is { } wall ? wall.LocalPoint + wall.Barrier.Submarine.Position :
                route.BlockedExterior!.Value.Contact);
        var aim = target - actor.AnimController.AimSourceWorldPos;
        if (aim.LengthSquared() < 1) { return true; }
        var dir = Vector2.Normalize(aim);
        actor.CursorPosition = actor.AnimController.AimSourcePos + dir * 250;
        actor.SetInput(InputType.Aim,false,true);
        if (actor.AnimController.InWater)
        {
            actor.AnimController.Collider.SmoothRotate(MathUtils.VectorToAngle(dir*actor.AnimController.Dir),5);
        }
        if (item.body == null || Vector2.Dot(VectorExtensions.Forward(item.body.TransformedRotation),dir) < 0.85f)
        { return true; }

        double before = Damage(route);
        var previous = current;
        try
        {
            current = (selected,actor,route);
            item.UseItemComponent(selected,(float)Timing.Step,actor);
        }
        finally { current = previous; }
        progress = Damage(route) > before;
        if (progress) { lastProgress = now; }
        return true;
    }

    private static double Damage(RouteRecord route) =>
        route.BlockedDoor is { } door ? -door.Item.Condition - door.Stuck :
        route.BlockedWall is { } w ? w.Damage :
        -route.BlockedExterior!.Value.Health;

    private static bool Compatible(RepairTool tool, RouteRecord route) =>
        tool.Item is { Removed:false, Condition: > 0 } && tool.Item.HasTag(CuttingEquipment) &&
        tool.AutoActivateOnUse && !tool.DisallowUsingByCharacters &&
        (route.BlockedExterior != null ? tool.LevelWallFixAmount < 0 :
            route.BlockedWall?.Barrier is Structure ? tool.StructureFixAmount < 0 : tool.HitItems);

    private static bool Ready(RepairTool tool, Character actor, RouteRecord route) =>
        Compatible(tool,route) && tool.HasRequiredContainedItems(actor,false) &&
        tool.Item.OwnInventory?.AllItems.Any(i => i.HasTag(WeldingFuel)) != true;

    internal static bool Spare(bool loose,bool equipped,bool oxygen,bool welding,float condition) =>
        loose && !equipped && oxygen && !welding && condition > 0;

    internal static T? Load<T>(IEnumerable<T> spares,Func<T,bool> insert,Func<bool> ready,Action<T> restore) where T : class
    {
        foreach (var spare in spares)
        {
            if (!insert(spare)) continue;
            if (ready()) return spare;
            restore(spare);
        }
        return null;
    }

    private static RepairTool? Select(Character actor, RouteRecord route)
    {
        var inventory = actor.Inventory;
        var cutters = inventory.FindAllItems(i => i.GetComponent<RepairTool>() is { } t &&
            Compatible(t,route),recursive:true);
        foreach (var item in cutters)
        {
            var tool = item.GetComponent<RepairTool>();
            if (Ready(tool,actor,route)) { return tool; }
        }
        // Only use a loose spare, never remove the supply of worn equipment.
        var spares = inventory.AllItems.Where(i => Spare(i.ParentInventory == inventory,actor.HasEquippedItem(i),
            i.HasTag(Tags.OxygenSource),i.HasTag(WeldingFuel),i.Condition)).ToArray();
        if (spares.Length == 0) { return null; }
        foreach (var item in cutters)
        {
            if (item.OwnInventory is not { } slots || slots.AllItems.Any(i => i.Condition > 0)) { continue; }
            var tool = item.GetComponent<RepairTool>();
            if (Load(spares, spare => spare.ParentInventory == inventory && slots.TryPutItem(spare,0,true,false,actor),
                () => Ready(tool,actor,route), spare => inventory.TryPutItem(spare,actor)) != null) return tool;
        }
        return null;
    }

    // A cutter can affect several bodies in one tick. Restrict only the
    // synchronized crew operation to its obstacle, leaving other uses alone.
    [ThreadStatic] private static (RepairTool Tool,Character User,RouteRecord Route)? current;

    [HarmonyPatch(typeof(RepairTool),"FixBody")]
    private static class ObstacleHit
    {
        static bool Prefix(RepairTool __instance, Character user, Body targetBody)
        {
            if (current is not { } operation || operation.Tool != __instance || operation.User != user)
            { return true; }
            var route = operation.Route;
            if (route.BlockedWall is { } w) { return targetBody.UserData == w.Barrier; }
            if (route.BlockedExterior is { } exterior) { return targetBody == exterior.Body; }
            return targetBody.UserData == route.BlockedDoor!.Item;
        }
    }
}
