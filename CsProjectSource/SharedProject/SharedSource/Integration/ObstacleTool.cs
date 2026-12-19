using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Extensions;
using Barotrauma.Items.Components;
using Barotrauma.Networking;
using FarseerPhysics;
using FarseerPhysics.Dynamics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// The crew must carry a working tool or weapon. Keep the game's equip, aiming,
// component requirements, hit detection and OnUse effects in the loop.
internal sealed class ObstacleTool
{
    private const double NoProgressTimeout = 4;
    private static readonly Identifier CuttingEquipment = "cuttingequipment".ToIdentifier();
    private static readonly Identifier WeldingFuel = "weldingtoolfuel".ToIdentifier();
    private Choice? selected;
    private double lastUpdate = -1;
    internal bool Working { get; private set; }
    private Vector2? workPosition;
    private double nextScan;

    internal bool HasReach(Character actor, RouteRecord route) => selected?.Reaches(actor,route) == true;

    // Select before stopping. A projected approach node is a place to walk
    // towards, not the range of the equipment carried by this character.
    internal bool? InPosition(Character actor, RouteRecord route, bool arrived)
    {
        if (pending != null || selected is { Component:Throwable } thrown && !actor.HasItem(thrown.Component.Item))
        { return true; }
        if (selected == null && !arrived && Timing.TotalTimeUnpaused < nextScan) { return null; }
        if (selected is not { } pick || !pick.Ready(actor) || !pick.Safe(actor,route))
        {
            selected = Select(actor,route);
            nextScan = Timing.TotalTimeUnpaused + 0.25;
            stalled = 0;
        }
        // A short tool can still be out of range at the last legal node.
        // Try another without restarting the obstacle's budget.
        while (arrived && selected is { } choice && !choice.Reaches(actor,route))
        {
            ineffective.Add(choice.Component);
            selected = Select(actor,route);
            stalled = 0;
        }
        return selected?.Reaches(actor,route);
    }

    internal void HoldPosition(IndoorsSteeringManager steering, AIObjectiveGoTo move, ExteriorApproach obstacle)
    {
        // Keep a stable working distance from the surface even while the
        // path is being refreshed. Use normal swimming to counter drift.
        var actor = steering.character;
        var away = actor.WorldPosition - obstacle.Contact;
        if (away.LengthSquared() < 1) { return; }
        if (workPosition == null)
        { workPosition = actor.WorldPosition; }
        var correction = (workPosition.Value-actor.WorldPosition)*0.026f -
            actor.AnimController.Collider.LinearVelocity * 0.4f;
        if (correction.LengthSquared() > 1) { correction.Normalize(); }
        steering.SteeringManual((float)Timing.Step,correction);
        // The periodic scooter check would otherwise stow the active cutter.
        move.checkScooterTimer = Math.Max(move.checkScooterTimer,0.2f);
    }

    private readonly HashSet<ItemComponent> ineffective = [];
    private double? previousDamage;
    private double stalled;
    private Item? pending;
    private double pendingUntil;

    internal bool Operate(Character actor, RouteRecord route, double now, out bool progress)
    {
        Working = progress = false;
        if (lastUpdate == now) { return true; }
        lastUpdate = now;
        // Melee impacts and projectiles can arrive between steering ticks.
        double before = Damage(route);
        progress = before > previousDamage;
        previousDamage = before;
        if (progress) { stalled = 0; }
        if (pending != null)
        {
            if (!progress && !pending.Removed && pending.Condition > 0 && now < pendingUntil)
            { Working = true; return true; }
            pending = null;
        }

        if (selected is { } old && stalled >= Math.Max(NoProgressTimeout,old.Cycle + 2))
        {
            ineffective.Add(old.Component);
            selected = null;
            stalled = 0;
        }
        if (selected is { Component:Throwable } thrown && !actor.HasItem(thrown.Component.Item))
        {
            pending = thrown.Component.Item;
            pendingUntil = now + 6;
            selected = null;
            return true;
        }
        if (selected is not { } existing || !existing.Ready(actor) || !existing.Safe(actor,route))
        {
            selected = Select(actor,route);
            if (selected == null) { return false; }
            stalled = 0;
        }
        var pick = selected.Value;
        if (!pick.Reaches(actor,route)) { return true; }
        var item = pick.Component.Item;
        if (!actor.HeldItems.Contains(item))
        {
            var hands = item.AllowedSlots.Where(s => (s & (InvSlotType.RightHand | InvSlotType.LeftHand)) != 0);
            if (!actor.Inventory.TryPutItem(item,actor,hands) || !actor.HeldItems.Contains(item))
            {
                ineffective.Add(pick.Component);
                selected = null;
                return true;
            }
        }

        var aim = Target(route) - actor.AnimController.AimSourceWorldPos;
        if (pick.Component is Throwable grenade)
        {
            if (!ThrowDirection(Target(route)-actor.WorldPosition,grenade.ThrowForce,out aim)) { return false; }
            actor.CursorPosition = actor.Position + aim;
        }
        if (aim.LengthSquared() < 1) { return false; }
        var dir = Vector2.Normalize(aim);
        if (pick.Component is not Throwable) { actor.CursorPosition = actor.AnimController.AimSourcePos + dir * 250; }
        actor.SetInput(InputType.Aim,false,true);
        if (actor.AnimController.InWater)
        {
            actor.AnimController.Collider.SmoothRotate(MathUtils.VectorToAngle(dir*actor.AnimController.Dir),5);
        }
        stalled += Timing.Step;
        Working = true;
        switch (pick.Component)
        {
            case Throwable:
                actor.SetInput(InputType.Shoot,false,true);
                break;
            case MeleeWeapon melee:
                if (!melee.Hitting)
                {
                    item.UseItemComponent(melee,(float)Timing.Step,actor);
                    if (melee.Hitting) { swings.AddOrUpdate(melee,new(actor,route)); }
                }
                break;
            case RangedWeapon gun:
                if (Aligned(0.99f) && item.UseItemComponent(gun,(float)Timing.Step,actor) && pick.Blast > 0)
                {
                    pending = pick.Ammo;
                    pendingUntil = now + 6;
                }
                break;
            case RepairTool tool:
                if (!Aligned(0.85f)) { return true; }
                var previous = current;
                try
                {
                    current = (tool,actor,route);
                    item.UseItemComponent(tool,(float)Timing.Step,actor);
                }
                finally { current = previous; }
                break;
        }
        previousDamage = Damage(route);
        if (previousDamage > before) { progress = true; stalled = 0; }
        return true;

        bool Aligned(float dot) => item.body != null &&
            Vector2.Dot(VectorExtensions.Forward(item.body.TransformedRotation),dir) >= dot;
    }

    private static Vector2 Target(RouteRecord route) => route.BlockedDoor?.Item.WorldPosition ??
        (route.BlockedWall is { } wall ? wall.LocalPoint + wall.Barrier.Submarine.Position :
            route.BlockedExterior!.Value.Contact);

    private static double Damage(RouteRecord route) =>
        route.BlockedDoor is { } door ? -door.Item.Condition - door.Stuck :
        route.BlockedWall is { } w ? w.Damage :
        -route.BlockedExterior!.Value.Health;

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

    internal enum Tier { Contact, Ranged, Explosive }
    internal static Tier Priority(bool ranged, bool explosive) =>
        explosive ? Tier.Explosive : ranged ? Tier.Ranged : Tier.Contact;

    internal static float ProjectileRange(bool hitscan,float scanRange,float impulse,float lifetime)
        => hitscan ? Math.Clamp(scanRange,0,Projectile.HitScanAbsoluteMaxRange) :
           impulse <= 0 ? 0 : lifetime <= 0 ? float.PositiveInfinity :
           ConvertUnits.ToDisplayUnits(Math.Min(impulse,NetConfig.MaxPhysicsBodyVelocity * 0.95f) * lifetime);

    // Throwable.Update launches with three times ThrowForce in simulation
    // units. Use the low arc and reject unreachable targets before release.
    private static bool ThrowDirection(Vector2 offset,float force,out Vector2 aim) =>
        ThrowDirection(offset,force,-GameMain.World.Gravity.Y,out aim);

    internal static bool ThrowDirection(Vector2 offset,float force,float gravity,out Vector2 aim)
    {
        aim = default;
        var delta = ConvertUnits.ToSimUnits(offset);
        float speed2 = 9 * force * force;
        float term = speed2 - gravity * delta.Y;
        float determinant = term * term - gravity * gravity * delta.LengthSquared();
        if (force <= 0 || term <= 0 || determinant < 0) { return false; }
        float time2 = 2 * delta.LengthSquared() / (term + MathF.Sqrt(determinant));
        aim = ConvertUnits.ToDisplayUnits(delta + Vector2.UnitY * (gravity * time2 / 2));
        return aim.Y >= 0;
    }

    private readonly record struct Choice(ItemComponent Component, Tier Tier, Item? Ammo, float Blast, bool Unseals)
    {
        internal float Range => Component switch
        {
            MeleeWeapon m => m.Range,
            RepairTool t => t.Range,
            RangedWeapon r when Ammo?.GetComponent<Projectile>() is { } p =>
                ProjectileRange(p.Hitscan,p.HitScanMaxRange,p.LaunchImpulse+r.LaunchImpulse,p.DeactivationTime),
            _ => 0
        };

        internal bool Reaches(Character actor,RouteRecord route)
        {
            var target = Target(route);
            if (Component is Throwable grenade)
            { return ThrowDirection(target-actor.WorldPosition,grenade.ThrowForce,out _); }
            var from = actor.AnimController.AimSourceWorldPos;
            if (Component is MeleeWeapon melee)
            {
                if (route.BlockedWall != null && !actor.AnimController.InWater)
                {
                    // A swing must bring the actual weapon body into contact.
                    float extent = ConvertUnits.ToDisplayUnits(melee.Item.body.GetMaxExtent());
                    if (Math.Abs(target.X-actor.WorldPosition.X) > extent) { return false; }
                }
                from = actor.WorldPosition;
            }
            else if (actor.HeldItems.Contains(Component.Item))
            {
                var muzzle = Component.Item.WorldPosition + (Component is RepairTool tool
                    ? tool.TransformedBarrelPos : ConvertUnits.ToDisplayUnits(((RangedWeapon)Component).TransformedBarrelPos));
                if (Vector2.DistanceSquared(muzzle,target) < Vector2.DistanceSquared(from,target)) { from = muzzle; }
            }
            return Range > 0 && Vector2.DistanceSquared(from,target) <= Range * Range;
        }

        internal float Cycle => Component switch
        {
            MeleeWeapon m => m.Reload,
            RangedWeapon r => Math.Max(r.Reload,r.ReloadNoSkill),
            _ => 0
        };

        internal bool Ready(Character actor) =>
            Component.Item is { Removed:false, Condition: > 0 } item && actor.HasItem(item) &&
            Component.HasRequiredContainedItems(actor,false) &&
            (Component is not RangedWeapon gun || gun.FindProjectile()?.Item == Ammo && Ammo is { Condition: > 0 }) &&
            (Component is not RepairTool || !item.HasTag(CuttingEquipment) ||
                item.OwnInventory?.AllItems.Any(i => i.HasTag(WeldingFuel)) != true);

        internal bool Safe(Character actor,RouteRecord route)
        {
            if (Tier == Tier.Contact) { return true; }
            var from = actor.AnimController.AimSourceWorldPos;
            var to = Target(route);
            if (Blast > 0 && (actor.AnimController.InWater && Component is Throwable ||
                Vector2.Distance(actor.WorldPosition,to) <= Blast + 80)) { return false; }
            foreach (var c in Character.CharacterList)
            {
                if (c == actor || c.Removed || c.IsDead) { continue; }
                if (Blast > 0 && Vector2.Distance(c.WorldPosition,to) <= Blast + 80 ||
                    Vector2.DistanceSquared(c.WorldPosition,MeshMath.Closest(from,to,c.WorldPosition)) < 48*48)
                { return false; }
            }
            return true;
        }
    }

    private static bool Damages(Attack? attack,RouteRecord route)
        => attack != null && (route.BlockedExterior != null ? attack.LevelWallDamage > 0 :
            route.BlockedWall?.Barrier is Structure ? attack.StructureDamage > 0 : attack.ItemDamage > 0);

    private static bool Decreases(RepairTool tool, Identifier property)
    {
        foreach (var effect in tool.GetAllStatusEffects())
        {
            if (effect.Type is not (ActionType.OnSuccess or ActionType.OnUse) ||
                !effect.TargetTypes.HasFlag(StatusEffect.TargetType.UseTarget)) { continue; }
            foreach (var (name,value) in effect.PropertyEffects)
            {
                if (name == property && value is (< 0f or < 0))
                { return true; }
            }
        }
        return false;
    }

    private static Choice? Evaluate(ItemComponent component,RouteRecord route)
    {
        if (component.Item is not { Removed:false, Condition: > 0, body:not null } item ||
            !component.AutoActivateOnUse || !component.CharacterUsable && component is not (RepairTool or Throwable)) { return null; }
        var target = route.BlockedDoor?.Item ?? route.BlockedWall?.Barrier as Item;
        if (component is RepairTool tool)
        {
            if (tool.DisallowUsingByCharacters) { return null; }
            bool unseal = route.BlockedDoor is { IsStuck:true } && Decreases(tool,"stuck".ToIdentifier());
            bool canWork = route.BlockedExterior != null ? tool.LevelWallFixAmount < 0 :
                route.BlockedWall?.Barrier is Structure ? tool.StructureFixAmount < 0 :
                tool.HitItems && target?.Prefab.DamagedByRepairTools == true &&
                    (unseal || Decreases(tool,"condition".ToIdentifier()));
            return canWork ? new(component,Tier.Contact,null,0,unseal) : null;
        }

        Projectile? projectile = (component as RangedWeapon)?.FindProjectile();
        if (component is RangedWeapon && projectile == null) { return null; }
        var attack = component is MeleeWeapon melee ? melee.Attack : projectile?.Attack;
        var effects = (projectile?.Item ?? item).GetComponents<ItemComponent>()
            .SelectMany(c => c.GetAllStatusEffects()).Concat(attack?.StatusEffects ?? []);
        float blast = 0;
        bool explosiveDamage = false;
        foreach (var effect in effects)
        foreach (var explosion in effect.Explosions)
        {
            blast = Math.Max(blast,explosion.Attack.Range);
            explosiveDamage |= Damages(explosion.Attack,route) && target?.Prefab.DamagedByExplosions != false;
        }
        bool direct = Damages(attack,route) && component switch
        {
            MeleeWeapon m => !m.HitOnlyCharacters && target?.Prefab.DamagedByMeleeWeapons != false,
            RangedWeapon => target?.Prefab.DamagedByProjectiles != false,
            _ => false
        };
        if (!direct && !explosiveDamage) { return null; }
        var tier = Priority(projectile != null,blast > 0);
        return new(component,tier,projectile?.Item,blast,false);
    }

    private Choice? Select(Character actor, RouteRecord route)
    {
        var inventory = actor.Inventory;
        var items = inventory.FindAllItems(i => i.Condition > 0 && i.body != null,recursive:true);
        Choice? best = null;
        foreach (var item in items)
        foreach (var component in item.GetComponents<ItemComponent>())
        {
            if (component is not (RepairTool or MeleeWeapon or RangedWeapon or Throwable) ||
                ineffective.Contains(component) || Evaluate(component,route) is not { } choice ||
                component is MeleeWeapon melee && route.BlockedDoor is { IsHorizontal:true } hatch &&
                !actor.AnimController.InWater && Math.Abs(actor.WorldPosition.Y-hatch.Item.WorldPosition.Y) >
                    melee.Range + hatch.Item.Rect.Height / 2f ||
                best is { } prior && (prior.Tier < choice.Tier || prior.Tier == choice.Tier && !choice.Unseals) ||
                !choice.Safe(actor,route)) { continue; }
            if (!choice.Ready(actor))
            {
                if (component is not RepairTool || !item.HasTag(CuttingEquipment) ||
                    item.OwnInventory is not { } slots || slots.AllItems.Any(i => i.Condition > 0)) { continue; }
                // Only use a loose spare, never the supply of worn equipment.
                var spares = inventory.AllItems.Where(i => Spare(i.ParentInventory == inventory,actor.HasEquippedItem(i),
                    i.HasTag(Tags.OxygenSource),i.HasTag(WeldingFuel),i.Condition)).ToArray();
                if (Load(spares, spare => spare.ParentInventory == inventory && slots.TryPutItem(spare,0,true,false,actor),
                    () => choice.Ready(actor), spare => inventory.TryPutItem(spare,actor)) == null) { continue; }
            }
            best = choice;
            if (choice.Unseals) { break; }
        }
        return best;
    }

    private sealed record Swing(Character Actor,RouteRecord Route);
    private static readonly ConditionalWeakTable<MeleeWeapon,Swing> swings = new();

    [HarmonyPatch(typeof(MeleeWeapon),"OnCollision")]
    private static class SwingHit
    {
        static bool Prefix(MeleeWeapon __instance,Fixture __1, ref bool __result)
        {
            if (!NavigationSettings.Crew || !swings.TryGetValue(__instance,out var swing) || swing.Actor != __instance.User ||
                Matches(swing.Route,__1.Body)) { return true; }
            __result = false;
            return false;
        }
    }

    [HarmonyPatch(typeof(MeleeWeapon),"RestoreCollision")]
    private static class SwingEnd
    {
        static void Postfix(MeleeWeapon __instance)
        {
            if (NavigationSettings.Crew) { swings.Remove(__instance); }
        }
    }

    private static bool Matches(RouteRecord route,Body body) => route.BlockedWall is { } wall
        ? body.UserData == wall.Barrier : route.BlockedExterior is { } exterior
            ? body == exterior.Body : body.UserData == route.BlockedDoor!.Item;

    // A cutter can affect several bodies in one tick. Restrict only the
    // synchronized crew operation to its obstacle, leaving other uses alone.
    [ThreadStatic] private static (RepairTool Tool,Character User,RouteRecord Route)? current;

    [HarmonyPatch(typeof(RepairTool),"FixBody")]
    private static class ObstacleHit
    {
        static bool Prefix(RepairTool __instance, Character user, Body targetBody)
        {
            if (!NavigationSettings.Crew || current is not { } operation || operation.Tool != __instance || operation.User != user)
            { return true; }
            return Matches(operation.Route,targetBody);
        }
    }
}
