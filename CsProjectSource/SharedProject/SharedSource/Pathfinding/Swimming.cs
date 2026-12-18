using System.Runtime.CompilerServices;
using Barotrauma;
using FarseerPhysics;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static class Swimming
{
    private sealed class State
    {
        internal PathFinder Finder = new([], true);
        internal SteeringPath? Route;
        internal Vector2 Goal;
        internal int Attempt;
        internal double NextQuery;
        internal Vector2? BlockedOrigin;
        internal string Mode = "";
        internal Entity? PursuitTarget;
        internal Submarine? PursuitVessel;
        internal bool DirectPursuit;

        internal void ResetRoute()
        {
            Route = null;
            Attempt = 0;
            NextQuery = 0;
            BlockedOrigin = null;
        }
    }
    private static readonly ConditionalWeakTable<Character, State> states = new();
    internal static void Clear() => states.Clear();
    internal static SteeringPath? Current(Character c) => states.TryGetValue(c, out var s) ? s.Route : null;

    internal static bool Eligible(SteeringManager m, out EnemyAIController ai)
    {
        ai = (m.host as EnemyAIController)!;
        return NavigationSettings.Creatures && ai != null && m is not IndoorsSteeringManager && ai.Character.CurrentHull == null &&
            ai.Character.Submarine == null && ai.Character.AnimController.InWater && GameMain.NetworkMember?.IsClient != true;
    }

    // Null lets the original seek run with its unmodified aim, weight and attack pattern.
    internal static bool Reversed(Vector2 before, Vector2 after) =>
        Vector2.Dot(before,after) < -0.5f * before.Length() * after.Length();

    internal static Vector2? Guide(EnemyAIController ai, Vector2 goal, string mode)
    {
        using var timing = new SimulationTime.Section();
        var state = states.GetOrCreateValue(ai.Character);
        var origin = ai.Character.WorldPosition;
        var pursuit = mode == "Seek" && ai.State is (AIState.Attack or AIState.Aggressive)
            ? ai.SelectedAiTarget?.Entity as Entity : null;
        var boat = pursuit == null ? null : ai.wallTarget?.Structure?.Submarine ?? pursuit.Submarine;
        bool newIntent = state.Mode != mode || state.PursuitTarget != pursuit || state.PursuitVessel != boat;
        // Compare requested directions, not the first turn of a valid detour.
        if (mode == "Escape" && !newIntent)
        {
            var before = state.Goal - origin;
            var after = goal - origin;
            newIntent = Reversed(before,after);
        }
        if (newIntent)
        {
            // Discard the old heading even if this tick has no search budget left.
            state.ResetRoute();
            state.DirectPursuit = false;
            state.Mode = mode;
            state.PursuitTarget = pursuit;
            state.PursuitVessel = boat;
        }
        if (boat is { Removed: false } && NavigationWorld.Instance.Frozen &&
            !ExteriorObstacles.IsFixedScene(boat) && CanPursueDirectly(ai, boat, origin, state.DirectPursuit))
        {
            if (!state.DirectPursuit) { state.ResetRoute(); }
            state.DirectPursuit = true;
            return null;
        }
        state.DirectPursuit = false;
        float radius = Math.Max(24, ai.MinGapSize * 0.5f);
        var route = state.Route;
        bool roaming = mode == "Wander";
        bool sameGoal = roaming || Vector2.DistanceSquared(state.Goal, goal) < Math.Max(150, radius) * Math.Max(150, radius);
        bool valid = route != null && !route.Finished && !route.Unreachable && Navigator.Routes.TryGetValue(route, out var record) && record.Valid(route);
        bool changed = newIntent || !sameGoal;
        bool resume = state.BlockedOrigin is Vector2 blocked && Vector2.DistanceSquared(blocked,origin) > 4;
        if ((changed || !valid) && (resume || Timing.TotalTime >= state.NextQuery) && FrameBudget.Available)
        {
            state.BlockedOrigin = null;
            var shape = AgentShape.ForCharacter(ai);
            if (changed || state.Attempt == 0) { state.Goal = goal; state.Attempt = 0; }
            Vector2 target = state.Goal;
            string reason = mode;
            bool hullProbe = false;
            int attempts = mode == "Seek" ? 1 : 4;
            // A target on plating can be outside all rooms while the swimmer's
            // footprint still overlaps the hull. Use the actual blocking vessel.
            var room = mode == "Seek" ? Hull.FindHull(target) : null;
            if (mode == "Seek" && (room?.Submarine ?? ExteriorObstacles.BlockingVessel(target,target,shape)) is { } vessel)
            {
                // A pure swimmer cannot stand on dry walk/ladder triangles.
                // Keep valid interior entries (e.g. a flooded room), but do
                // not spend a tick trying a goal with no usable face at all.
                var world = NavigationWorld.Instance;
                bool exteriorOnly = room == null || !shape.Walk && !shape.Climb && world.Frozen &&
                    !world.Geometry(RegionKey.Room(world.RoomAt(room,target)),shape).RawFaces.Exists(f => f.Allows(shape));
                hullProbe = exteriorOnly || ai.State is AIState.Attack or AIState.Aggressive;
                // Attempt 0 is the original destination. For a pursued boat, try
                // the selected wall before the four exterior fallback positions.
                int firstSide = vessel == boat ? 2 : 1;
                if (hullProbe)
                {
                    attempts = firstSide + 4;
                    if (state.Attempt >= attempts || exteriorOnly && state.Attempt == 0) { state.Attempt = 1; }
                }
                else { state.Attempt = 0; }
                if (state.Attempt == 1 && vessel == boat)
                {
                    const float margin = 12;
                    if (ExteriorObstacles.FirstWallContact(vessel, origin, ai.attackWorldPos, shape) is Vector2 contact &&
                        Vector2.DistanceSquared(contact, origin) > margin * margin)
                    {
                        target = contact - Vector2.Normalize(contact - origin) * margin;
                        reason = "Approach wall";
                    }
                    else { state.Attempt = firstSide; }
                }
                if (state.Attempt >= firstSide)
                {
                    // Hull plating can block a target. Test one exterior contact per update.
                    var center = vessel.WorldPosition;
                    var borders = vessel.Borders;
                    float left = center.X + borders.Left - shape.Right - 12, right = center.X + borders.Right - shape.Left + 12;
                    float bottom = center.Y + borders.Y - borders.Height - shape.Top - 12, top = center.Y + borders.Y - shape.Bottom + 12;
                    Vector2[] contacts = [new(left,Math.Clamp(target.Y,bottom,top)),new(right,Math.Clamp(target.Y,bottom,top)),
                        new(Math.Clamp(target.X,left,right),bottom),new(Math.Clamp(target.X,left,right),top)];
                    // The closest side may be behind a rock or under a grounded
                    // hull. Prefer a clear approach over a shorter blocked one.
                    // The chosen contact still goes through the normal search.
                    target = contacts.OrderByDescending(p => world.SegmentFits(origin,p,shape))
                        .ThenBy(p => Vector2.DistanceSquared(p, origin)).ElementAt(state.Attempt - firstSide);
                    reason = "Approach hull";
                }
            }
            else if (mode != "Seek" && state.Attempt > 0)
            {
                float turn = state.Attempt == 1 ? 0.65f : state.Attempt == 2 ? -0.65f : 0;
                target = origin + Vector2.Transform(target - origin, Matrix.CreateRotationZ(turn)) * (state.Attempt == 3 ? 0.35f : 0.7f);
            }
            // A wander goal is a look-ahead point, not a fixed destination.
            // Shorten it only if the original point is obstructed and the
            // shorter segment has clearance for the entire swimmer.
            if (roaming && !NavigationWorld.Instance.SegmentFits(target,target,shape))
            {
                var closer = Vector2.Lerp(origin,target,0.5f);
                if (NavigationWorld.Instance.SegmentFits(origin,closer,shape)) { target = closer; }
            }
            // Probe a moving seek goal once before committing to a long detour.
            // A stable goal without alternatives gets the full search on retry.
            route = Navigator.Find(state.Finder, ConvertUnits.ToSimUnits(origin), ConvertUnits.ToSimUnits(target), null,
                ai.MinGapSize, null, null, null, 0, null, true, reason, shape,
                localSwimProbe: roaming || hullProbe || mode == "Seek" && changed);
            state.Attempt = route.Unreachable && state.Attempt + 1 < attempts ? state.Attempt + 1 : 0;
            state.NextQuery = Timing.TotalTime + (state.Attempt == 0 ? 0.35 : Timing.Step);
            // Back off when pinned or after exhausting every wander direction.
            // Movement or a change of intent immediately releases this delay.
            if (route.Unreachable && ((roaming && state.Attempt == 0) ||
                !NavigationWorld.Instance.SegmentFits(origin,origin,shape)))
            {
                state.Attempt = 0;
                state.BlockedOrigin = origin;
                state.NextQuery = Timing.TotalTime + 1;
            }
            state.Route = route;
            valid = route is { Unreachable: false };
        }
        if (!valid || route == null) { return Vector2.Zero; }
        while (route.CurrentNode is WayPoint node && Vector2.DistanceSquared(origin, node.WorldPosition) < radius * radius)
        {
            if (route.NextNode is WayPoint next && node.CurrentHull == null && next.CurrentHull == null &&
                !NavigationWorld.Instance.SegmentFits(origin, next.WorldPosition, AgentShape.ForCharacter(ai))) { break; }
            if (route.NextNode == null && mode == "Seek" && Vector2.DistanceSquared(node.WorldPosition, origin) > 4)
            { return Vector2.Normalize(node.WorldPosition - origin); }
            route.SkipToNextNode();
        }
        if (route.CurrentNode == null) { return Vector2.Zero; }
        var direction = route.CurrentNode.WorldPosition - origin;
        return direction.LengthSquared() > 0.01f ? Vector2.Normalize(direction) : Vector2.Zero;
    }

    private static bool CanPursueDirectly(EnemyAIController ai, Submarine boat, Vector2 origin, bool continuing)
    {
        // attackWorldPos already incorporates vanilla's choice of wall section.
        // The actual seek point can be offset for the attacking limb, sweep or circle.
        var aim = ai.attackWorldPos;
        float reach = Math.Max(Math.Max(200, ai.MinGapSize * 1.5f), (ai.AttackLimb?.attack?.Range ?? 0) * 1.25f);
        // Native sweep steering moves the seek point sideways every tick, even
        // when the creature has not yet selected an attack limb.
        if (ai.CurrentTargetingParams is { AttackPattern: AttackPattern.Sweep } sweep)
        { reach = Math.Max(reach, sweep.SweepDistance); }
        if (continuing) { reach *= 1.5f; }
        var delta = aim - origin;
        float distance = delta.Length();
        if (!float.IsFinite(distance)) { return false; }
        var shape = AgentShape.ForCharacter(ai);
        var end = distance > reach ? origin + delta * (reach / distance) : aim;
        var contact = ExteriorObstacles.FirstWallContact(boat, origin, end, shape);
        if (contact == null && distance > reach) { return false; }
        return ExteriorObstacles.ApproachClear(boat, origin, contact ?? aim, shape);
    }
}

[HarmonyPatch(typeof(SteeringManager), "DoSteeringSeek")]
internal static class SwimmingSeek
{
    static bool Prefix(SteeringManager __instance, Vector2 target, float weight, ref Vector2 __result)
    {
        if (!Swimming.Eligible(__instance, out var ai)) { return true; }
        if (Swimming.Guide(ai, ConvertUnits.ToDisplayUnits(target), "Seek") is not Vector2 direction) { return true; }
        __instance.lastSeekDir = direction;
        __result = direction * weight;
        return false;
    }
}

[HarmonyPatch(typeof(SteeringManager), "DoSteeringWander")]
internal static class SwimmingWander
{
    static void Postfix(SteeringManager __instance, ref Vector2 __result)
    {
        if (!Swimming.Eligible(__instance, out var ai) || __result.LengthSquared() < 0.0001f) { return; }
        float speed = __result.Length();
        var goal = ai.Character.WorldPosition + __result / speed * Math.Max(900, ai.MinGapSize * 5);
        __result = Swimming.Guide(ai, goal, "Wander").GetValueOrDefault() * speed;
    }
}

[HarmonyPatch(typeof(SteeringManager), nameof(SteeringManager.SteeringManual))]
internal static class SwimmingEscape
{
    static void Prefix(SteeringManager __instance, ref Vector2 velocity)
    {
        if (!Swimming.Eligible(__instance, out var ai) || ai.State is not (AIState.Escape or AIState.Flee or AIState.Avoid)) { return; }
        float speed = velocity.Length();
        if (speed < 0.001f) { return; }
        Vector2 goal = ai.Character.WorldPosition + velocity / speed * Math.Max(1500, ai.MinGapSize * 6);
        velocity = Swimming.Guide(ai, goal, "Escape").GetValueOrDefault() * speed;
    }
}
