using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[HarmonyPatch(typeof(Steering), nameof(Steering.CanSeePosition))]
internal static class HelmShortcut
{
    static void Postfix(Steering __instance, Vector2 worldPosition, ref bool __result)
    {
        if (__result && __instance.SteeringPath is { } path && Navigator.Routes.TryGetValue(path, out var r) &&
            r.Shape.Vessel is Submarine sub)
        { __result = NavigationWorld.Instance.SegmentFits(sub.WorldPosition, worldPosition, r.Shape); }
    }
}

[HarmonyPatch(typeof(SteeringPath), nameof(SteeringPath.CheckProgress))]
internal static class HelmCorner
{
    static void Prefix(SteeringPath __instance, Vector2 worldPosition, ref float minDistance)
    {
        if (__instance.CurrentNode is not WayPoint at || !Navigator.Routes.TryGetValue(__instance,out var route) ||
            route.Shape.Vessel == null) { return; }
        var shape = route.Shape;
        float span = Math.Max(shape.Right-shape.Left,shape.Top-shape.Bottom);
        minDistance = Math.Max(minDistance,Math.Clamp(0.65f*span,1500,3000));
        if (Vector2.DistanceSquared(worldPosition,at.WorldPosition) >= minDistance*minDistance) { return; }
        var next = __instance.NextNode ?? at;
        if (!NavigationWorld.Instance.SegmentFits(worldPosition,next.WorldPosition,shape)) { minDistance = 0; }
    }
}

[HarmonyPatch(typeof(Steering), "UpdateAutoPilot")]
internal static class AutopilotInvalidation
{
    static void Prefix(Steering __instance, float deltaTime)
    {
        if (__instance.SteeringPath is { Finished: false, Unreachable: false } p &&
            Navigator.Routes.TryGetValue(p, out var record))
        {
            if (!record.Valid(p))
            {
                if (__instance.pathFinder != null) { Navigator.Invalidated(__instance.pathFinder); }
                __instance.autopilotRecalculatePathTimer = 0;
            }
            else if (!__instance.navigateTactically && __instance.autopilotRecalculatePathTimer <= deltaTime &&
                __instance.controlledSub is Submarine sub && record.HelmIsAdvancing(p,sub))
            { __instance.autopilotRecalculatePathTimer = Steering.RecalculatePathInterval; }
        }
    }
}
