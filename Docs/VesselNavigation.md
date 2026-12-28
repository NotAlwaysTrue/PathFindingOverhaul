# Vessel navigation queries

Reference the matching PathFindingOverhaulClient or PathFindingOverhaulServer assembly in a C# mod. Call `PathFindingOverhaul.VesselNavigation` from the game thread during a running level. The API operates on the local simulation. It does not synchronize results, register a pilot or write signals to a steering terminal. A mod that drives a vessel should make its control decisions in single-player or on the server.

Positions use world display units. Velocity uses display units per second, acceleration uses display units per second squared and the prediction horizon uses seconds. Convert the game's physics velocities with `FarseerPhysics.ConvertUnits.ToDisplayUnits`. The steering terminal's two percentage inputs have different semantics. Keep the conversion in your controller.

## Example

```csharp
using Barotrauma;
using Microsoft.Xna.Framework;
using PathFindingOverhaul;

static Vector2? Suggest(Submarine boat, Vector2 destination)
{
    var route = VesselNavigation.FindRoute(boat, destination);
    if (route.Status != VesselQueryStatus.Success) { return null; }
    foreach (Vector2 waypoint in route.Points)
    {
        Vector2 delta = waypoint - boat.WorldPosition;
        if (delta.LengthSquared() < 25) { continue; }
        var desired = Vector2.Normalize(delta) * 150;
        var result = VesselNavigation.QueryAvoidance(boat, desired,
            new VesselAvoidanceOptions(Horizon: 3, MaxSpeed: 200,
                MaxAcceleration: 80, Margin: 20));
        return result.Status == VesselQueryStatus.Success ? result.Velocity : null;
    }
    return Vector2.Zero;
}
```

Cache the route between steering updates. A route request consumes the same frame budget as an internal query. A fresh route can move its endpoints onto the navigable surface. Check the final waypoint against your own destination tolerance. The route cost uses the game's path scoring convention and is not an ETA.

## Contracts

- `FindRoute(vessel, destinationWorld)` returns a read-only snapshot of world positions, status and cost. A failed request returns an empty list and infinite cost.
- `CheckTraversal(vessel, fromWorld, toWorld)` returns a `VesselQueryStatus`. Only `Unreachable` describes a blocked segment. Retry `BudgetExceeded` on another tick.
- `CanTraverse(vessel, fromWorld, toWorld)` checks a straight segment using the current docked envelope and navigation geometry. False can also mean that the query was unavailable. It does not predict future movement.
- `QueryAvoidance(vessel, preferredVelocity, options)` predicts motion over six substeps with bounded acceleration. It checks the desired velocity first, then braking, coasting and sampled headings. The result is a suggested physical velocity. `TimeToCollision` and `Blocker` describe the initial request. Infinity means no predicted collision within the horizon. A level fixture may have no entity to return.

The predictor sweeps each docked member's convex fixture outlines in relative linear motion using the separating axis theorem. Bounding boxes reject distant pairs. Circular fixtures use circumscribed polygons. A positive margin can be conservative at corners. The forecast assumes fixed orientation and cannot account for future input changes, current changes or arbitrary custom contact callbacks. Recheck regularly.

| Status | Handling |
| --- | --- |
| Success | Consume the result. |
| NotReady | Wait for the level, simulation thread and navigation meshes. |
| WrongThread | Schedule on the game thread. |
| InvalidInput | Check removed vessels, finite coordinates, positive speed and horizon, nonnegative acceleration and margin. |
| BudgetExceeded | Defer the query until another tick. |
| Unreachable | No navigable route was found. |
| NoFeasibleVelocity | No sampled velocity met the constraints. The returned current velocity has no clearance guarantee. |

The stock autopilot remains in charge unless another mod takes control independently. See [VesselNavigation.cs](../CsProjectSource/SharedProject/SharedSource/API/VesselNavigation.cs) for the API definitions. For asynchronous route queries, see [NavMeshQuery](NavMeshQuery.md).
