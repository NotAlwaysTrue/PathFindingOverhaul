# NavMeshQuery API

Use the [NuGet reference package](../NuGet/README.md) or reference the matching client or server assembly from a local build. Both expose the [public API](../CsProjectSource/SharedProject/SharedSource/API/Query/NavMeshQuery.cs) in the `PathFindingOverhaul` namespace. Positions are `System.Numerics.Vector2` values in world display units, with positive Y pointing up.

## Migrating to API 3

Use PathFindingOverhaul.ReferenceAssemblies `3.0.0-preview.2` with the PFO 2.2.0 runtime and Core 3.0.0-preview.2. Check the full API version with `NavMeshQuery.ApiVersion`. Recompile both hosts. The runtime reports `NavMeshQuery.ApiMajor == 3`. The segment constraints contract stays at V1. Existing PFOS version 1 snapshots remain readable. Recapture live geometry to obtain platform IDs for older drop links. Never keep handles across a mod upgrade.

### Update result handling

1. Preserve `RequestId` when correlating batch and incremental results, including early failures. `SearchHandle.RequestId` identifies a continuation.
2. Check `RouteValidation.Status` before `Valid`. A successful validation call can still report an invalid path. On `NotReady`, hold position and retry on a later frame. Do not repair from a missing snapshot. A missing snapshot returns `SafeThrough = cursor - 1`, `RepairKind.Failed` with the relevant result status, or one `Unknown` estimate per input. Handle cancellation and round changes separately.
3. `NavQuerySession.Ready` becomes false when docking invalidates the published frame. A new submission can still race a frame change. Already admitted queries retain their submission frame. `ExportSnapshotAsync` still throws when no snapshot can be exported.
4. A successful `FindPath` may now end at a door approach as well as a destructive work point. Always check `IsPartial`. The wait option defaults to false. Ordinary costs and reachability describe complete routes.

```csharp
var input = new NavQueryRequest(NavQueryKind.FindPath, crew, start, goal)
{
    RequestId = 42, KeepRoute = true, AllowDoorWait = true
};
var result = await NavMeshQuery.QueryAsync(input, cancellationToken: ct);
using var route = result.Route;
if (!result.Success || route == null) return;
// Use the live position and the same profile and permissions for validation.
var check = await NavMeshQuery.ValidateRouteAsync(route, cursor,
    input with { Start = currentPosition }, ct);
if (check.Status == NavQueryStatus.NotReady) return; // retry on a later frame
if (check.Status != NavQueryStatus.Success || !check.Valid) return;
if (result.RequiresDoorWait)
{
    var door = result.Path[^1].Interaction!.Value.PassageId;
    // Follow the safe approach, wait for this door, then query on a newer frame.
    return;
}
if (result.DestructionTarget != null) return; // separate tool policy
// Follow the validated prefix. Retain ownership if execution spans frames.
```

### Waiting for a door

Only humanoid FindPath requests can set `AllowDoorWait`. A reachable near-side point at a closed door without recognized controls can produce a final `NavOperation.WaitForDoor`. ObjectId and PassageId both identify the door item. The interaction position is the waiting point. Its cost covers the approach. A complete route has priority. A wait can take precedence over destructive work and never grants permission to cross or cut. Unknown wiring can fail to open. Recheck the actual opening, try a new path after it opens, or exclude that passage after a bounded wait. An estimate for this approach reports `Unknown` with `RemainingUnknown` and no work point.

### Platform and creature changes

- Set `NavQueryProfile.MaxSafeDrop` in display units and optionally `MaxSafePlatformDrop` for a one-way landing. The latter defaults to the former. Null leaves the height unrestricted. A finite nonnegative limit rejects higher drops unless `AllowForcedDrops` is true. High drops into water remain blocked.
- Route search tries paths without platform drops first, then ordinary drops, then permitted forced drops. All passes consume one search budget, including incremental slices. A repair with an old drop or waiting point runs a fresh search. Direct traversal and local mesh queries report eligible edges without the route preference.
- On a platform landing node check `DropPlatformId` and `ForcedDrop`. Recheck the actual departure support, speed and landing clearance before ignoring platforms. Restore collision as the feet clear the departure. A generic `Drop` action can lack a platform ID. Use `SnapshotBuilder.PlatformDrop` for a directed offline link.
- Set `CanDescendShaft` only for a walking `Creature` that can fall down an open ladder shaft. This grants no ladder interaction or ascent. The caller must select an appropriate creature and task.
- For game-thread vessel checks, `VesselNavigation.CheckTraversal` distinguishes a blocked segment from a busy or unavailable query. The bool wrapper remains available.

## Core and game assemblies

Recompile consumers with the matching package. The game assembly supplies sessions and capture. PathFindingOverhaul.Core supplies query types and the same solver for offline use. Query vectors now use System.Numerics. Convert game coordinates explicitly with new Vector2(p.X, p.Y). Never load a second Core into a consumer plugin.

For offline use, reference PathFindingOverhaul.Core.csproj directly. See [the runnable sample](../Examples/Offline/Program.cs). SnapshotBuilder uses zero-based triangle indices for links, stable face IDs for output and display units for positions. SnapshotWriter and SnapshotReader use the PFOS envelope with a version, length and SHA-256. Apply a SnapshotDelta to produce a new version sharing geometry. Rebuild after structural changes or changes to world-space objects that cannot be expressed as a delta.

Use KeepRoute on FindPath when subsequent validation or repair is needed. Retain the route and execution cursor. ValidateRoute starts at the current actor position and checks the remaining path. Stop before FirstInvalid. RepairRoute may return a reused path, a reconnected suffix, a full replacement or failure. Dispose replaced or discarded handles. Estimate distinguishes complete travel from the first work point. After clearing, submit a new request from the actual position.

BeginSearchAsync returns a result and an optional search. On InProgress call ContinueSearchAsync on that search with a positive slice budget. Resume serially. The total expansion limit covers all slices. Dispose paused work on cancellation. Never reuse work after a round change. QueueTimeout, BudgetExceeded and Expired are transient outcomes. Keep RequestId, RoundId, SubmitFrame and SnapshotFrame with diagnostics.

## Submit a batch

Enable the mod and let it prepare the navigation mesh for the round or editor test. Open a session when the round starts and wait for one full game update before submitting queries. You can submit from any thread. Always await the result asynchronously. Blocking the simulation thread with `Wait()`, `Result`, or `GetAwaiter().GetResult()` can prevent the frame from completing.

```csharp
using System.Threading;
using System.Threading.Tasks;
using System.Numerics;
using PathFindingOverhaul;

// Keep this session for the round and call session.Dispose() at the end.
NavQuerySession session = NavMeshQuery.OpenSession();

async Task<NavQueryResult[]> Sample(Vector2 a, Vector2 b, Vector2 sea, CancellationToken ct)
{
    var crew = new NavQueryProfile(NavQueryType.Humanoid) {
        Width = 32, Height = 100, GroundCenterHeight = 110,
        CanWalk = true, CanSwim = true, CanInteract = true, CanClimb = true,
        CanOpenDoors = true, CanUseButtons = true, CanUseControllers = true,
        InteractionRange = 120, Species = "human"
    };
    var fish = new NavQueryProfile(NavQueryType.Creature) {
        Width = 32, Height = 24, CanSwim = true, Species = "fish"
    };
    var vessel = new NavQueryProfile(NavQueryType.Vessel) {
        Bounds = new(-600, -200, 900, 250), SafetyMargin = 20
    };
    return await NavMeshQuery.QueryBatchAsync(new NavQueryRequest[] {
        new(NavQueryKind.FindPath, crew, a, b),
        new(NavQueryKind.IsReachable, fish, sea, sea + new Vector2(100, 0)),
        new(NavQueryKind.FindPath, vessel, sea, sea + new Vector2(500, 0))
    }, new NavQueryOptions(NavQueryMode.Throughput), ct);
}
```

Results follow the input order. Check `Success` before reading `Point`, `Cost`, `Path`, or `Faces`. For every path, also check `IsPartial` before treating success as arrival. Each `NavPathNode.Interaction` specifies where and how to interact, the object ID, and the passage ID. The caller performs the action.

Use the returned `RoundId`, `SubmitFrame`, and `SnapshotFrame` to check freshness. You can record `NavMeshQuery.CurrentRoundId` and `NavMeshQuery.CurrentFrame` before submission, but another thread may advance the frame between those reads and submission. A failed query with no bound snapshot has `SnapshotFrame` set to zero.

Disposing the last session stops pending queries. Round end, content reload, and plugin unload invalidate existing sessions. Open a new session for the next round. To cancel only your own requests, pass a cancellation token.

## Load the API from another plugin

The game loads mods in separate `AssemblyLoadContext` instances. If a direct reference causes a `FileNotFoundException`, register a `Resolving` handler on your plugin's load context before calling any method that uses PathFindingOverhaul types. Return the already loaded assembly only when the requested name matches `PathFindingOverhaulClient` or `PathFindingOverhaulServer` for your target or `PathFindingOverhaul.Core` from the same plugin. A private copy would have independent static state.

Keep value types from this API out of instance fields on the entry class until resolution is available. Construct query parameters in a method called after registration. Unregister the handler on unload.

## Choose a query

All methods below accept two optional trailing arguments, `NavQueryOptions? options` and `CancellationToken cancellationToken`.

| Method | Behavior |
| --- | --- |
| `ProjectPointAsync(profile, point, radius)` | Returns the projected `Point` and the distance to it in `Cost`. The default radius is 256. |
| `CanTraverseAsync(profile, start, end)` | Tests a straight segment with a fixed endpoint tolerance of 0.05 display units. Only interactions along the segment are allowed. |
| `IsReachableAsync`, `GetPathCostAsync`, `FindPathAsync` | Each takes `profile, start, end` and uses projected endpoints. Path cost is the length of the polyline. Use `FindPathAsync` for the full path. |
| `QueryLocalMeshAsync(profile, center, radius, maxFaces)` | Returns world-space triangles, tags, face and owner IDs, and outgoing edges in `Faces`. The face limit defaults to 512. Check `Truncated` for omitted faces. Edges can lead outside the result set. |
| `QueryAsync(request, options, cancellationToken)` | Submits one fully configured `NavQueryRequest`. Uses the same validation, scheduling and snapshot rules as a batch entry. |
| `QueryBatchAsync(requests, options, cancellationToken)` | Copies requests on submission and returns one status per request. An empty batch returns an empty array. |

Local mesh queries evaluate posture and clearance at each face center and test outgoing edges from that center toward the destination. Use a path or segment query to test a specific starting point. Check combined tags with bitwise operations. Face IDs last only as long as the baked geometry in the current round. Temporary water surfaces have negative IDs. Include the round in any cache keyed by face ID.

## Endpoint projection

Character queries choose the nearest traversable face that fits the profile. Distance takes priority. An exact open-water match wins over a more distant submarine exterior. When distances tie, the following order applies.

| Priority | Surface | How to recognize it on a path node or local face |
| --- | --- | --- |
| 1 | Room, including a flooded room | `HullId` has a value. |
| 2 | Submarine exterior | `NavTag.Exterior` and a `SubmarineId`. |
| 3 | Moving terrain | `NavTag.Terrain`. Both owner IDs are null. |
| 4 | Open water | `NavTag.Sea`. Both owner IDs are null. |

Overlapping exteriors follow the same vessel order as the built-in AI when it has no preferred vessel. All outdoor layers have a null `HullId`. Vessel profiles use the world mesh. `QueryLocalMeshAsync` can return several overlapping faces, so its first result does not identify the projected face.

`ProjectPointAsync(profile, point, radius: 0)` tests exact placement. A valid point on rotated terrain retains its original coordinates and costs zero. A blocked point with no valid match returns `NoProjection`. For `FindPath`, `IsReachable` and `GetPathCost`, set `Radius` on a request to change the default of 256 for both endpoints.

```csharp
// With an active session, require both endpoints to fit at their supplied positions.
static async Task<NavQueryResult> FindExactPath(
    NavQueryProfile profile, Vector2 start, Vector2 end, CancellationToken ct)
{
    var request = new NavQueryRequest(NavQueryKind.FindPath, profile, start, end, Radius: 0);
    return await NavMeshQuery.QueryAsync(request, cancellationToken: ct);
}
```

On success, inspect `result.Path[0]` and `result.Path[^1]` for the two owners. For example, `(result.Path[^1].Tags & NavTag.Exterior) != 0` identifies a destination on a submarine exterior even when the node also has `Swim`. `ProjectPointAsync` returns only the projected position and distance as its payload.

**Obstacle clearance.** A clear projection also requires room for the profile. Fixed ice and destructible level objects can block a route without adding a `Terrain` face. For level objects, the snapshot skips sensors and fixtures that do not collide with characters. Circular obstacles use a circumscribed 16-sided polygon, so a narrow gap can fail clearance near a corner. Selective colliders use the item's position and rotation at round setup.

**Walking on items.** Indoor routes can follow exposed top edges of horizontal doors, static item bodies and selective colliders. A fixture must carry the profile's species in the current snapshot. Opening a hatch removes its support when its collision body switches off. A separate platform can still carry the walker. Drainage ducts retain their collision bodies while open.

Use `FindPathAsync` for a walk across uneven surfaces. A closed hatch can sit slightly below the adjoining deck, so a straight `CanTraverseAsync` query at deck height can miss its walking band. Query again after a state change reaches a new snapshot.

## Docking passages

Both vessels need prepared interior meshes and docking entrances. Locking their ports connects those entrances at runtime. If the connection changes between updates, a new query can return `NotReady` until the next snapshot. In this case `SubmitFrame` identifies the last published frame and `SnapshotFrame` is zero. Submit again after the next update with current world positions. Previously submitted requests keep their original frame.

On a docking route, follow the `Door` interactions in order. Two closed hatches can require two operations before the `Dock` node. The second approach point lies in the passage and moves with the receiving vessel. If the departure hatch is open, the character can also operate the receiving hatch from the source room when the controls are accessible there.

A traversable local mesh edge exposes only the first required interaction. A blocked edge has no interaction. Use `FindPathAsync` for the full sequence. If a hatch is inaccessible, a profile that can swim may still find an outside route.

### Passage IDs and stacked doors

Set `request.ExcludedPassages` to avoid multiple passages with the entire actor footprint for this request. Use the door item ID for a door and the gap ID for a bare opening. This applies to open doors too. For docking edges, `PassageId` identifies the departure side and `ArrivalPassageId` identifies the receiving side. Either ID blocks the crossing. The local mesh retains the edge with `Traversable = false`. Projection is unaffected.

Vertically adjacent openings between the same two rooms can provide combined clearance. The crossing stays within its original gap. The path lists the required controls in order and can use a common button once for several doors. A shared toggle with conflicting door states can prevent passage. Check the actual opening before walking through it and query again if the state changes.

## Retained routes and live movement

For a retained humanoid route, pass the current world position in `Start` to validation and repair. Use the optional `NavQueryRequest.GroundedHullId`. Set it to the current hull ID only after stable contact with a dry, level deck. Leave it null in water, in transit through a dock, during a fall, on stairs or on a ladder. It does not affect endpoint projection or ordinary searches.

A height change to a mapped room outside the route can invalidate the current step in either direction. If the actor has passed the last stair node and a continuous walk to the outgoing point is available, validation also rejects the old cursor. Stop at `SafeThrough` and repair from the actual position. Repair can return a full replacement. Never skip interactions on the old route. If control changes, discard the old handle and pending results even when the position barely changes.

At a gated exterior crossing the search and validation sweep the room geometry and check terrain and other vessels. Only the connected vessel's exterior approximation is exempt along the crossing. The live controller still owns door operation, local avoidance, movement and arrival. Confirm entry into the destination room before reporting arrival at a point near a landing.

## Retained path segments in 2.1.0

`NavMeshQuery.SegmentConstraintsVersion` is 1. Request a humanoid path with `KeepRoute`. The returned `RouteHandle.SegmentConstraints` is immutable. An empty array provides no permission. Otherwise element i describes the incoming edge to Path[i]. Element zero has no incoming edge. Use only the exact flags `NavSegmentFlags.Ladder | NavSegmentFlags.PauseCandidate` with a matching live LadderId. PauseFrom and PauseTo are open, normalized limits along that edge in travel order. Adjacent interior edges can share one safe climb interval. Interaction, gate, transition and forced movement prohibit a stop.

Check `RouteValidation.SegmentConstraintsValid` on the current snapshot as well as the ordinary safe prefix. A change of ladder or landing can invalidate a pause without making the remaining path unreachable. Replace the array with that of the returned handle on every repair. Discard it on loss of the route, session or snapshot validity. Recheck occupancy, physical clearance, stationarity and the selected ladder in the consumer. These fields do not issue input or change steering. See [the offline example](../Examples/Offline/Program.cs).

## Configure a profile

- **Character size.** Supply positive `Width` and `Height`. Optional `GroundedSize` and `SwimSize` override the base dimensions. `GroundCenterHeight` measures the distance from the supporting surface to the center. Zero uses the baked height. Crouching requires `CanWalk`, `CanCrouch`, and `CrouchSize`. You can also set `CrouchCenterHeight`.
- **Abilities.** All abilities default to off. Doors, buttons, controllers, and ladders require a positive `InteractionRange`, `CanInteract`, and the corresponding ability. `Species` controls selective collisions. Custom items can allow multiple species by adding one `navspecies:<name>` tag per species. Untagged items impose no additional species restriction.
- **Doors.** Passable open or broken doors require no action. Manual operation requires an integrated button that toggles the door on click. Remote operation requires a verifiable direct connection from a controller output to `toggle` or `set_state`. The query checks output values, power, and state. Controllers tagged `button` or with `button` in their identifier count as buttons. Recheck complex wiring, credentials, equipment, and mission requirements before acting. The query does not simulate these conditions.
- **Vessels.** `NavBounds(left, bottom, right, top)` uses signed offsets from the origin. Virtual vessels use `DockedBounds` when supplied and otherwise use `Bounds`. Setting `VesselId` selects the actual docked bounds for that frame and excludes vessels in the same group. An unknown ID returns `InvalidInput`. `SafetyMargin` expands all four sides. A feasible route still requires steering, inertia prediction, and live action checks.

## Destructive paths

Use matching 3.0.0-preview.2 assemblies for destructive requests.

Destruction defaults to `NavDestruction.None`. Only humanoid `FindPath` requests can opt in. Other kinds or profile types with nonzero flags return `InvalidInput`. The profile needs `CanInteract` for a destructive approach. Set only the flags that the actor's tools and your policy permit.

```csharp
var request = new NavQueryRequest(NavQueryKind.FindPath, crew, start, goal)
{
    AllowedDestruction = NavDestruction.Door | NavDestruction.Wall,
    ExcludedPassages = [deniedDoorId, secondDoorId]
};
NavQueryResult result = await NavMeshQuery.QueryAsync(request, cancellationToken: ct);
if (!result.Success) { return; }
if (result.DestructionTarget is { } target)
{
    // Follow result.Path to result.Point. Recheck target.Kind, EntityId,
    // Section and AimPoint against the live world before using a tool.
    // Submit a fresh query after the change reaches a new snapshot.
    return;
}
// A complete route to the projected goal is available.
```

| Flag | Candidate and returned identity |
| --- | --- |
| `Door` | A fully closed, damageable door with a usable opening. `EntityId` is the door item ID. The final node has `NavAction.BreakDoor`. |
| `Wall` | An intact structural wall section. `EntityId` is the structure ID and `Section` is its zero-based index. |
| `Item` | A blocking item whose collider disables on break or whose broken effect removes it. `EntityId` is the item ID. |
| `LevelWall`, `LevelObject` | Destructible terrain or a damageable level object on a swimming segment. Both IDs are null. Reacquire the target at `AimPoint`. |

Combine flags with bitwise OR or use `All`. Ordinary routes take priority. During the search, PFO records reachable approaches to breakable doors toward the goal. It never expands a hypothetical crossing through a closed door. For stacked openings the path includes the ordinary controls before the first required cut.

If no complete route or door approach is available, the indoor fallback checks the first collider on the line between projected endpoints on the same submarine. If the center clears a hole but the character's body clips its edge, the query can target a neighboring section of the same wall. Only the route to the near side is required. A wall followed by a jammed door can therefore produce a wall approach, then a door approach on a fresh query. A later obstacle may be indestructible. The swimming fallback still requires that removing one terrain body would clear the direct segment. These checks can miss indirect approaches and do not optimize damage or tool use.

A destructive approach has `IsPartial = true` and exactly one `DestructionTarget`. `Point`, `Path` and `Cost` cover only the approach. `AimPoint` is a world display position. Cutting may take multiple sections or attempts. Recheck tool compatibility, supplies, line of sight, permissions and the live obstacle before acting. The API never deals damage or reserves a target. A later snapshot may still require another operation. Ordinary reachability, costs and mesh edges describe the current geometry. `NavAction.Breach` still means crossing an existing opening.

## Crew obstacle clearing

The settings below govern built-in crew behavior. External callers choose their own allowed targets on each request. If an automatic door opens or an obstacle disappears, submit a new query after the change reaches a later snapshot.

The built-in crew AI can wait for a door, recheck the route and use carried equipment when no route is available. Tools and melee weapons share first priority, followed by loaded ranged weapons and finally explosives. Crew prefer removing a weld when possible. Range depends on the selected equipment and ammunition. Crew check the line of fire and avoid using explosives when someone is within the estimated blast area. Shots and blasts can still damage the crew's own submarine and consume supplies. These settings require **NavMesh Pathfinding** and **Crew AI Improvements**. They take effect at round start. In multiplayer the server owner or a client with `ManageSettings` can change them in the lobby.

| Setting | Default | Effect |
| --- | --- | --- |
| Crew Can Break Doors and Walls (`PathFindingRework.ClearObstacles`) | On | Allows bots to clear blocking doors, walls, ice and destructible objects. |
| Maximum Obstacle Breaking Time (`PathFindingRework.ObstacleBreakSeconds`) | 60 seconds | Accepts 1–60 seconds of active work per obstacle and task. Aiming, swinging and reloading count. Travel, door waiting and path refreshes are excluded. Switching equipment or widening the same breach shares the remaining time. |

## Sessions and scheduling

The first caller can pass `new NavQuerySettings(Workers: 4, QueueCapacity: 256, MaxRetainedFrames: 16, ChunkSize: 16)` to `OpenSession`. The default `Workers` value of zero selects the processor count minus two, with a minimum of one worker. Other sessions can omit settings or supply identical values. Conflicting settings throw `InvalidOperationException`.

`LowLatency` is the default mode and returns `QueueFull` when the batch queue is full. `Throughput` waits asynchronously for capacity while keeping the original frame. Both modes return `QueueFull` immediately if retaining a new frame would exceed the separate frame limit. Limit the number of batches in flight if you need to query more frames.

`Timeout` includes time spent waiting for the frame and the queue. `MaxExpansions` applies to each query, including all fallback attempts. Zero disables the corresponding limit. A budget failure returns `BudgetExceeded` without a partial route. Public queries remain bound to a single snapshot and do not resume on a later game frame.

| Status | Meaning |
| --- | --- |
| `Success` | The query succeeded. |
| `NotReady` | No active session or usable snapshot is available. |
| `InvalidInput`, `NoProjection`, `Unreachable` | The input is invalid, no valid projection is nearby, or no route exists, respectively. |
| `Cancelled`, `RoundEnded` | The caller cancelled the request, or the round or last session ended. |
| `InProgress`, `Busy`, `Expired`, `ResourceLimit` | Continue the returned search, serialize calls, restart expired work, or reduce retained work. |
| `QueueTimeout` | The queue deadline elapsed. |
| `QueueFull`, `BudgetExceeded` | The queue or frame limit prevented submission, or the query exceeded its time or expansion budget. |
| `InternalError` | An unexpected error occurred during computation. |

`NavMeshQuery.Statistics.QueueDepth` counts batches occupying capacity, including those in progress or awaiting frame publication. Throughput and mean latency accumulate over the session. `WorkerAllocatedBytes` counts worker allocations. `SnapshotBytes` estimates the size of shared geometry and dynamic data. Measure the initial static index build separately.
