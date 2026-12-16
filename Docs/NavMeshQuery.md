# NavMeshQuery API

Reference the assembly for your platform and build target. The Windows Release build produces separate [client](../bin/Windows/Client/PathFindingOverhaulClient.dll) and [server](../bin/Windows/Server/PathFindingOverhaulServer.dll) assemblies. Both expose the [public API](../CsProjectSource/SharedProject/SharedSource/API/Query/NavMeshQuery.cs) in the `PathFindingOverhaul` namespace. Positions are `Microsoft.Xna.Framework.Vector2` values in world display units, with positive Y pointing up.

## Submit a batch

Enable the mod and let it prepare the navigation mesh for the round or editor test. Open a session when the round starts and wait for one full game update before submitting queries. You can submit from any thread. Always await the result asynchronously. Blocking the simulation thread with `Wait()`, `Result`, or `GetAwaiter().GetResult()` can prevent the frame from completing.

```csharp
using Microsoft.Xna.Framework;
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

Results follow the input order. Check `Success` before reading `Point`, `Cost`, `Path`, or `Faces`. Each `NavPathNode.Interaction` specifies where and how to interact, the object ID, and the passage ID. The caller performs the action.

Use the returned `RoundId`, `SubmitFrame`, and `SnapshotFrame` to check freshness. You can record `NavMeshQuery.CurrentRoundId` and `NavMeshQuery.CurrentFrame` before submission, but another thread may advance the frame between those reads and submission. A failed query with no bound snapshot has `SnapshotFrame` set to zero.

Disposing the last session stops pending queries. Round end, content reload, and plugin unload invalidate existing sessions. Open a new session for the next round. To cancel only your own requests, pass a cancellation token.

## Load the API from another plugin

The game loads mods in separate `AssemblyLoadContext` instances. If a direct reference causes a `FileNotFoundException`, register a `Resolving` handler on your plugin's load context before calling any method that uses PathFindingOverhaul types. Return the already loaded assembly only when the requested name matches `PathFindingOverhaulClient` or `PathFindingOverhaulServer` for your target. A private copy would have independent static state.

Keep value types from this API out of instance fields on the entry class until resolution is available. Construct query parameters in a method called after registration. Unregister the handler on unload.

## Choose a query

All methods below accept two optional trailing arguments, `NavQueryOptions? options` and `CancellationToken cancellationToken`.

| Method | Behavior |
| --- | --- |
| `ProjectPointAsync(profile, point, radius)` | Returns the projected `Point` and the distance to it in `Cost`. The default radius is 256. |
| `CanTraverseAsync(profile, start, end)` | Tests a straight segment. Both endpoints must lie on traversable faces. Only interactions along the segment are allowed. |
| `IsReachableAsync`, `GetPathCostAsync`, `FindPathAsync` | Each takes `profile, start, end` and uses projected endpoints. Path cost is the length of the polyline. Use `FindPathAsync` for the full path. |
| `QueryLocalMeshAsync(profile, center, radius, maxFaces)` | Returns world-space triangles, tags, face and owner IDs, and outgoing edges in `Faces`. The face limit defaults to 512. Check `Truncated` for omitted faces. Edges can lead outside the result set. |
| `QueryBatchAsync(requests, options, cancellationToken)` | Copies requests on submission and returns one status per request. An empty batch returns an empty array. Set `NavQueryRequest.Radius` to control endpoint projection. |

Local mesh queries evaluate posture and clearance at each face center and test outgoing edges from that center toward the destination. Use a path or segment query to test a specific starting point. Check combined tags with bitwise operations. Face IDs last only as long as the baked geometry in the current round. Temporary water surfaces have negative IDs. Include the round in any cache keyed by face ID.

Character queries project onto the nearest traversable face. At equal distance, a room takes priority, followed by vessel exteriors (`Exterior`), moving terrain (`Terrain`), and open water (`Sea`). Overlapping exteriors use the same vessel order as the internal AI when it has no preferred vessel. All three outdoor layers have a null `HullId`. Only `Exterior` carries a `SubmarineId` outdoors. Vessel queries use the world mesh, and local mesh queries can return multiple overlapping faces.

## Configure a profile

- **Character size.** Supply positive `Width` and `Height`. Optional `GroundedSize` and `SwimSize` override the base dimensions. `GroundCenterHeight` measures the distance from the supporting surface to the center. Zero uses the baked height. Crouching requires `CanWalk`, `CanCrouch`, and `CrouchSize`. You can also set `CrouchCenterHeight`.
- **Abilities.** All abilities default to off. Doors, buttons, controllers, and ladders require a positive `InteractionRange`, `CanInteract`, and the corresponding ability. `Species` controls selective collisions. Custom items can allow multiple species by adding one `navspecies:<name>` tag per species. Untagged items impose no additional species restriction.
- **Doors.** Passable open or broken doors require no action. Manual operation requires an integrated button that toggles the door on click. Remote operation requires a verifiable direct connection from a controller output to `toggle` or `set_state`. The query checks output values, power, and state. Controllers tagged `button` or with `button` in their identifier count as buttons. Recheck complex wiring, credentials, equipment, and mission requirements before acting. The query does not simulate these conditions.
- **Vessels.** `NavBounds(left, bottom, right, top)` uses signed offsets from the origin. Virtual vessels use `DockedBounds` when supplied and otherwise use `Bounds`. Setting `VesselId` selects the actual docked bounds for that frame and excludes vessels in the same group. An unknown ID returns `InvalidInput`. `SafetyMargin` expands all four sides. A feasible route still requires steering, inertia prediction, and live action checks.

## Sessions and scheduling

The first caller can pass `new NavQuerySettings(Workers: 4, QueueCapacity: 256, MaxRetainedFrames: 16, ChunkSize: 16)` to `OpenSession`. The default `Workers` value of zero selects the processor count minus two, with a minimum of one worker. Other sessions can omit settings or supply identical values. Conflicting settings throw `InvalidOperationException`.

`LowLatency` is the default mode and returns `QueueFull` when the batch queue is full. `Throughput` waits asynchronously for capacity while keeping the original frame. Both modes return `QueueFull` immediately if retaining a new frame would exceed the separate frame limit. Limit the number of batches in flight if you need to query more frames.

`Timeout` includes time spent waiting for the frame and the queue. `MaxExpansions` applies to each query. Zero disables the corresponding limit.

| Status | Meaning |
| --- | --- |
| `Success` | The query succeeded. |
| `NotReady` | No active session or usable snapshot is available. |
| `InvalidInput`, `NoProjection`, `Unreachable` | The input is invalid, no valid projection is nearby, or no route exists, respectively. |
| `Cancelled`, `RoundEnded` | The caller cancelled the request, or the round or last session ended. |
| `QueueFull`, `BudgetExceeded` | The queue or frame limit prevented submission, or the query exceeded its time or expansion budget. |
| `InternalError` | An unexpected error occurred during computation. |

`NavMeshQuery.Statistics.QueueDepth` counts batches occupying capacity, including those in progress or awaiting frame publication. Throughput and mean latency accumulate over the session. `WorkerAllocatedBytes` counts worker allocations. `SnapshotBytes` estimates the size of shared geometry and dynamic data. Measure the initial static index build separately.
