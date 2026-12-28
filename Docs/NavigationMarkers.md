# Navigation debugging

Use `Show NavMesh` in the submarine editor or test mode to display the navigation mesh. In single-player, enable `debugai` to see the planned routes of visible AI characters and active autopilots.

## Console commands

| Command | Effect |
| --- | --- |
| `navmesh invalid` | Toggle rejected indoor supports and gap labels on the visible mesh. Off by default. |
| `navmesh select` | Select the character or steering terminal closest to the cursor within selection range. |
| `navmesh <ID>` | Select a character, steering terminal, or submarine by entity ID. |
| `navmesh clear` | Clear the current selection. |
| `navmesh cost flood` | Blue immersion and breathing risk. |
| `navmesh cost combat` | Purple threats perceived by the selected crew member. |
| `navmesh cost fire` | Orange-red fire exposure. |
| `navmesh cost pressure` | Dark red pressure risk after depth protection. |
| `navmesh cost total` | Combined risk in green through red, the default view. |
| `navmesh cost off` | Hide the environmental grid. |
| `navmeshstats` | Show performance statistics and the number of mesh builds. |

In multiplayer, only the server owner and clients with the `ManageSettings` permission can select a target. The server sends each client debug snapshots for their selected target only.

## Reading the overlay

**Dynamic costs.** Select an AI crew member to see a 15 by 9 grid of local samples, spaced 60 display units apart. Transparent cells have zero sampled risk. The selected route lists estimated remaining travel, interaction and four exposure costs. The sum differs from the game's accumulated path score. Environmental risk can favor a detour but never closes a passage. Doors and other traversal checks still apply.

**Swimming.** White and green vectors show the requested and adjusted velocities. The light green polygon approximates feasible velocities. Cyan outlines mark candidate positions and a filled cyan square marks the assigned slot. Yellow markers show nearby dynamic constraints. Static boundaries contribute to the feasible polygon. Selected multiplayer diagnostics come from the authoritative simulation.

**Performance.** The `navmeshstats` command reports P95 time per environment refresh, evaluated exposure edge, movement solve and formation refresh. The combined local figure sums the measured work for each active simulation tick. It also reports review and replan counts. The last 512 observations feed each timing window.

**Cold starts.** The original path P95 includes level generation. The additional counters separate the two phases by mesh state at the start of each query.

| Field | Meaning |
| --- | --- |
| Background warmup | Starts when round loading or an editor test begins. A worker prepares navigation methods and exercises geometry and collections on private data. |
| Character profiles and indexes | Preparation time for initial Hull snapshots, standing and crouching profiles, docking access, external openings and reusable buffers. |
| Warmup wait | Time spent at the end of preparation waiting for unfinished compilation. The round preparation figure includes this wait and index preparation. |
| Before mesh ready | Count and peak for searches made before the mesh is frozen, including requests during level generation. |
| Ready | Count, rolling P95 and peak after the mesh is frozen. |
| First crew | Duration of the first ready query for a human AI, or pending until such a request occurs. |
| Timed navigation peak | Highest time spent in the measured navigation sections of a simulation update. It can include multiple queries. |
| Queries beyond frame limit | Searches started after the first four in a simulation tick. Synchronous callers still receive a full result. When time remains, one queued crew search can proceed even if synchronous calls consumed the quota. During sustained contention, up to three emergency turns precede an ordinary turn. Optional reviews cannot claim this slot. |
| Repeated resets delayed | Requests to rebuild a cleared route that waited for the existing 0.25-second retry window. Each delay counts once, even if the same bot waits several ticks. |
| Wiring scans saved | Repeated circuit traversals avoided within one movement step. Button access checks and route penalties still run. |

Peak and count fields reset with the round. Background warmup runs once per loaded assembly on runtimes with a JIT compiler. It may overlap loading. Its duration cannot be added to round preparation to calculate total latency. A partial warmup leaves any remaining compilation to normal execution.

**Frozen mesh.** During play, changes to water, combat, fire and pressure affect searches without rebuilding triangles. A submerged platform can connect previously baked landing points within one Hull. These temporary swim links require sufficient water and clearance. A repaired breach or disconnected docking port also loses its temporary links. Removing a vessel or terrain body releases its own mesh entries and contacts. The cumulative build count does not decrease on removal.

**Heatmap.** Each color represents a marker type. By default, the overlay uses the dimensions of a crew member. Select a living AI character to use that character's dimensions and door access permissions. Inside the submarine, the overlay samples where the character can stand or crouch. Swimming markers follow the water level. The heatmap is a visual aid, and its cell size determines how precisely it shows boundaries.

**Connections.** Green lines show connections through Gaps. Vertical arrows indicate which directions a character can travel.

**AI routes.** A white square marks the current waypoint. Arrows along the route show the direction of travel. Select a target to see its AI objective, active subtask, route status, and up to four upcoming changes in action. A number after an action is the entity ID of the object the AI plans to interact with. Each route snapshot contains up to 96 upcoming waypoints.

## Adding custom markers

Reference `PathFindingOverhaulClient.dll` in your client project and implement `INavigationMarker`. This example changes the color and legend label for indoor walking cells only.

```csharp
using Microsoft.Xna.Framework;
using PathFindingOverhaul;

public sealed class DeckMarker : INavigationMarker
{
    public string Label => "Deck";
    public Color Color => new(234, 255, 66);

    public bool Matches(in NavigationSample sample) =>
        sample.Layer == NavigationLayer.Mesh && sample.Mark == NavigationMark.Walk;
}
```

Register the marker on the game's main thread during initialization. Save the handle returned by `var token = NavigationMarkers.Register(new DeckMarker());` and call `token.Dispose();` when unloading. If multiple rules match, the most recently registered rule takes precedence. After changing a rule or its appearance, call `NavigationMarkers.Invalidate();` to refresh the legend and cached data.

### Matching samples

Use the fields of `NavigationSample` to match a built-in marker type, position, or entity without changing the pathfinding enums or network packets.

- `Layer` distinguishes mesh cells, connections, and planned routes.
- `Mark` gives the primary display category. For mesh cells, `Tags` also exposes all applicable `NavTag` flags at the sampled height and waterline. Connection and route samples have `Tags == NavTag.None`.
- Indoor samples can combine `Walk`, `Climb`, `Swim`, `Floor`, `Platform` and `Stairs`. A flooded platform retains its support tags. To match it, use `sample.Tags.HasFlag(NavTag.Swim | NavTag.Platform)`.
- Open water samples carry `Swim` and one frame tag. `Sea` identifies an ocean tile, `Exterior` a submarine shell and `Terrain` a moving terrain shell. Overlapping frames supply separate samples so the tags follow the moving object.
- Shell samples can also carry `Walk` with any combination of `Floor`, `Platform` and `Stairs`, plus `Climb` on a ladder. The shared shell uses the crew standing height. For example, `sample.Tags.HasFlag(NavTag.Exterior | NavTag.Platform)` selects exposed platform bands. Swimming remains available across these bands and the primary marker remains `Exterior`.
- `WorldPosition` gives the sample's world coordinates. Indoor mesh samples include `Hull`. Route samples include `TargetId` and, when applicable, `InteractionId`. For Gap connections, `InteractionId` identifies the Gap.
- `RequiresCrouch` and `OneWay` are independent flags. For example, a character may need to crouch while opening a door.

The game can call `Matches` many times per frame. Keep it fast and avoid registering or unregistering rules or starting pathfinding queries inside it.


### Diagnosing an indoor mesh

Enable the mesh display and zoom in before using `navmesh invalid`. Red lines show the nominal center of the discarded walking band. The number after # identifies its support. **Buried** marks a physical edge inside another solid. **Occluded** means a solid interrupts the space between the floor and the center. **Clearance** indicates insufficient room for the profile. **Isolated** marks a disconnected island. A crouch-only strip stays pink.

For gaps, **Impassable** identifies an intentional barrier with the gap and door IDs. **No support** means there is no adjoining walking or swimming band. **No link** means there is no usable connection after the other checks. Toggle the command again to drop the diagnostic overlay. This display does not enable movement through a barrier.
