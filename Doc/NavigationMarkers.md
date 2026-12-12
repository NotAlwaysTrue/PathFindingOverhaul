# Navigation debugging

Use `Show NavMesh` in the submarine editor or test mode to display the navigation mesh. In single-player, enable `debugai` to see the planned routes of visible AI characters and active autopilots.

## Console commands

| Command | Effect |
| --- | --- |
| `navmesh select` | Select the character or steering terminal closest to the cursor within selection range. |
| `navmesh <ID>` | Select a character, steering terminal, or submarine by entity ID. |
| `navmesh clear` | Clear the current selection. |
| `navmeshstats` | Show performance statistics and the number of mesh builds. |

In multiplayer, only the server owner and clients with the `ManageSettings` permission can select a target. The server sends each client debug snapshots for their selected target only.

## Reading the overlay

**Heatmap.** Each color represents a marker type. By default, the overlay uses the dimensions of a crew member. Select a living AI character to use that character's dimensions and door access permissions. Inside the submarine, the overlay samples where the character can stand or crouch. Swimming markers follow the water level. The heatmap is a visual aid, and its cell size determines how precisely it shows boundaries.

**Connections.** Green lines show connections through Gaps. Vertical arrows indicate which directions a character can travel.

**AI routes.** A white square marks the current waypoint. Arrows along the route show the direction of travel. Select a target to see its AI objective, active subtask, route status, and up to four upcoming changes in action. A number after an action is the entity ID of the object the AI plans to interact with. Each route snapshot contains up to 96 upcoming waypoints.

## Adding custom markers

Reference `PathFindingReworkClient.dll` in your client project and implement `INavigationMarker`. This example changes the color and legend label for indoor walking cells only.

```csharp
using Microsoft.Xna.Framework;
using PathFindingRework;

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
- `WorldPosition` gives the sample's world coordinates. Indoor mesh samples include `Hull`. Route samples include `TargetId` and, when applicable, `InteractionId`. For Gap connections, `InteractionId` identifies the Gap.
- `RequiresCrouch` and `OneWay` are independent flags. For example, a character may need to crouch while opening a door.

The game can call `Matches` many times per frame. Keep it fast and avoid registering or unregistering rules or starting pathfinding queries inside it.
