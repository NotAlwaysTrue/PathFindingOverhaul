# Campaign saves and uninstalling

PathFinding Overhaul keeps the submarine's original waypoints and links in the game. NavMesh routes use temporary points that have no entity IDs and are never saved. A submarine with a working vanilla waypoint graph keeps that graph when you save with the mod enabled.

## Temporary tunnel waypoints

In 1.1.9, temporary outdoor waypoints use the generated tunnel cells at their world position. At a shared junction the closest tunnel path wins. A point outside all tunnel cells can have a null `Tunnel`, even when a tunnel runs nearby.

When an event requests a specific tunnel, the projected point must still lie in that tunnel. A shared cell can satisfy the request. If projection moves a blocked node outside the tunnel, the search tries the next candidate and can return no waypoint. This affects event spawns, monster offsets and the cave teleport fallback. Saved waypoint links are unchanged.

## Saves made with earlier releases

1. Back up the campaign and keep the original submarine package installed.
2. Load the campaign with the updated mod enabled. In multiplayer, the server handles recovery.
3. Check the console for a recovery message and let the campaign save before removing the mod. Restart the game with the mod disabled.

Barotrauma may warn that the enabled content packages have changed. Check for other missing packages before continuing.

Earlier releases could remove every untagged path point from a boat. When the campaign lists this mod and those points are absent, recovery looks for one installed submarine with the same name. The hulls, gaps, structures and surviving markers must match. Recovery remaps the original links, gaps and ladders to the saved boat's IDs. It skips an ambiguous or mismatched boat and preserves its saved data. It cannot reconstruct a custom route that is missing from both the campaign and the installed design.

## Regression check

Use a campaign copy. Save with the mod enabled, reload and save again, then restart without the mod. Confirm that vanilla crew can navigate between rooms and that the campaign saves again. Compare waypoint positions, spawn types, tags, directed links, gap references and ladder references against the original design. Compare references by their destinations because Barotrauma can renumber entities when loading a submarine.
