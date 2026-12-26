#if DEBUG
using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Reflection probes depend on the declaring type and parameter list.
[HarmonyPatch(typeof(PathFinder), "FindPath", typeof(PathNode), typeof(PathNode), typeof(Func<PathNode, bool>), typeof(string), typeof(float), typeof(float))]
internal static class LegacySearch
{
    internal static long Calls;
    static void Prefix() => Calls++;
}

public sealed partial class PathFindingOverhaul
{
    static partial void ResetDebugProbes() => LegacySearch.Calls = 0;
}

internal sealed partial class NavigationWorld
{
    internal AgentShape? CrewCrouchShape => CrewShape.Crouching();
    private long nextReachRevision;

    internal sealed partial class ReachMap
    {
        internal long Revision;
    }

    partial void AssignProbeRevision(ReachMap map) => map.Revision = ++nextReachRevision;

    // Keep the original two-argument entry point for docking probes.
    private Dictionary<Gap, PassageAnchor> PassageAnchors(Region room, AgentShape _) => GetPassageAnchors(room);

    partial void UpdateProbeReachability(Region mesh, AgentShape shape)
    {
        if (level != null && !frozen)
        {
            var reach = Reachability(shape);
            if (mesh.ReachabilityVersion != reach.Revision)
            {
                foreach (var island in mesh.Islands)
                {
                    island.Reachable = ReachedFromStart(island, reach);
                }
                mesh.ReachabilityVersion = reach.Revision;
            }
        }
    }

    static partial void RecordProbeReachability(List<Region> regions, ReachMap map)
    {
        foreach (var region in regions)
        {
            foreach (var island in region.Islands)
            {
                island.Reachable |= map.Known.GetValueOrDefault(island);
            }
            region.ReachabilityVersion = map.Revision;
        }
    }
}

internal sealed partial class FaceIsland
{
    internal bool Reachable;
}

internal sealed partial class Region
{
    // Only the diagnostic probes inspect the union of baked profiles.
    internal long ReachabilityVersion = -1;
    internal List<Face> Faces => ReachabilityVersion < 0 ? RawFaces :
        Islands.Where(i => i.Reachable).SelectMany(i => i.Faces).ToList();

    // The reflection probes can also request the filtered mesh.
    internal (Face? Face, Vector2 Point) Project(Vector2 world, float maxDistance, Func<Face, Vector2, bool>? allowed = null,
        Func<Vector2, float>? preference = null, bool raw = true)
    {
        var p = ToLocal(world);
        var faces = RawFaces;
        if (!raw && ReachabilityVersion >= 0)
        {
            if (RawFaces.Any(f => !f.Island.Reachable && Vector2.DistanceSquared(p, f.Closest(p)) < 0.001f))
            { return (null, default); }
            faces = Faces;
        }
        return ProjectCore(p, maxDistance, preference, allowed, faces);
    }
}

internal sealed partial class ExteriorObstacles
{
    internal static bool Blocked(Vector2 a, Vector2 b, AgentShape shape, Submarine? ignore = null)
        => OceanBlocked(a, b, shape, ignore, null);

    // The diagnostic probe requests every collision interval along the segment.
    internal static bool SegmentBlocked(RegionKey key, Vector2 a, Vector2 b, AgentShape shape,
        Submarine? ignore = null, List<(float Start, float End)>? spans = null)
        => TestSegment(key, a, b, shape, ignore, spans);
}
#endif
