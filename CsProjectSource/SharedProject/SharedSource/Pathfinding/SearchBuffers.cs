using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Items.Components;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal static partial class Navigator
{
    internal static void PrepareSearch()
    {
        RuntimeHelpers.RunClassConstructor(typeof(QueryPolicy).TypeHandle);
        using var buffers = SearchBuffers.Rent();
        buffers.Open.EnsureCapacity(128);
        buffers.Alternatives.EnsureCapacity(64);
        buffers.Labels.EnsureCapacity(512);
        buffers.Best.EnsureCapacity(512);
        buffers.Bounds.EnsureCapacity(512);
        buffers.Visits.EnsureCapacity(512);
        buffers.Ranges.EnsureCapacity(128);
        buffers.Exits.EnsureCapacity(512);
        buffers.Clipped.EnsureCapacity(16);
        buffers.Parts.EnsureCapacity(8);
        buffers.Lines.EnsureCapacity(32);
    }

    // Exercise the closed collection types without renting or publishing a
    // buffer. Mesh preparation can be using the shared idle slot concurrently.
    internal static void PrepareSearchCollections()
    {
        var buffers = new SearchBuffers();
        for (int i = 0; i < 8; i++)
        {
            var region = new Region(new(null,i,0), default, empty:true);
            var face = new Face(region, Vector2.Zero, Vector2.UnitX, Vector2.UnitY, NavTag.Walk);
            buffers.Open.Enqueue(i, new(-i));
            buffers.Visits.Add(default);
            buffers.Bounds.Add(default);
            buffers.Exits.Add(default);
            buffers.Labels.Add((face, face.Center, null), i);
            buffers.Ranges.Add(face, default);
            buffers.Lines.Add(region, (i, 1));
            buffers.Preferred.Add(region, (face.Center, i, i));
            buffers.TowardGoal.Add(region, (region, face.Center, i));
            buffers.Labels.TryGetValue((face, face.Center, null), out _);
            buffers.Ranges.TryGetValue(face, out _);
            buffers.Lines.TryGetValue(region, out _);
            buffers.Preferred.TryGetValue(region, out _);
            buffers.TowardGoal.TryGetValue(region, out _);
        }
        while (buffers.Open.TryDequeue(out _, out _)) { }
    }

    // Even when one drop is unavoidable, prefer the ladder on other legs.
    // Compare counts before travel time, including at merged search labels.
    private readonly record struct SearchCost(float Travel, int Doors = 0, int Drops = 0) : IComparable<SearchCost>
    {
        internal static readonly SearchCost Infinity = new(float.PositiveInfinity,int.MaxValue);
        public int CompareTo(SearchCost other) =>
            Doors != other.Doors ? Doors.CompareTo(other.Doors) :
            Drops != other.Drops ? Drops.CompareTo(other.Drops) : Travel.CompareTo(other.Travel);
        public static SearchCost operator +(SearchCost cost, float travel) => new(cost.Travel + travel,cost.Doors,cost.Drops);
        public static bool operator <(SearchCost a, SearchCost b) => a.CompareTo(b) < 0;
        public static bool operator >(SearchCost a, SearchCost b) => a.CompareTo(b) > 0;
        public static bool operator <=(SearchCost a, SearchCost b) => a.CompareTo(b) <= 0;
        public static bool operator >=(SearchCost a, SearchCost b) => a.CompareTo(b) >= 0;
    }

    // Parents and crossings are indices into this search's append-only lists.
    // A cheaper label must not overwrite a parent already used by another path.
    private readonly record struct Visit(Face Face, RoutePoint Node, SearchCost G, int Parent, int Exit, Door? BlockedDoor = null);

    private readonly record struct ExitBounds(int Label, float Crossing, float Remaining,
        Door? StackBlocker, int Cuts);
    private readonly record struct ExitRange(int Start, int End, Region.ClearBox Clear);

    // A suspended steering query owns its buffers until it resumes or is discarded.
    // A nested search from a callback must never see its caller's buffers.
    private sealed partial class SearchBuffers : IDisposable
    {
        // Loading and simulation can run on different threads. Only the idle,
        // cleared buffer may transfer between them.
        private static SearchBuffers? idle;
        internal bool Suspended;
        internal bool SearchingOutside, SearchingOcean;
        internal readonly PriorityQueue<int, SearchCost> Open = new(), Alternatives = new(), Outside = new(), Ocean = new();
        internal readonly List<Visit> Visits = [];
        internal readonly List<int> Trail = [];
        internal readonly Dictionary<(Face, Vector2, Gap?), int> Labels = new();
        internal readonly List<SearchCost> Best = [];
        internal readonly List<ExitBounds> Bounds = [];
        internal readonly Dictionary<Face, ExitRange> Ranges = new();
        internal readonly List<Crossing> Exits = [], Clipped = [];
        internal readonly List<Portal> Parts = [];
        internal readonly Dictionary<Region, (int Start, int Count)> Lines = new();
        internal readonly List<Portal> Samples = [];
        internal readonly List<Portal> FunnelEdges = [];
        internal readonly List<Vector2> Corners = [];
        internal readonly HashSet<Region> RouteRegions = [];
        internal readonly HashSet<Gap> RouteGaps = [];
        private readonly Queue<Region> rooms = new();
        internal readonly Dictionary<Region,(Region Next, Vector2 Exit, float Tail)> TowardGoal = new();
        internal readonly Dictionary<Region,(Vector2 Exit, float Tail, int Index)> Preferred = new();

        // Follow the reverse index of baked entrances. This gives the detailed
        // search a chance to reach distant goals before spending its budget on
        // side rooms. A blocked portal never removes the alternate frontier.
        internal void PreferRooms(Region source, RoutePoint goal, QueryPolicy policy, AgentShape shape, bool approachBlockedDoors)
        {
            var target = goal.Region;
            if (source == target || source.HeightVariant || target.HeightVariant) { return; }
            rooms.Enqueue(target);
            TowardGoal.Add(target,(target,goal.World,0));
            const int roomLimit = 512;
            while (TowardGoal.Count <= roomLimit && rooms.TryDequeue(out var room))
            {
                if (room.IncomingFaces == null) { continue; }
                var next = TowardGoal[room];
                foreach (var face in room.IncomingFaces)
                {
                    var from = face.Region;
                    if (TowardGoal.ContainsKey(from)) { continue; }
                    if (GuideExit(face,room) is not Vector2 exit) { continue; }
                    // An arbitrary surcharge per room creates a jump at each
                    // crossing and repeatedly reopens labels behind the door.
                    TowardGoal.Add(from,(room,exit,next.Tail + policy.MinimumTravelCost(exit,next.Exit)));
                    if (from == source)
                    {
                        for (var r = source; r != target;)
                        {
                            var step = TowardGoal[r];
                            Preferred.Add(r,(step.Exit,step.Tail,Preferred.Count));
                            r = step.Next;
                        }
                        Preferred.Add(target,(goal.World,0,Preferred.Count));
                        return;
                    }
                    rooms.Enqueue(from);
                }
            }

            // This is an ordering hint only. The detailed search still tests
            // all passages, including alternative approaches to the same door.
            Vector2? GuideExit(Face face, Region room)
            {
                var from = face.Region;
                foreach (ref readonly var link in face.StaticExits.AsSpan())
                {
                    if (link.To.Region != room) { continue; }
                    // A baked shortcut may depend on a remote switch. Do not
                    // invoke custom access callbacks during the reverse walk.
                    if (!approachBlockedDoors && link.Gap is
                        { ConnectedDoor: { HasIntegratedButtons: false, CanBeTraversed: false } } gap &&
                        policy.NativeDoorAccess && !NavigationWorld.Usable(gap,policy.GapWidth,shape)) { continue; }
                    return from.ToWorld(link.Via);
                }
                // A platform drop can also appear in the incoming index, even
                // above a closed hatch. Use the same live test as expansion.
                if (from.Drops.ContainsKey(face))
                {
                    foreach (var drop in NavigationWorld.Instance.PlatformExits(face,shape))
                    {
                        if (drop.To.Region == room) { return drop.Via; }
                    }
                }
                return null;
            }
        }

        internal static SearchBuffers Rent()
        {
            return Interlocked.Exchange(ref idle, null) ?? new();
        }

        public void Dispose()
        {
            // Avoid retaining the high-water mark of unusually large ocean searches.
            if (Suspended || idle != null || Visits.Count > 16384 || Exits.Count > 16384) { return; }
            Open.Clear();
            offsets.Clear();
            gates.Clear();
            capturedExits = 0;
            Alternatives.Clear();
            Outside.Clear();
            Ocean.Clear();
            SearchingOutside = SearchingOcean = false;
            Visits.Clear();
            Trail.Clear();
            Labels.Clear();
            Best.Clear();
            Bounds.Clear();
            Ranges.Clear();
            Exits.Clear();
            Clipped.Clear();
            Parts.Clear();
            Lines.Clear();
            Samples.Clear();
            FunnelEdges.Clear();
            Corners.Clear();
            RouteRegions.Clear();
            RouteGaps.Clear();
            rooms.Clear();
            TowardGoal.Clear();
            Preferred.Clear();
            Interlocked.CompareExchange(ref idle, this, null);
        }
    }
}
