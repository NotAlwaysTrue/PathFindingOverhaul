using System.Diagnostics;
using System.Reflection;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Plugins;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// No path requests, engine state or callbacks on the worker. Use only local
// collections, empty regions and integer polygons to exercise closed generic code.
internal static class NavigationCompilation
{
    internal static readonly BooleanSetting JitWarmup = new(
        (NavigationSettings.SettingPrefix + "JitWarmup").ToIdentifier(), true, "Enable JIT warmup")
    {
        ShowInUI = true,
        SyncMode = SettingSyncMode.NoSync,
        ToolTip = "Precompile pathfinding code during loading to reduce stutter on first use."
    };

    private static readonly Lazy<Task> warmup = new(() => Task.Run(Prepare));
    private static string status = "Background warmup inactive. ";
    internal static string Stats => JitWarmup.Value ? Volatile.Read(ref status) : "Background warmup disabled. ";

    internal static void Start()
    {
        if (!JitWarmup.Value) { return; }
        if (!RuntimeFeature.IsDynamicCodeCompiled)
        {
            Volatile.Write(ref status, "Background warmup unavailable on this runtime. ");
            return;
        }
        _ = warmup.Value;
    }

    // Only called at the end of loading. Repeated rounds reuse the compiled code.
    internal static double Finish()
    {
        if (!JitWarmup.Value || !warmup.IsValueCreated) { return 0; }
        long began = Stopwatch.GetTimestamp();
        warmup.Value.GetAwaiter().GetResult();
        return Stopwatch.GetElapsedTime(began).TotalMilliseconds;
    }

    private static void Prepare()
    {
        long start = Stopwatch.GetTimestamp();
        Volatile.Write(ref status, "Background warmup running. ");
        int prepared = 0, failed = 0;
        string? firstFailure = null;
        void Failed(string name, Exception e)
        {
            failed++;
            firstFailure ??= $"{name} ({e.GetType().Name})";
        }

        // GetTypes includes handwritten nested types, closures and iterators.
        // Prepare handles only, including .cctor. Do not invoke the reflected code.
        var owner = typeof(NavigationCompilation);
        string prefix = owner.Namespace + ".";
        Type?[] types;
        try { types = owner.Assembly.GetTypes(); }
        catch (ReflectionTypeLoadException e) { Failed("types",e); types = e.Types; }
        catch (Exception e) { Failed("types",e); types = []; }
        foreach (var type in types)
        {
            if (type == null || type.ContainsGenericParameters ||
                (type.Namespace != owner.Namespace && type.Namespace?.StartsWith(prefix, StringComparison.Ordinal) != true))
            { continue; }
            const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic |
                BindingFlags.Static | BindingFlags.Instance | BindingFlags.DeclaredOnly;
            try
            {
                foreach (var method in type.GetMethods(flags)) { Compile(method); }
                foreach (var ctor in type.GetConstructors(flags)) { Compile(ctor); }
            }
            catch (Exception e) { Failed(type.Name,e); }
        }

        // Generic framework code is compiled separately for each value type.
        foreach (var exercise in new Action[] { Navigator.PrepareSearchCollections, Region.PrepareObstacleCollections,
                     PrepareCollections, PrepareAvoidance, PrepareGeometry })
        {
            try { exercise(); }
            catch (Exception e) { Failed(exercise.Method.Name,e); }
        }
        string result = failed == 0 ? "complete" : $"partial, {failed} failures, first {firstFailure}";
        double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        Volatile.Write(ref status, $"Background warmup {result}, {prepared} methods in {ms:F1} ms. ");

        void Compile(MethodBase method)
        {
            try
            {
                if (method.IsAbstract || method.ContainsGenericParameters ||
                    (method.MethodImplementationFlags & MethodImplAttributes.CodeTypeMask) != MethodImplAttributes.IL ||
                    (method.Attributes & MethodAttributes.PinvokeImpl) != 0) { return; }
                RuntimeHelpers.PrepareMethod(method.MethodHandle);
                prepared++;
            }
            // Leave only this member to normal JIT if eager preparation fails.
            catch (Exception e) { Failed($"{method.DeclaringType?.Name}.{method.Name}",e); }
        }
    }

    private static void PrepareCollections()
    {
        // Reference keys share generated code with the live maps. Use plain
        // objects so hashing a key cannot call back into a game entity.
        var nodes = new Dictionary<RoutePoint, object?>();
        var doors = new Dictionary<(object, int), float?>();
        var gates = new Dictionary<object, (int, Vector2)>();
        var regions = new Dictionary<RegionKey, RegionKey>();
        var distance = new Dictionary<RegionKey, float>();
        var islands = new PriorityQueue<object, float>();
        var tiles = new PriorityQueue<RegionKey, float>();
        var points = new PriorityQueue<(object, Vector2), float>();
        var portals = new List<Portal>();
        var intervals = new List<(float, float)>();
        for (int i = 0; i < 8; i++)
        {
            var p = new Vector2(i, i);
            nodes[default(RoutePoint) with { World = p }] = null;
            doors[(nodes, i)] = i;
            gates[new object()] = (i, p);
            var key = new RegionKey(null, i, 0);
            regions[key] = default;
            distance[key] = i;
            islands.Enqueue(nodes, -i);
            tiles.Enqueue(key, -i);
            points.Enqueue((nodes, p), -i);
            portals.Add(new(p, p));
            intervals.Add((-i, i));
        }
        nodes.TryGetValue(default, out _);
        doors.TryGetValue((nodes, 0), out _);
        gates.TryGetValue(nodes, out _);
        regions.TryGetValue(default, out _);
        distance.TryGetValue(default, out _);
        while (islands.TryDequeue(out _, out _)) { }
        while (tiles.TryPeek(out _, out _)) { tiles.Dequeue(); }
        while (points.TryPeek(out _, out _)) { points.Dequeue(); }
        intervals.Sort();
        _ = portals.Where(static p => p.A.X >= 0).ToArray();
        Span<float> cuts = stackalloc float[] { 0, 1, 0.5f, 0.25f };
        cuts.Sort();

        _ = Array.Empty<RouteStep>();
        var contacts = new List<CombatCost.Contact> { default };
        contacts.RemoveAll(static _ => true);
    }

    private static void PrepareAvoidance()
    {
        var key = new object();
        var agents = new Dictionary<object, AvoidanceAgent> { [key] = default };
        var slots = new Dictionary<object, FormationSlot> { [key] = default };
        var groups = new Dictionary<FormationGroup, object> { [default] = key };
        var members = new List<AvoidanceAgent>();
        agents.TryGetValue(key, out _);
        slots.TryGetValue(key, out _);
        foreach (var agent in agents.Values) { members.Add(agent); }
        foreach (var group in groups.Values) { slots.Remove(group); }
        foreach (var group in groups) { groups.TryGetValue(group.Key, out _); }

        var buckets = new Dictionary<(int, int), List<AvoidanceAgent>> { [default] = members };
        var cells = new Dictionary<(int, int, int), object> { [default] = key };
        buckets.TryGetValue(default, out _);
        cells.TryGetValue(default, out _);
        foreach (var bucket in buckets.Values) { bucket.Clear(); }
        foreach (var cell in cells.Values) { agents.Remove(cell); }
    }

    private static void PrepareGeometry()
    {
        Paths64 area = [new Path64 { new(0, 0), new(100, 0), new(100, 80), new(0, 80) }];
        Paths64 obstacles = [
            new Path64 { new(20, 10), new(45, 10), new(45, 30), new(20, 30) },
            new Path64 { new(35, 20), new(70, 20), new(55, 60), new(40, 60) },
            new Path64 { new(80, 0), new(105, 0), new(105, 40), new(80, 40) }
        ];
        var free = Clipper.Difference(area, obstacles, FillRule.NonZero);
        Clipper.Triangulate(free, out _);
    }
}

internal sealed partial class Region
{
    internal static void PrepareObstacleCollections() => _ = new List<Obstacle> { default }.ToArray();
}
