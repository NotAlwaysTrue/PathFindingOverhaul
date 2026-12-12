using System.Diagnostics;
using System.Reflection;
using System.Runtime.CompilerServices;
using Barotrauma;
using Barotrauma.Plugins;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

// No path requests, engine state or callbacks on the worker. Use only local
// collections and integer polygons to exercise the closed generic code.
internal static class NavigationCompilation
{
    internal static readonly BooleanSetting JitWarmup = new(
        "PathFindingRework.JitWarmup".ToIdentifier(), true, "Enable JIT warmup")
    {
        ShowInUI = true,
        SyncMode = SettingSyncMode.NoSync,
        ToolTip = "Precompile pathfinding code during loading to reduce stutter on first use."
    };

    private static readonly Lazy<Task> warmup = new(() =>
        RuntimeFeature.IsDynamicCodeCompiled ? Task.Run(Prepare) : Task.CompletedTask);
    private static string status = "Background warmup inactive. ";
    internal static string Stats => JitWarmup.Value ? Volatile.Read(ref status) : "Background warmup disabled. ";

    internal static void Start()
    {
        if (JitWarmup.Value) { _ = warmup.Value; }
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
        string result;
        try
        {
            PrepareCollections();
            PrepareGeometry();
            Type[] types = [
                typeof(QueryPolicy), typeof(EnvironmentEvaluator), typeof(EnvironmentProfile),
                typeof(EnvironmentSnapshot), typeof(EnvironmentCostWorld), typeof(CombatCost),
                typeof(EnvironmentReview), typeof(AgentShape), typeof(RouteRecord), typeof(PathViews),
                typeof(Navigator), typeof(Region), typeof(ExteriorObstacles), typeof(NavigationWorld),
                typeof(Face), typeof(MeshMath), typeof(Portal), typeof(FloodingCost), typeof(PressureCost),
                typeof(NavigationMetrics.Sample), typeof(AvoidanceWorld), typeof(AvoidanceAgent),
                typeof(SpatialHash), typeof(CollisionFilter), typeof(OrcaSolver), typeof(BoundaryConstraints),
                typeof(FormationCoordinator), typeof(FormationGroup), typeof(FormationGroup.Group)
            ];
            foreach (var type in types) { Compile(type); }
            result = "complete";
        }
        catch (Exception e)
        {
            // Fall back to normal JIT if the platform rejects eager preparation.
            result = $"partial ({e.GetType().Name})";
        }
        double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        Volatile.Write(ref status, $"Background warmup {result} in {ms:F1} ms. ");
    }

    private static void PrepareCollections()
    {
        // Reference values share generated code with the live node and face maps.
        var nodes = new Dictionary<RoutePoint, object?>();
        var scores = new Dictionary<(object, RoutePoint), float>();
        var regions = new Dictionary<RegionKey, RegionKey>();
        var portals = new List<Portal>();
        for (int i = 0; i < 8; i++)
        {
            var p = new Vector2(i, i);
            var key = default(RoutePoint) with { World = p };
            nodes[key] = null;
            scores[(nodes, key)] = i;
            regions[new(null, i, 0)] = default;
            portals.Add(new(p, p));
        }
        nodes.TryGetValue(default, out _);
        scores.TryGetValue((nodes, default), out _);
        regions.TryGetValue(default, out _);
        _ = portals.Where(static p => p.A.X >= 0).ToArray();
        Span<float> cuts = stackalloc float[] { 0, 1, 0.5f, 0.25f };
        cuts.Sort();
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

    private static void Compile(Type type)
    {
        const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic |
            BindingFlags.Static | BindingFlags.Instance | BindingFlags.DeclaredOnly;
        foreach (var method in type.GetMethods(flags))
        {
            if (method.IsAbstract || method.ContainsGenericParameters ||
                method.IsSpecialName && type != typeof(QueryPolicy) ||
                method.Name is "ToString" or "PrintMembers" or "Deconstruct") { continue; }
            RuntimeHelpers.PrepareMethod(method.MethodHandle);
        }
        foreach (var ctor in type.GetConstructors(flags & ~BindingFlags.Static))
        {
            if (!ctor.ContainsGenericParameters) { RuntimeHelpers.PrepareMethod(ctor.MethodHandle); }
        }
        foreach (var nested in type.GetNestedTypes(BindingFlags.NonPublic))
        {
            if (nested.IsDefined(typeof(CompilerGeneratedAttribute), false)) { Compile(nested); }
        }
    }
}
