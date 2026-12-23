using System.Numerics;
using PathFindingOverhaul;

internal static class CrossingTests
{
    private static readonly NavQueryProfile Crew = new(NavQueryType.Humanoid)
    {
        Width = 12, Height = 24, GroundCenterHeight = 12, CanWalk = true, CanSwim = true
    };

    private static QuerySnapshot Airlock(int blocker = -1, bool wet = true)
    {
        var parts = new QPart[] { new(null), new(7), new(8) };
        // The exterior approximation covers the entire room including its doorway.
        parts[1].Add(new([new(0,-80),new(200,-80),new(200,80),new(0,80)],true));
        if (blocker >= 0)
            parts[blocker].Add(new([new(-50,-20),new(-45,-20),new(-45,20),new(-50,20)],blocker != 1));
        var sea = new QFace(1,0,null,null,NavTag.Sea | NavTag.Swim,new(-300,-100),new(-80,-100),new(-80,100));
        var room = new QFace(wet ? -1 : 2,wet ? 0 : 1,7,10,wet ? NavTag.Swim : NavTag.Walk | NavTag.Floor,
            new(0,-100),new(200,0),new(0,100));
        var map = new QMap(parts,wet ? [sea] : [sea,room]);
        map.Index();
        var world = new QuerySnapshot(map,[QPose.Identity,QPose.Identity,QPose.Identity]);
        if (wet)
        {
            world.Water[10] = 60;
            world.Wet.Add(room);
            world.WetIndex.Add(1,new(0,-100),new(200,100));
        }
        var outside = new Vector2(-100,0);
        world.Link(0,new(1,new(outside,outside),default,20,World:true));
        world.Link(1,new(0,new(default,default),outside,20,World:true));
        world.Gates[20] = new(20,default,true,80,true,true,new(25,NavOperation.Manual,default,32,true),[]);
        return world;
    }

    internal static void Run(Action<bool,string> check)
    {
        Landing(check);
        foreach (bool wet in new[] { true, false })
        foreach (bool enter in new[] { true, false })
        {
            var start = new Vector2(-140,0);
            var end = new Vector2(100,0);
            var request = new NavQueryRequest(NavQueryKind.FindPath,Crew,enter ? start : end,enter ? end : start,0)
                { KeepRoute = true };
            var world = Airlock(wet:wet);
            var path = world.Query(request);
            using var route = path.Route ?? throw new Exception($"airlock {enter} {wet} {path.Status}");
            check(world.ValidateRoute(route,0,request).Valid,"open airlock validates both ways");
            int gate = route.Passages.Single().Node;
            check(world.ValidateRoute(route,gate,request with { Start = new(-32,0) }).Valid,"swimmer between anchors");
            check(!world.ValidateRoute(route,gate,request with { Start = new(-32,0), ExcludedPassages = [25] }).Valid,"excluded door");
            foreach (int blocker in new[] { 0,1,2 })
            {
                var blocked = Airlock(blocker,wet);
                check(!blocked.Query(request).Success,$"airlock blocker {blocker}");
                check(!blocked.ValidateRoute(route,0,request).Valid,$"new airlock blocker {blocker}");
            }
            var opening = world.Gates[20];
            world.Gates[20] = opening with { Enabled = false };
            check(!world.Query(request).Success && !world.ValidateRoute(route,0,request).Valid,"disabled airlock");
            world.Gates[20] = opening with { Size = 16 };
            check(!world.Query(request).Success && !world.ValidateRoute(route,0,request).Valid,"insufficient clearance");
            world.Gates[20] = opening with { Open = false };
            check(!world.Query(request).Success && !world.ValidateRoute(route,0,request).Valid,"closed airlock");
        }
    }

    private static void Landing(Action<bool,string> check)
    {
        var stairs = new QFace(1,0,7,10,NavTag.Walk | NavTag.Stairs,new(-120,60),new(0,0),new(-120,100));
        var deck = new QFace(2,0,7,11,NavTag.Walk | NavTag.Floor,new(0,-12),new(200,0),new(0,12));
        var upper = new QFace(3,0,7,12,NavTag.Walk | NavTag.Floor,new(0,180),new(200,200),new(0,220));
        var lower = new QFace(4,0,7,13,NavTag.Walk | NavTag.Floor,new(0,-220),new(200,-200),new(0,-180));
        var approach = new QFace(5,0,7,10,NavTag.Walk | NavTag.Stairs,new(-120,80),new(0,120),new(0,160));
        approach.Links = [new(0,new(new(-120,80),new(-120,80)),new(-120,80))];
        stairs.Links = [new(1,new(default,default),default)];
        var map = new QMap([new(7)],[stairs,deck,upper,lower,approach]);
        map.Index();
        var world = new QuerySnapshot(map,[QPose.Identity]);
        var request = new NavQueryRequest(NavQueryKind.FindPath,Crew,new(-90,60),new(120,0),0) { KeepRoute = true };
        var result = world.Query(request);
        using var route = result.Route ?? throw new Exception($"landing {result.Status}");
        check(world.ValidateRoute(route,0,request).Valid,"descending flight");
        var landed = request with { Start = new(40,0), GroundedHullId = 11 };
        var turn = request with { Start = new(-30,120) };
        var switched = world.Query(turn);
        using var handle = switched.Route ?? throw new Exception($"switchback {switched.Status}");
        check(switched.Path[1].Position.X < turn.Start.X && world.ValidateRoute(handle,0,turn).Valid,"two flights");
        check(world.ValidateRoute(handle,1,landed) is { Valid:false, SafeThrough:0, Reason:"Stair landing passed" },"switchback exit");
        check(world.ValidateRoute(handle,1,landed with { Start = new(0,0) }).Valid,"at the turn");
        check(world.ValidateRoute(route,0,landed with { GroundedHullId = null }).Valid,"no live contact");
        check(world.ValidateRoute(route,0,landed) is { Valid:false, SafeThrough:-1, Reason:"Stair landing passed" },"passed landing");
        var repair = world.RepairRoute(route,0,landed);
        using var replaced = repair.Result.Route;
        check(replaced != null && repair.Result.Path.All(n => n.Position.X >= 40 && n.Action == NavAction.Walk) &&
            world.ValidateRoute(replaced,0,landed).Valid,"repair starts on outgoing deck");
        foreach (float y in new[] { -200f,200f })
        {
            var displaced = request with { Start = new(40,y), GroundedHullId = (ushort)(y > 0 ? 12 : 13) };
            check(world.ValidateRoute(route,0,displaced) is { Valid:false, SafeThrough:-1, Reason:"Off route deck" },"deck change");
            check(world.ValidateRoute(route,0,displaced with { GroundedHullId = 99 }).Valid,"unmapped docking hull");
        }
        world.Water[10] = 100;
        check(!world.ValidateRoute(route,0,request).Valid,"flooded stairs");
    }
}
