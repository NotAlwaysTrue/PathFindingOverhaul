using PathFindingOverhaul;
using System.Numerics;
using F = PathFindingOverhaul.NavSegmentFlags;

int checks = 0;
void Check(bool ok,string message)
{
    if (!ok) throw new InvalidOperationException(message);
    checks++;
}

static QuerySnapshot Scene(ushort id=42, NavTag extra=0)
{
    var face = new QFace(1,0,1,10,NavTag.Climb | extra,new(-200,-300),new(200,-300),new(0,400),ladder:id);
    var map = new QMap([new QPart(null)],[face]);
    map.Index();
    var world = new QuerySnapshot(map,[QPose.Identity]);
    world.Ladders[id] = new(id,NavOperation.Ladder,default,40,true,HalfSize:new(120,360));
    return world;
}
var world = Scene();
var crew = new NavQueryProfile(NavQueryType.Humanoid)
{
    Width=12, Height=80, CanWalk=true, CanClimb=true, CanInteract=true, InteractionRange=60, Species="human"
};
foreach (int direction in new[]{1,-1})
{
    var start = new Vector2(0,-120*direction);
    var request = new NavQueryRequest(NavQueryKind.FindPath,crew,start,-start) { KeepRoute=true };
    var ordinary = world.Query(request);
    using var route = ordinary.Route ?? throw new Exception(ordinary.Status.ToString());
    var noHandle = world.Query(request with { KeepRoute=false });
    Check(noHandle.Route == null && ordinary.Cost == noHandle.Cost && ordinary.Path.SequenceEqual(noHandle.Path),"unchanged path");
    Check(route.SegmentConstraints.Length == 2 && route.SegmentConstraints[0].Flags.HasFlag(F.Interaction),"selection");
    var segment = route.SegmentConstraints[1];
    Check(segment.Node==1 && segment.LadderId==42 && segment.Flags==(F.Ladder|F.PauseCandidate) &&
        Math.Abs(segment.PauseFrom-1f/6)<.001 && Math.Abs(segment.PauseTo-5f/6)<.001,"trimmed range");
    Check(world.ValidateRoute(route,1,request).SegmentConstraintsValid,"validation");
    Check(!Scene(43).ValidateRoute(route,1,request).Valid,"ladder changed after selecting");
    Check(!Scene(extra:NavTag.Platform).ValidateRoute(route,1,request).SegmentConstraintsValid,"platform");
    var step = await world.BeginSearchAsync(request,1);
    while (step.Search != null && step.Result.Status == NavQueryStatus.InProgress)
        step = await step.Search.ContinueSearchAsync(1);
    using var incremental = step.Result.Route;
    Check(incremental != null && incremental.SegmentConstraints.SequenceEqual(route.SegmentConstraints),"incremental");
    var repair = world.RepairRoute(route,1,request);
    using var replacement = repair.Result.Route;
    Check(replacement != null && replacement.SegmentConstraints.SequenceEqual(route.SegmentConstraints),"repair");
    var data = route.Read()!;
    var mid = data.Nodes[1] with { Position = new(0,-40*direction) };
    var split = data with { Nodes = data.Nodes.Insert(1,mid), Anchors = data.Anchors.Insert(1,data.Anchors[1]) };
    var segments = RouteSegments.Build(split,world);
    Check(segments[1] is { PauseFrom:.5f, PauseTo:1 } && segments[2] is { PauseFrom:0, PauseTo:.75f },"mesh split");
    var gate = split with { Gates = [new(2,1,1,true,default,70,true)] };
    Check(!RouteSegments.Build(gate,world).Any(s=>s.Flags.HasFlag(F.PauseCandidate)),"gate trims both ends");
    Check(RouteSegments.Build(data with { Obstacle = new(NavDestruction.Wall,1,0,default) },world).IsEmpty,"work point");
    route.Dispose();
    Check(!world.ValidateRoute(route,1,request).SegmentConstraintsValid,"disposed");
}
CrossingTests.Run(Check);
Console.WriteLine($"PASS segments checks={checks}");
