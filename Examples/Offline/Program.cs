using System.Security.Cryptography;
using PathFindingOverhaul;

var file = Path.Combine(AppContext.BaseDirectory,"corridor.pfosnap");
if (args is ["--create",var destination])
{
    var builder = new SnapshotBuilder();
    builder.Triangle(1,10,NavTag.Walk,new(-240,0),new(0,-80),new(0,80));
    builder.Triangle(2,11,NavTag.Walk,new(240,0),new(0,80),new(0,-80));
    builder.Door(414,default,120,true);
    builder.Link(0,1,new(0,-60),new(0,60),414);
    using var output = File.Create(file = destination);
    SnapshotWriter.Write(output,builder.Build());
}
var bytes = File.ReadAllBytes(file);
Console.WriteLine($"format={SnapshotWriter.FormatVersion} sha256={Convert.ToHexString(SHA256.HashData(bytes))}");
var original = SnapshotReader.Read(new MemoryStream(bytes));
var closed = original.Apply(new SnapshotDelta { Open = { [414] = false } });
var profile = new NavQueryProfile(NavQueryType.Humanoid) { Width = 20, Height = 40, CanWalk = true };
var request = new NavQueryRequest(NavQueryKind.FindPath,profile,new(-120,0),new(120,0),0) { KeepRoute = true };
foreach (var snapshot in new[] { original,closed,original })
{
    var result = snapshot.Query(request);
    using var handle = result.Route;
    if (handle != null)
    {
        var validation = snapshot.ValidateRoute(handle,0,request);
        if (!validation.Valid || !validation.SegmentConstraintsValid ||
            handle.SegmentConstraints.Length != result.Path.Count)
            throw new InvalidDataException("Expected validated segment constraints");
        foreach (var segment in handle.SegmentConstraints)
            Console.WriteLine($"incoming node={segment.Node} flags={segment.Flags}");
    }
    Console.WriteLine($"v{snapshot.Version} {result.Status} point={result.Point} cost={result.Cost} actions={string.Join(",",result.Path.Select(n => n.Action))}");
    if (snapshot == closed ? result.Status != NavQueryStatus.Unreachable : !result.Success || result.Cost != 240)
        throw new InvalidDataException("Unexpected route");
}
