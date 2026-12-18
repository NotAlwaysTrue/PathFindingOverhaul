using System.Numerics;

namespace PathFindingOverhaul;

public enum NavAction : byte { Walk, Swim, Steer, Climb, Stairs, Drop, Door, BreakDoor, Breach, Dock, Ascend, Crouch }
internal readonly record struct QPortal(Vector2 A, Vector2 B)
{
    internal Vector2 Middle => (A + B) * 0.5f;
    internal QPortal Offset(Vector2 v) => new(A + v, B + v);

    internal bool TryIntersect(Vector2 start, Vector2 end, out Vector2 point)
    {
        point = default;
        Vector2 edge = B - A, direction = end - start, offset = start - A;
        float denominator = QueryGeometry.Cross(edge, direction);
        if (Math.Abs(denominator) < 0.001f) { return false; }
        float alongEdge = QueryGeometry.Cross(offset, direction) / denominator;
        float alongRoute = QueryGeometry.Cross(offset, edge) / denominator;
        if (alongEdge <= 0 || alongEdge >= 1 || alongRoute <= 0 || alongRoute >= 1) { return false; }
        point = A + edge * alongEdge;
        return true;
    }
}

/// <summary>Movement, support and spatial frame of a navigation mesh sample.</summary>
[Flags]
public enum NavTag : ushort
{
    None = 0,
    Walk = 1,
    Climb = 2,
    Swim = 4,
    Floor = 8,
    Platform = 16,
    Stairs = 32,
    // Frame tags describe the mesh that owns the face. Moving shells can
    // overlap a sea tile without changing the tile's baked geometry.
    Sea = 64,
    Exterior = 128,
    Terrain = 256
}

internal static class QueryGeometry
{
    internal static bool CoversSegment(List<(float Start, float End)> intervals, float endpointTolerance = 0.00001f)
    {
        intervals.Sort();
        float covered = 0;
        foreach (var (start, end) in intervals)
        {
            if (start > covered + (covered == 0 ? endpointTolerance : 0.00001f)) { return false; }
            covered = Math.Max(covered, end);
            if (covered >= 1 - endpointTolerance) { return true; }
        }
        return false;
    }

    internal static float Cross(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;
    internal static Vector2 Closest(Vector2 a, Vector2 b, Vector2 p)
    {
        Vector2 edge = b - a;
        return a + edge * Math.Clamp(Vector2.Dot(p - a, edge) / Math.Max(edge.LengthSquared(), 0.0001f), 0, 1);
    }

    private static (float Min,float Max) ProjectAxis(ReadOnlySpan<Vector2> vertices, Vector2 axis)
    {
        float min = float.PositiveInfinity, max = float.NegativeInfinity;
        foreach (var v in vertices)
        {
            float d = Vector2.Dot(axis,v);
            min = Math.Min(min,d);
            max = Math.Max(max,d);
        }
        return (min,max);
    }

    private static bool ClipSweep(Vector2 a, Vector2 b, Vector2 axis, float min, float max, ref float enter, ref float leave)
    {
        float start = Vector2.Dot(a,axis), speed = Vector2.Dot(b-a,axis);
        if (Math.Abs(speed) < 0.00001f) { return start >= min && start <= max; }
        float t1 = (min-start)/speed, t2 = (max-start)/speed;
        enter = Math.Max(enter,Math.Min(t1,t2));
        leave = Math.Min(leave,Math.Max(t1,t2));
        return enter <= leave;
    }

    internal static bool SweepBounds(ReadOnlySpan<Vector2> polygon,Vector2 a,Vector2 b,NavBounds shape,
        out (float Start,float End) interval, float tolerance = 0)
    {
        float enter=0, leave=1;
        interval = default;
        bool Clip(Vector2 axis, ReadOnlySpan<Vector2> vertices)
        {
            var (min,max) = ProjectAxis(vertices,axis);
            float x1=axis.X*shape.Left,x2=axis.X*shape.Right,y1=axis.Y*shape.Bottom,y2=axis.Y*shape.Top;
            min-=Math.Max(x1,x2)+Math.Max(y1,y2);
            max-=Math.Min(x1,x2)+Math.Min(y1,y2);
            // Touching a baked solid at the exact clearance limit is legal.
            float inset = tolerance * axis.Length();
            min += inset; max -= inset;
            if (min >= max) { return false; }
            return ClipSweep(a,b,axis,min,max,ref enter,ref leave);
        }
        if (!Clip(Vector2.UnitX,polygon) || !Clip(Vector2.UnitY,polygon)) { return false; }
        for (int i=0;i<polygon.Length;i++)
        {
            var d=polygon[(i+1)%polygon.Length]-polygon[i];
            if (d.X!=0 && d.Y!=0 && !Clip(new(-d.Y,d.X),polygon)) { return false; }
        }
        interval = (enter,leave);
        return true;
    }

    private static readonly Vector2[] capsuleAxes = Enumerable.Range(1,15)
        .Select(i => new Vector2(MathF.Cos(i*MathF.PI/16),MathF.Sin(i*MathF.PI/16))).ToArray();

    internal static bool SweepCapsule(ReadOnlySpan<Vector2> polygon,Vector2 a,Vector2 b,NavBounds shape,
        out (float Start,float End) interval)
    {
        // The box gives a conservative broad phase and the two axial cuts.
        if (!SweepBounds(polygon,a,b,shape,out interval,0.01f)) { return false; }
        var (enter,leave) = interval;
        bool Clip(Vector2 axis, ReadOnlySpan<Vector2> vertices)
        {
            var (min,max) = ProjectAxis(vertices,axis);
            // Support function of a vertical segment swept by a disc.
            float pad = (shape.Right-0.01f)*axis.Length() + (shape.Top-shape.Right)*Math.Abs(axis.Y);
            return ClipSweep(a,b,axis,min-pad,max+pad,ref enter,ref leave);
        }
        for (int i = 0; i < polygon.Length; i++)
        {
            var edge = polygon[(i+1)%polygon.Length]-polygon[i];
            if (edge.X != 0 && edge.Y != 0 && !Clip(new(-edge.Y,edge.X),polygon)) { return false; }
        }
        // Extra separating axes conservatively bound rounded corner contacts.
        foreach (var axis in capsuleAxes) { if (!Clip(axis,polygon)) { return false; } }
        interval = (enter,leave);
        return true;
    }

}
