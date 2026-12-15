using Barotrauma;
using Clipper2Lib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

// Temporary connectivity for DebugAI. A wall can split a single baked triangle
// into separate pieces. Flood those pieces through every open part of each portal.
internal sealed class PreviewConnectivity(AgentShape shape)
{
    internal const int ClipScale = 256;
    private sealed class Piece(Face face,PolyPath64? polygon)
    {
        internal readonly Face Face = face;
        internal readonly PolyPath64? Polygon = polygon;
        internal bool Reached;

        internal bool Contains(Vector2 point) => Contains(point,point,0);

        internal bool Contains(Vector2 a,Vector2 b,double t)
        {
            if (Polygon == null) { return true; }
            double x=(a.X+((double)b.X-a.X)*t)*ClipScale, y=(a.Y+((double)b.Y-a.Y)*t)*ClipScale;
            if (!InsideRing(x,y,Polygon.Polygon!)) { return false; }
            for (int i=0; i<Polygon.Count; i++)
            { if (InsideRing(x,y,Polygon[i].Polygon!)) { return false; } }
            return true;
        }

        // Keep the sample on the original portal. Rounding its midpoint to an
        // integer can put it on opposite sides of two coincident diagonal edges.
        private static bool InsideRing(double x,double y,Path64 ring)
        {
            bool inside=false;
            var a=ring[^1];
            foreach (var b in ring)
            {
                double dx=b.X-a.X, dy=b.Y-a.Y;
                double cross=dx*(y-a.Y)-dy*(x-a.X);
                // Clipper rounds new intersection vertices to the clipping grid.
                // Two grid units also cover conversion back to world coordinates.
                const int tolerance=2;
                if (x>=Math.Min(a.X,b.X)-tolerance && x<=Math.Max(a.X,b.X)+tolerance &&
                    y>=Math.Min(a.Y,b.Y)-tolerance && y<=Math.Max(a.Y,b.Y)+tolerance &&
                    cross*cross<=tolerance*tolerance*(dx*dx+dy*dy)) { return true; }
                if ((a.Y>y)!=(b.Y>y) && (dy>0 ? cross>0 : cross<0)) { inside=!inside; }
                a=b;
            }
            return inside;
        }

        internal void Intersections(Vector2 a,Vector2 b,List<double> cuts)
        {
            if (Polygon == null || a == b) { return; }
            double x=(double)a.X*ClipScale, y=(double)a.Y*ClipScale;
            double dx=(double)b.X*ClipScale-x, dy=(double)b.Y*ClipScale-y;
            double lengthSquared=dx*dx+dy*dy;
            AddRing(Polygon.Polygon!);
            for (int i=0; i<Polygon.Count; i++) { AddRing(Polygon[i].Polygon!); }
            void AddRing(Path64 ring)
            {
                var prev=ring[^1];
                foreach (var p in ring)
                {
                    double ex=p.X-prev.X, ey=p.Y-prev.Y;
                    double px=prev.X-x, py=prev.Y-y;
                    double cross=dx*ey-dy*ex;
                    double along=px*dy-py*dx;
                    if (cross!=0)
                    {
                        double u=along/cross;
                        if (u>=0 && u<=1) { Add((px*ey-py*ex)/cross); }
                    }
                    else if (along==0)
                    { Add((px*dx+py*dy)/lengthSquared); Add(((p.X-x)*dx+(p.Y-y)*dy)/lengthSquared); }
                    prev = p;
                }
            }
            void Add(double t) { if (t>0 && t<1) { cuts.Add(t); } }
        }
    }

    private readonly Dictionary<Face,List<Piece>> parts = new();
    private readonly List<Portal> clear = new();
    private readonly List<double> cuts = new();
    private readonly Queue<Piece> frontier = new();
    private readonly List<(Face Face, Vector2 Local)> roots = new();

    private List<Piece> Parts(Face face)
    {
        if (parts.TryGetValue(face,out var found)) { return found; }
        var result = parts[face] = [];
        var world = NavigationWorld.Instance;
        if (face.Region.Obsolete || !face.Allows(shape) ||
            world.Frozen && face.Region.RequiresDockingAccess && !world.Reachable(face,shape)) { return result; }
        var solids = ExteriorObstacles.PreviewObstacles(face,shape);
        if (solids.Count == 0) { result.Add(new(face,null)); return result; }
        var tree = new PolyTree64();
        var triangle=new Path64(face.Vertices.Select(p=>MeshMath.Pt(p*ClipScale)));
        Clipper.BooleanOp(ClipType.Difference,new Paths64 { triangle },solids,tree,FillRule.NonZero);
        if (tree.Count==1 && tree[0].Count==0 && tree[0].Polygon is { Count:3 } ring && triangle.All(ring.Contains))
        { result.Add(new(face,null)); return result; }
        void AddOuter(PolyPath64 outer)
        {
            result.Add(new(face,outer));
            for (int i=0; i<outer.Count; i++)
                for (int j=0; j<outer[i].Count; j++) { AddOuter(outer[i][j]); }
        }
        for (int i=0; i<tree.Count; i++) { AddOuter(tree[i]); }
        return result;
    }

    private void Visit(Piece p)
    {
        if (p.Reached) { return; }
        p.Reached = true;
        frontier.Enqueue(p);
    }

    private bool CanCross(Piece from,Piece to,Crossing exit)
    {
        var r=from.Face.Region; var s=to.Face.Region;
        if (exit.Edge.A == exit.Edge.B || exit.Action)
        {
            return from.Contains(from.Face.Closest(r.ToLocal(exit.Via))) &&
                   to.Contains(to.Face.Closest(s.ToLocal(exit.Landing)));
        }
        r.ClearParts(exit.Edge, shape, from.Face.Mode, clear, to.Face);
        foreach (var part in clear)
        {
            if (from.Polygon == null && to.Polygon == null || Overlap(from, to, part)) { return true; }
        }
        return false;
    }

    private bool Overlap(Piece from, Piece to, Portal edge)
    {
        var r = from.Face.Region;
        var s = to.Face.Region;
        var a = r.ToLocal(edge.A); var b = r.ToLocal(edge.B);
        var c = s.ToLocal(edge.A); var d = s.ToLocal(edge.B);
        cuts.Clear(); cuts.Add(0); cuts.Add(1);
        from.Intersections(a,b,cuts); to.Intersections(c,d,cuts); cuts.Sort();
        for (int i=1; i<cuts.Count; i++)
        {
            if (cuts[i]<=cuts[i-1]) { continue; }
            double t=(cuts[i]+cuts[i-1])*0.5;
            if (from.Contains(a,b,t) && to.Contains(c,d,t)) { return true; }
        }
        return false;
    }

    internal bool HasOrigin => roots.Count != 0;

    private bool OpenRoot(Face face, Vector2 local)
    {
        var region = face.Region;
        if (region.Obsolete) { return false; }
        if (region.Key.Hull != null) { return true; }
        var position = region.ToWorld(local);
        return !ExteriorObstacles.SegmentBlocked(region.Key,position,position,shape);
    }

    internal bool OriginStillOpen()
    {
        foreach (var (face,local) in roots)
        { if (OpenRoot(face,local)) { return true; } }
        return false;
    }
    internal IEnumerable<bool> Trace() => TraceFrom(NavigationWorld.Instance.BuildOrigins(shape));

    internal IEnumerable<bool> TraceFrom(NavigationWorld.ReachMap origin)
    {
        var world=NavigationWorld.Instance;
        foreach (var (face,at) in origin.Seeds)
        {
            if (!OpenRoot(face,at)) { continue; }
            foreach (var part in Parts(face))
            {
                if (!part.Contains(at)) { continue; }
                roots.Add((face,at));
                Visit(part);
            }
        }
        while (frontier.TryDequeue(out var part))
        {
            if (part.Face.Region.Obsolete) { continue; }
            foreach (var exit in world.Crossings(part.Face,shape,shape.Right-shape.Left,origin.Origin,origin.Origin))
            {
                foreach (var next in Parts(exit.To))
                { if (!next.Reached && CanCross(part,next,exit)) { Visit(next); } }
            }
            yield return true;
        }
    }

#if DEBUG
    internal bool Accessible(Face face,Vector2 local) => parts.TryGetValue(face,out var list) && list.Any(p => p.Reached && p.Contains(local));
#endif

    internal IEnumerable<(Vector2 A, Vector2 B, Vector2 C)> ReachableTriangles(Face face)
    {
        if (!parts.TryGetValue(face,out var list)) { yield break; }
        foreach (var part in list)
        {
            if (!part.Reached) { continue; }
            if (part.Polygon is not { Polygon: { } outer } polygon)
            {
                yield return (face.Vertices[0], face.Vertices[1], face.Vertices[2]);
                continue;
            }
            var paths = new Paths64 { outer };
            for (int i=0; i<polygon.Count; i++) { paths.Add(polygon[i].Polygon!); }
            Clipper.Triangulate(paths, out var triangles);
            foreach (var triangle in triangles)
            {
                yield return (MeshMath.Vec(triangle[0]) / ClipScale, MeshMath.Vec(triangle[1]) / ClipScale,
                    MeshMath.Vec(triangle[2]) / ClipScale);
            }
        }
    }
}
