#if DEBUG
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed partial class MeshPreview
{
    internal static string Coverage =>
        $"{primary.snapshots.Count + sea.snapshots.Count}/{primary.requested + sea.requested} regions, " +
        $"{primary.TriangleCount + sea.TriangleCount} triangles";
    private int TriangleCount => snapshots.Values.Sum(s => s.Vertices.Length / 3);
}

internal sealed partial class PreviewConnectivity
{
    internal bool Accessible(Face face, Vector2 local) =>
        parts.TryGetValue(face, out var list) && list.Any(p => p.Reached && p.Contains(local));
}
#endif
