using Barotrauma;
using Barotrauma.Items.Components;
using Clipper2Lib;
using FarseerPhysics.Dynamics;

namespace PathFindingOverhaul;

// The polygon stays in the frozen mesh. Only its ability to carry a walker
// changes when a hatch opens, a fixture disappears or a species can pass.
internal sealed class FloorSource(Item item, Fixture fixture, SelectiveColliderComponent? selective)
{
    internal SelectiveColliderComponent? Selective => selective;
    internal static bool Contact(Fixture f) =>
        (f.CollidesWith & Physics.CollisionCharacter) != 0 &&
        (f.CollisionCategories & (Physics.CollisionWall | Physics.CollisionItemBlocking | Physics.CollisionPlatform)) != 0;

    internal bool Active => !item.Removed && item.ParentInventory == null &&
        fixture.Body is { Enabled:true } && !fixture.IsSensor && Contact(fixture) &&
        selective?.ColliderEnabled != false;

    internal bool Carries(Character? actor) => Active &&
        (selective == null || actor == null || selective.ShouldBlockCharacter(actor));
}

// A short seam needs both ends. Overlapping bands offer independent alternatives.
internal readonly record struct FloorCondition(FloorSource First, FloorSource? Second)
{
    internal bool Carries(Character? actor) => First.Carries(actor) && Second?.Carries(actor) != false;
}

internal sealed partial class Region
{
    private sealed partial class RoomGeometry
    {
        internal Dictionary<int,FloorCondition>? Conditions;
        internal FloorCondition? Condition(int i) =>
            Conditions != null && Conditions.TryGetValue(i,out var c) ? c : null;
        internal FloorSource? Source(int i) => Condition(i)?.First;

        internal void Require(int i,FloorSource? a,FloorSource? b = null)
        {
            if (a == null) { (a,b) = (b,null); }
            if (a != null) { (Conditions ??= []).Add(i,new(a,a == b ? null : b)); }
        }
    }

    private Dictionary<FloorCondition,Paths64>? floorMasks;
    private Paths64? fixedBands;

    private void AddWalkBand(Path64 band, NavTag tag, RoomGeometry room, int index,
        Paths64 allowed, Dictionary<NavTag,Paths64> layers)
    {
        allowed.Add(band);
        if (!layers.TryGetValue(tag,out var layer)) { layers.Add(tag,layer = []); }
        layer.Add(band);

        if (room.Conditions == null) { return; }
        if (room.Condition(index) is not { } rule) { (fixedBands ??= []).Add(band); return; }
        floorMasks ??= [];
        if (!floorMasks.TryGetValue(rule,out var mask)) { floorMasks.Add(rule,mask = []); }
        mask.Add(band);
    }

    // Split only where the required contact changes. Permanent ground always
    // wins, including a platform crossing an operable hatch.
    private void SplitFloors(Paths64 area, NavTag tags, (FloorCondition,Paths64,Rect64)[]? masks,
        Action<Paths64,NavTag,FloorCondition[]?> emit)
    {
        if (masks == null || (tags & NavTag.Walk) == 0) { emit(area,tags,null); return; }
        if (fixedBands != null)
        {
            emit(Clipper.Intersect(area,fixedBands,FillRule.NonZero),tags,null);
            area = Clipper.Difference(area,fixedBands,FillRule.NonZero);
        }
        Split(area,0,null);
        void Split(Paths64 patch,int index,FloorCondition[]? conditions)
        {
            if (patch.Count == 0) { return; }
            var bounds = Clipper.GetBounds(patch);
            for (; index < masks.Length; index++)
            {
                var (condition,mask,box) = masks[index];
                if (box.right <= bounds.left || box.left >= bounds.right ||
                    box.bottom <= bounds.top || box.top >= bounds.bottom) { continue; }
                var inside = Clipper.Intersect(patch,mask,FillRule.NonZero);
                if (inside.Count == 0) { continue; }
                Split(inside,index+1,conditions == null ? [condition] : [..conditions,condition]);
                patch = Clipper.Difference(patch,mask,FillRule.NonZero);
                if (patch.Count == 0) { return; }
            }
            emit(patch,tags,conditions);
        }
    }

    // Only record triangles actually crossed by the route. Opening a hatch
    // under an independent platform must not invalidate a walk on the platform.
    internal List<Face>? ItemFloors { get; private set; }
}
