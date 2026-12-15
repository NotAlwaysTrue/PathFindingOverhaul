using Barotrauma;
using Barotrauma.Items.Components;
using FarseerPhysics.Dynamics;

namespace PathFindingOverhaul;

internal static class CollisionFilter
{
    internal static bool Pair(Fixture a, Fixture b)
    {
        if (a.IsSensor || b.IsSensor || !a.Body.Enabled || !b.Body.Enabled || a.Body == b.Body) { return false; }
        if (a.CollisionGroup != 0 && a.CollisionGroup == b.CollisionGroup) { return a.CollisionGroup > 0; }
        return (a.CollidesWith & b.CollisionCategories) != 0 && (b.CollidesWith & a.CollisionCategories) != 0;
    }

    internal static bool Blocks(AvoidanceAgent self, Fixture fixture, float top, float vertical)
    {
        if (fixture.IsSensor || !fixture.Body.Enabled || fixture.Body == self.Body) { return false; }
        if ((fixture.CollisionCategories & Physics.CollisionPlatform) != 0 &&
            (self.Actor.AnimController.IgnorePlatforms || vertical >= 0 || self.Position.Y < top)) { return false; }
        if (fixture.Body.UserData is Item item)
        {
            if (item.Removed || item.ParentInventory != null) { return false; }
            if (item.GetComponent<SelectiveColliderComponent>() is { } selective &&
                selective.collider?.FarseerBody == fixture.Body &&
                (!selective.ColliderEnabled || !selective.ShouldBlockCharacter(self.Actor))) { return false; }
        }
        foreach (var f in self.Body.FixtureList) { if (Pair(f, fixture)) { return true; } }
        return false;
    }
}