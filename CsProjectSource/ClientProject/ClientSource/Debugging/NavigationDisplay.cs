using Barotrauma;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingOverhaul;

internal static partial class NavigationDisplay
{
    private static readonly List<Rectangle> occupied = [];
    private static readonly List<(Vector2 At, string Text, Color Color)> labels = [];
    private static readonly HashSet<ushort> interactions = [];
    private static float legendBottom;
    private static readonly Color backdrop = new(9, 16, 27, 215);

    internal static void Draw(SpriteBatch batch, Camera cam, Selection selection, RoutePacket? remoteRoute,
        HashSet<Barotrauma.Items.Components.Steering> helms)
    {
        occupied.Clear();
        labels.Clear();
        interactions.Clear();
        batch.Begin(SpriteSortMode.Deferred, BlendState.NonPremultiplied, samplerState: GUI.SamplerState);
        legendBottom = DrawLegend(batch);
        if (HumanAIController.DebugAI && Screen.Selected is GameScreen)
        {
            if (selection.Target != 0)
            {
                DrawLocal(batch,cam,selection);
                var route = GameMain.Client == null ? DebugRoutes.Snapshot(selection) : remoteRoute;
                if (route.HasValue) { DrawPlan(batch, cam, route.Value, focused: true); }
                else { Panel(batch, $"#{selection.Target}  Waiting for route"); }
            }
            else if (GameMain.Client == null)
            {
                helms.RemoveWhere(static s => !s.AutoPilot || s.Item.Removed);
                foreach (var helm in helms)
                {
                    if (DebugRoutes.SteeringActive(helm))
                    { DrawPlan(batch, cam, DebugRoutes.Snapshot(new(helm.Item.ID, 0)), focused: false); }
                }
                foreach (var actor in Character.CharacterList)
                {
                    if (actor.IsVisible && !actor.IsDead && actor != Character.Controlled && actor.AIController is { Enabled: true })
                    { DrawPlan(batch, cam, DebugRoutes.Snapshot(new(actor.ID, 0)), focused: false); }
                }
            }
        }
        // Render labels after every segment, including segments of other plans.
        foreach (var label in labels) { Label(batch, label.At, label.Text, label.Color); }
        if (cam.Zoom > 0.65f)
        {
            if (MeshPreview.ShowInvalid)
            {
                foreach (var entry in MeshPreview.Rejections())
                {
                    var a = cam.WorldToScreen(entry.Line.A);
                    var b = cam.WorldToScreen(entry.Line.B);
                    var middle = (a+b)*0.5f;
                    if (!batch.GraphicsDevice.Viewport.Bounds.Contains(middle.ToPoint())) { continue; }
                    GUI.DrawLine(batch,a,b,Color.OrangeRed,width:4);
                    Label(batch,middle,$"{entry.Reason} #{entry.Id}",Color.OrangeRed);
                }
            }
            foreach (var gap in Gap.GapList)
            {
                if (gap.Removed || NavigationWorld.HiddenPassage(gap)) { continue; }
                var p = cam.WorldToScreen(gap.WorldPosition);
                if (!batch.GraphicsDevice.Viewport.Bounds.Contains(p.ToPoint())) { continue; }
                if (interactions.Contains(gap.ID) ||
                    gap.ConnectedDoor is { } door && interactions.Contains(door.Item.ID)) { continue; }
                if (gap.ConnectedDoor is { Impassable: true } barrier)
                {
                    if (MeshPreview.ShowInvalid)
                    { Label(batch,p,$"Impassable #{gap.ID} (#{barrier.Item.ID})",Color.Orange); }
                    continue;
                }
                var crew = MeshPreview.Profile;
                if (MeshPreview.TryGetLink(gap, out bool low))
                {
                    var style = NavigationMarkers.Resolve(new(NavigationLayer.Connection, NavigationMark.Gap,
                        gap.WorldPosition, InteractionId: gap.ID, RequiresCrouch: low));
                    if (low) { Label(batch, p, $"{style.Label} / Crouch", style.Color); }
                    else if (gap.ConnectedDoor is { CanBeTraversed: false }) { Label(batch, p, "Door", Color.Gold); }
                    continue;
                }
                if (gap.IsDisabled || gap.ConnectedWall != null && !NavigationWorld.OpenBreach(gap)) { continue; }
                float width = crew.Right - crew.Left;
                bool fits = gap.CanFitThrough(Math.Max(width, crew.RequiredOpening(gap))) ||
                    crew.Crouching() is AgentShape lowShape && gap.CanFitThrough(Math.Max(width, lowShape.RequiredOpening(gap)));
                string reason = !fits ? "Narrow" : MeshPreview.GapReason(gap,crew);
                Label(batch,p,MeshPreview.ShowInvalid ? $"{reason} #{gap.ID}" : reason,Color.OrangeRed);
            }
        }
        batch.End();
    }

    private static void DrawPlan(SpriteBatch batch, Camera cam, RoutePacket plan, bool focused)
    {
        var view = batch.GraphicsDevice.Viewport.Bounds;
        var origin = cam.WorldToScreen(plan.Position);
        var from = origin;
        string? last = null;
        string? upcoming = null;
        int changes = 0;
        var lastLabel = new Vector2(float.PositiveInfinity);
        for (int i = 0; i < plan.Points.Length; i++)
        {
            var world = plan.Points[i];
            var to = cam.WorldToScreen(world);
            byte encoded = i < plan.Actions.Length ? plan.Actions[i] : DebugRoutes.ActionMask;
            ushort id = i < plan.Interactions.Length ? plan.Interactions[i] : Entity.NullEntityID;
            var mark = NavigationMarkers.Action((NavAction)(encoded & DebugRoutes.ActionMask));
            bool crouch = (encoded & DebugRoutes.Crouched) != 0;
            bool oneWay = (encoded & DebugRoutes.OneWay) != 0;
            var style = NavigationMarkers.Resolve(new(NavigationLayer.Route, mark, world,
                TargetId: plan.Target, InteractionId: id, RequiresCrouch: crouch, OneWay: oneWay));
            string action = style.Label;
            if (id != Entity.NullEntityID) { action += $" #{id}"; }
            if (crouch && mark != NavigationMark.Crouch) { action += " / Crouch"; }
            if (oneWay) { action += " / One-way"; }
            if (id != Entity.NullEntityID) { interactions.Add(id); }
            if (focused && action != last && changes < 4)
            {
                upcoming = changes++ == 0 ? action : $"{upcoming}   >   {action}";
            }
            if (Math.Min(from.X, to.X) <= view.Width && Math.Max(from.X, to.X) >= 0 &&
                Math.Min(from.Y, to.Y) <= view.Height && Math.Max(from.Y, to.Y) >= 0)
            {
                var delta = to - from;
                float length = delta.Length();
                if (length >= 1)
                {
                    GUI.DrawLine(batch, from, to, Color.Black, width: focused ? 5 : 4);
                    GUI.DrawLine(batch, from, to, style.Color, width: focused ? 3 : 2);
                    if (length > 28)
                    {
                        var dir = delta / length;
                        var mid = (from + to) * 0.5f;
                        var side = new Vector2(-dir.Y, dir.X) * 4;
                        GUI.DrawLine(batch, mid - dir * 6 + side, mid, style.Color, width: 2);
                        GUI.DrawLine(batch, mid - dir * 6 - side, mid, style.Color, width: 2);
                    }
                }
                GUI.DrawRectangle(batch, to - new Vector2(3), new Vector2(6), style.Color, true);
                bool important = id != Entity.NullEntityID || oneWay || mark is NavigationMark.Ascend or NavigationMark.Drop;
                if (view.Contains(to.ToPoint()) && action != last && (focused || cam.Zoom >= 0.45f) &&
                    (important || Vector2.DistanceSquared(to, lastLabel) > 82 * 82))
                {
                    labels.Add((to + new Vector2(7, important && id == Entity.NullEntityID ? -26 : 10), action, style.Color));
                    lastLabel = to;
                }
            }
            last = action;
            from = to;
        }
        if (plan.Points.Length > 0)
        {
            var point = cam.WorldToScreen(plan.Points[0]);
            GUI.DrawRectangle(batch, point - new Vector2(6), new Vector2(12), Color.White, false, thickness: 2);
        }
        if (!focused && (!view.Contains(origin.ToPoint()) || cam.Zoom < 0.25f)) { return; }
        var entity = Entity.FindEntityByID(plan.Target);
        string name = entity is Character character ? character.Name : $"#{plan.Target}";
        string caption = $"{name}  |  {plan.Reason}";
        if (focused)
        {
            if (upcoming != null) { caption += $"\nPlan    {upcoming}"; }
            Panel(batch, caption);
        }
        else { labels.Add((origin + new Vector2(8, -55), caption, Color.White)); }
    }

    private static void Panel(SpriteBatch batch, string text)
    {
        float x = (batch.GraphicsDevice.Viewport.Width - GUIStyle.SmallFont.MeasureString(text).X - 12) / 2;
        Label(batch, new(x, legendBottom + 4), text, Color.White);
    }

    private static void Label(SpriteBatch batch, Vector2 position, string text, Color color)
    {
        var font = GUIStyle.SmallFont;
        var size = font.MeasureString(text) + new Vector2(12, 6);
        var viewport = batch.GraphicsDevice.Viewport;
        position.X = Math.Clamp(position.X, 0, Math.Max(0, viewport.Width - size.X));
        position.Y = Math.Clamp(position.Y, 0, Math.Max(0, viewport.Height - size.Y));
        for (int i = 0; i < 4; i++)
        {
            position = new Vector2(MathF.Round(position.X), MathF.Round(position.Y));
            var rect = new Rectangle(position.ToPoint(), size.ToPoint());
            if (rect.Bottom > viewport.Height) { return; }
            bool overlaps = false;
            foreach (var previous in occupied)
            {
                if (!previous.Intersects(rect)) { continue; }
                position.Y = previous.Bottom + 2;
                overlaps = true;
                break;
            }
            if (overlaps) { continue; }
            occupied.Add(rect);
            GUI.DrawRectangle(batch, position, size, backdrop, true);
            GUI.DrawString(batch, position + new Vector2(6, 3), text, color, font: font);
            return;
        }
    }

    private static float DrawLegend(SpriteBatch batch)
    {
        var font = GUIStyle.SmallFont;
        var legend = NavigationMarkers.Legend;
        int width = batch.GraphicsDevice.Viewport.Width;
        float top = Screen.Selected is SubEditorScreen ? GUI.IntScale(92) :
            NavigationWorld.Instance.IsEditorTest ? GUI.IntScale(56) : 8;
        const int padding = 8, swatch = 12, gap = 6;
        for (int first = 0; first < legend.Length;)
        {
            int end = first;
            float length = padding, height = swatch;
            while (end < legend.Length)
            {
                var size = font.MeasureString(legend[end].Label);
                float item = swatch + gap + size.X + padding;
                if (end > first && length + item > width - 16) { break; }
                length += item;
                height = Math.Max(height, size.Y);
                end++;
            }
            float x = (width - length) / 2;
            var box = new Vector2(length, height + padding * 2);
            GUI.DrawRectangle(batch, new Vector2(x, top), box, backdrop, true);
            occupied.Add(new Rectangle((int)x, (int)top, (int)box.X, (int)box.Y));
            x += padding;
            for (int i = first; i < end; i++)
            {
                var (label, color) = legend[i];
                float h = i >= (int)NavigationMark.Gap && i <= (int)NavigationMark.OneWay ? 3 : swatch;
                GUI.DrawRectangle(batch, new Vector2(x, top + padding + (height - h) / 2), new Vector2(swatch, h), color, true);
                x += swatch + gap;
                GUI.DrawString(batch, new Vector2(x, top + padding), label, Color.White, font: font);
                x += font.MeasureString(label).X + padding;
            }
            top += box.Y + 2;
            first = end;
        }
        return top;
    }
}
