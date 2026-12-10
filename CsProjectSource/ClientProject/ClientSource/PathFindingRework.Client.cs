using Barotrauma;
using Barotrauma.Items.Components;
using Barotrauma.Plugins;
using HarmonyLib;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingRework;

public sealed partial class PathFindingRework
{
    private static Selection selection;
    private static RoutePacket? remoteRoute;
    private static readonly HashSet<Steering> helms = new();
    private static bool showingHelms;


    static partial void InitPlatform()
    {
        Network.RegisterHandler<DebugHeader, RoutePacket>(DebugHeader.Route, data =>
        {
            if (HumanAIController.DebugAI && selection.Target != 0 && data.Target == selection.Target && data.Generation == selection.Generation) { remoteRoute = data; }
        });
        if (GameMain.SubEditorScreen != null) { InstallEditorMeshButton(GameMain.SubEditorScreen); }
    }

    // TestSubmarine restores the editor's layer visibility after StartRound.
    // The submarine and its crew at this point belong to the test session.
    [HarmonyPatch(typeof(SubEditorScreen),"TestSubmarine")]
    private static class SubEditorTestStarted
    {
        static void Postfix() => PrepareSubEditorTest();
    }

    static partial void PrepareSubEditorTest()
    {
        if (Screen.Selected != GameMain.GameScreen || GameMain.GameSession?.GameMode is not TestGameMode ||
            Level.Loaded != null || Submarine.MainSub is not { } main) { return; }
        LegacyNavigationPoints.RemoveNavigationPoints(null);
        NavigationWorld.Instance.PrepareEditorTest(main);
    }

    static partial void DisposePlatform()
    {
        helms.Clear();
        RemoveEditorMeshButtons();
        if (selection.Target != 0) { Select(0); }
    }

    static partial void ResetPlatform() { selection = new(0, selection.Generation + 1); remoteRoute = null; showingHelms = false; helms.Clear(); MeshPreview.Clear(); RemoveTestMeshButton(); }

    [HarmonyPatch(typeof(Steering), "UpdateAutoPilot")]
    private static class TrackActiveHelm
    {
        static void Postfix(Steering __instance)
        {
            if (showingHelms) { helms.Add(__instance); }
        }
    }

    private static void SelectDebugRoute(string[] args)
    {
        string? mode = args.FirstOrDefault()?.ToLowerInvariant();
        if (mode == "clear") { Select(0); return; }
        if (!HumanAIController.DebugAI) { Console.NewMessage("Enable debugai to see the NavMesh and select a route."); return; }
        ushort id;
        if (mode == "select")
        {
            var cam = Screen.Selected?.Cam;
            if (cam == null) { return; }
            var p = cam.ScreenToWorld(PlayerInput.MousePosition);
            var targets = Character.CharacterList.Cast<Entity>().Concat(Item.ItemList.Where(i => i.GetComponent<Steering>() != null));
            id = targets.Where(e => Vector2.DistanceSquared(e.WorldPosition, p) < 250 * 250).MinBy(e => Vector2.DistanceSquared(e.WorldPosition, p))?.ID ?? 0;
        }
        else if (!ushort.TryParse(mode, out id)) { Console.NewMessage("navmesh select | clear | <entity ID>"); return; }
        Select(id);
    }

    private static void Select(ushort id)
    {
        selection = new(id, selection.Generation + 1);
        remoteRoute = null;
        if (GameMain.Client != null) { Network.Send(DebugHeader.Subscribe, selection); }
    }

    [HarmonyPatch(typeof(GameMain), "Update")]
    private static class DebugAiSelection
    {
        static void Postfix()
        {
            bool show = HumanAIController.DebugAI && GameMain.Client == null && Screen.Selected is GameScreen;
            if (show != showingHelms)
            {
                showingHelms = show;
                helms.Clear();
                if (show) { helms.UnionWith(Powered.PoweredList.OfType<Steering>().Where(s => s.AutoPilot)); }
            }
            if (selection.Target != 0 && (!HumanAIController.DebugAI || Entity.FindEntityByID(selection.Target) == null)) { Select(0); }
            bool showMesh = Screen.Selected is SubEditorScreen || NavigationWorld.Instance.IsEditorTest
                ? showEditorMesh : HumanAIController.DebugAI;
            if (showMesh && Screen.Selected is GameScreen or SubEditorScreen && Screen.Selected.Cam is Camera cam)
            {
                if (selection.Target == 0) { MeshPreview.UpdateDefault(cam); }
                else { MeshPreview.Update(cam, DebugShape()); }
            }
            else { MeshPreview.Clear(); }
        }
    }

    [HarmonyPatch(typeof(GameScreen), nameof(GameScreen.DrawMap))]
    private static class GameDebugOverlay
    {
        static void Postfix(GameScreen __instance, SpriteBatch spriteBatch)
        {
            bool showMesh = NavigationWorld.Instance.IsEditorTest ? showEditorMesh : HumanAIController.DebugAI;
            if (Screen.Selected != __instance || (!showMesh && !HumanAIController.DebugAI)) { return; }
            spriteBatch.Begin(SpriteSortMode.Deferred, BlendState.NonPremultiplied, transformMatrix: __instance.Cam.Transform);
            if (showMesh) { DrawNavigationLayer(spriteBatch,__instance.Cam); }
            if (HumanAIController.DebugAI) { DrawRoutes(spriteBatch,__instance.Cam); }
            spriteBatch.End();
        }
    }

    [HarmonyPatch(typeof(Submarine), nameof(Submarine.DrawFront))]
    private static class EditorDebugOverlay
    {
        static void Postfix(SpriteBatch spriteBatch, bool editing)
        {
            if (showEditorMesh && editing && Screen.Selected is SubEditorScreen editor) { DrawNavigationLayer(spriteBatch,editor.Cam); }
        }
    }

    private static AgentShape DebugShape()
    {
        var agent = NavigationWorld.Instance.CrewShape;
        if (Entity.FindEntityByID(selection.Target) is Character c && c.AIController is AIController ai)
        { agent = AgentShape.ForCharacter(ai); }
        var vessel = Entity.FindEntityByID(selection.Target) switch
        { Submarine sub => sub, Item item => item.GetComponent<Steering>()?.ControlledSub, _ => null };
        if (vessel != null) { var b = vessel.GetDockedBorders(); agent = new(b.Left, b.Y - b.Height, b.Right, b.Y, false, vessel); }
        return agent;
    }

    private static void DrawNavigationLayer(SpriteBatch spriteBatch, Camera cam)
    {
        var view = cam.WorldView;
        var agent = DebugShape();
        float width = Math.Max(1, 1 / cam.Zoom);
        static Vector2 DrawPos(Vector2 v) => new(v.X, -v.Y);
        void Line(Vector2 a, Vector2 b, Color color, float w) => GUI.DrawLine(spriteBatch, DrawPos(a), DrawPos(b), color, width: w);
        bool InView(Rectangle r) => r.Right >= view.Left && r.Left <= view.Right && r.Y >= view.Y - view.Height && r.Y - r.Height <= view.Y;
        MeshPreview.Draw(spriteBatch, cam);
        foreach (var gap in Gap.GapList)
        {
            if (!InView(gap.WorldRect) || NavigationWorld.HiddenPassage(gap)) { continue; }
            var pos = gap.WorldPosition;
            var (label, color) = GapStyle(gap,agent);
            var dir = (gap.IsHorizontal ? Vector2.UnitY : Vector2.UnitX) * gap.Size / 2;
            Line(pos - dir, pos + dir, color, width * 2);
            if (cam.Zoom > 0.6f) { GUI.DrawString(spriteBatch, DrawPos(pos), label, Color.White); }
        }
    }

    private static void DrawRoutes(SpriteBatch spriteBatch,Camera cam)
    {
        if (selection.Target != 0)
        {
            var target = Entity.FindEntityByID(selection.Target);
            if (GameMain.Client == null && DebugRoutes.Helm(target) is Steering helm)
            { DrawHelmRoute(spriteBatch,cam,helm); return; }
            var route = GameMain.Client != null ? remoteRoute : DebugRoutes.Snapshot(selection);
            if (route is RoutePacket selected)
            {
                if (target is Submarine || target is Item it && it.GetComponent<Steering>() != null)
                { DrawHelmSegments(spriteBatch,cam,selected.Position,null,selected.Points,null,selected.Reason); }
                else { DrawRoute(spriteBatch, cam, selected); }
            }
        }
        else if (GameMain.Client == null && Screen.Selected is GameScreen)
        {
            helms.RemoveWhere(static s => !s.AutoPilot || s.Item.Removed);
            foreach (var helm in helms)
            { if (DebugRoutes.SteeringActive(helm)) { DrawHelmRoute(spriteBatch,cam,helm); } }
            foreach (var actor in Character.CharacterList)
            {
                if (actor.IsVisible && !actor.IsDead && actor != Character.Controlled && actor.AIController is { Enabled: true })
                { DrawRoute(spriteBatch, cam, DebugRoutes.Snapshot(new Selection(actor.ID, 0))); }
            }
        }
    }

    private static void DrawHelmRoute(SpriteBatch batch, Camera cam, Steering helm)
    {
        var path = DebugRoutes.SteeringActive(helm) ? helm.SteeringPath : null;
        var hold = DebugRoutes.SteeringActive(helm) ? helm.posToMaintain : null;
        DrawHelmSegments(batch,cam,helm.ControlledSub?.WorldPosition ?? helm.Item.WorldPosition,
            hold == null && path is { Finished:false, Unreachable:false } ? path : null,null,hold,DebugRoutes.HelmStatus(helm));
    }

    private static void DrawHelmSegments(SpriteBatch batch, Camera cam, Vector2 origin, SteeringPath? path,
        Vector2[]? snapshot, Vector2? hold, string status)
    {
        var view = cam.WorldView;
        float unit = 1 / cam.Zoom;
        bool Visible(Vector2 a,Vector2 b) => Math.Min(a.X,b.X) <= view.Right && Math.Max(a.X,b.X) >= view.Left &&
            Math.Min(a.Y,b.Y) <= view.Y && Math.Max(a.Y,b.Y) >= view.Y-view.Height;
        static Vector2 DrawPos(Vector2 p) => new(p.X,-p.Y);
        int first = path?.CurrentIndex ?? 0;
        int count = hold.HasValue ? 1 : path?.Nodes.Count ?? snapshot?.Length ?? 0;
        Vector2 previous = origin;
        Vector2? current = null;
        for (int i=first; i<count; i++)
        {
            var point = hold ?? (path != null ? path.Nodes[i].WorldPosition : snapshot![i]);
            if (Visible(previous,point) && previous != point)
            { GUI.DrawLine(batch,DrawPos(previous),DrawPos(point),Color.DeepSkyBlue,width:3*unit); }
            if (i == first) { current = point; }
            else if (Visible(point,point))
            { GUI.DrawRectangle(batch,DrawPos(point)-new Vector2(3*unit),new Vector2(6*unit),Color.DeepSkyBlue,isFilled:true); }
            previous = point;
        }
        if (current is Vector2 at && Visible(at,at))
        { GUI.DrawRectangle(batch,DrawPos(at)-new Vector2(5*unit),new Vector2(10*unit),Color.Lime,isFilled:true); }
        if (Visible(origin,origin))
        { GUI.DrawString(batch,DrawPos(origin)+new Vector2(8,-40)*unit,status,Color.DeepSkyBlue,Color.Black); }
    }

    private static (string Label, Color Color) GapStyle(Gap gap, AgentShape agent)
    {
        float clearance = Math.Max(agent.Right - agent.Left, agent.RequiredOpening(gap));
        if (!gap.CanFitThrough(clearance)) { return ("Narrow", Color.OrangeRed); }
        if (!NavigationWorld.Usable(gap, clearance, agent)) { return ("Blocked", Color.OrangeRed); }
        if (gap.ConnectedDoor is not { CanBeTraversed: false }) { return ("Open", Color.Lime); }
        return agent.Actor == null ? ("Conditional", Color.Gray) : ("Door", Color.Gold);
    }

    private static void DrawRoute(SpriteBatch spriteBatch, Camera cam, RoutePacket data)
    {
        float unit = 1f / cam.Zoom;
        static Vector2 DrawPos(Vector2 p) => new(p.X, -p.Y);
        Vector2 prev = data.Position;
        for (int i = 0; i < data.Points.Length; i++)
        {
            Vector2 point = data.Points[i];
            GUI.DrawLine(spriteBatch, DrawPos(prev), DrawPos(point), Color.Yellow, width: 2 * unit);
            if (cam.Zoom > 0.45f && i < data.Actions.Length && (i == 0 || data.Actions[i] != data.Actions[i - 1]))
            {
                string action = ((NavAction)data.Actions[i]).ToString();
                if (i < data.Interactions.Length && data.Interactions[i] != 0) { action += $" #{data.Interactions[i]}"; }
                GUI.DrawString(spriteBatch, DrawPos(point) + new Vector2(5 * unit, 0), action, Color.Yellow, Color.Black);
            }
            prev = point;
        }
        // Draw the current waypoint last so short or overlapping segments cannot obscure it.
        for (int i = data.Points.Length - 1; i >= 0; i--)
        {
            float size = (i == 0 ? 9 : 5) * unit;
            var p = DrawPos(data.Points[i]) - new Vector2(size / 2);
            GUI.DrawRectangle(spriteBatch, p, new Vector2(size), i == 0 ? Color.Lime : Color.Yellow, isFilled: true);
        }
        GUI.DrawString(spriteBatch, DrawPos(data.Position) + new Vector2(8, -24) * unit, data.Reason, Color.White, Color.Black);
    }
}
