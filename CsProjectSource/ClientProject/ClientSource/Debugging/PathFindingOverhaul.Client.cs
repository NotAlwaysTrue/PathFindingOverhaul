using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingOverhaul;

public sealed partial class PathFindingOverhaul
{
    private const double PacketLifetime = 1.6;
    private static Selection selection;
    private static RoutePacket? remoteRoute;
    private static double localUntil, routeUntil;
    private static readonly HashSet<Steering> helms = new();
    private static bool showingHelms;

    private static bool MatchesSelection(ushort target, uint generation) =>
        HumanAIController.DebugAI && selection.Target != 0 && target == selection.Target && generation == selection.Generation;

    static partial void InitPlatform()
    {
        Network.RegisterHandler<DebugHeader, LocalPacket>(DebugHeader.Local, data =>
        {
            if (MatchesSelection(data.Target,data.Generation))
            { NavigationDisplay.Local = data; localUntil = Timing.TotalTime + PacketLifetime; }
        });
        Network.RegisterHandler<DebugHeader, RoutePacket>(DebugHeader.Route, data =>
        {
            if (MatchesSelection(data.Target,data.Generation))
            { remoteRoute = data; routeUntil = Timing.TotalTime + PacketLifetime; }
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
        NavigationWorld.Instance.PrepareEditorTest(main);
    }

    static partial void DisposePlatform()
    {
        MeshPreview.ShowInvalid = false;
        MeshPreview.DisposeRenderer();
        NavigationMarkers.Clear();
        helms.Clear();
        RemoveEditorMeshButtons();
        if (selection.Target != 0) { Select(0); }
    }

    static partial void ResetPlatform() { selection = new(0, selection.Generation + 1); remoteRoute = null; NavigationDisplay.Local = null; showingHelms = false; helms.Clear(); MeshPreview.Clear(); RemoveTestMeshButton(); }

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
        if (mode == "invalid")
        {
            MeshPreview.ShowInvalid = !MeshPreview.ShowInvalid;
            MeshPreview.Clear();
            Console.NewMessage($"Rejected NavMesh supports: {(MeshPreview.ShowInvalid ? "on" : "off")}");
            return;
        }
        if (mode == "cost")
        {
            string[] names = ["flood","combat","fire","pressure","total","off"];
            int index = Array.IndexOf(names,args.ElementAtOrDefault(1)?.ToLowerInvariant());
            if (index < 0) { Console.NewMessage("navmesh cost flood | combat | fire | pressure | total | off"); }
            else { NavigationDisplay.Layer = index; }
            return;
        }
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
        else if (!ushort.TryParse(mode, out id)) { Console.NewMessage("navmesh select | clear | invalid | <entity ID>"); return; }
        Select(id);
    }

    internal static (bool ClearLocal,bool ClearRoute,bool Retry) Expiry(double now,double local,double route) =>
        (now >= local, now >= route, now >= Math.Max(local,route));

    private static void Select(ushort id)
    {
        selection = new(id, selection.Generation + 1);
        localUntil = routeUntil = Timing.TotalTime + PacketLifetime;
        NavigationDisplay.Local = null;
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
            if (selection.Target != 0 && GameMain.Client != null)
            {
                var expiry = Expiry(Timing.TotalTime,localUntil,routeUntil);
                if (expiry.ClearLocal) { NavigationDisplay.Local = null; }
                if (expiry.ClearRoute) { remoteRoute = null; }
                if (expiry.Retry) { Select(selection.Target); }
            }
            if (ShowNavigationMesh && Screen.Selected is GameScreen or SubEditorScreen &&
                Screen.Selected.Cam is Camera cam)
            {
                MeshPreview.Update(cam, selection.Target == 0 ? null : Entity.FindEntityByID(selection.Target) as Character);
            }
            else { MeshPreview.Clear(); }
        }
    }

    private static bool ShowNavigationMesh => HumanAIController.DebugAI ||
        showEditorMesh && (Screen.Selected is SubEditorScreen || NavigationWorld.Instance.IsEditorTest);

    [HarmonyPatch(typeof(GameScreen), nameof(GameScreen.DrawMap))]
    private static class GameDebugOverlay
    {
        static void Postfix(GameScreen __instance, SpriteBatch spriteBatch)
        {
            if (Screen.Selected != __instance || !ShowNavigationMesh) { return; }
            MeshPreview.DrawFill(spriteBatch.GraphicsDevice,__instance.Cam);
            spriteBatch.Begin(SpriteSortMode.Deferred, BlendState.NonPremultiplied, transformMatrix: __instance.Cam.Transform);
            MeshPreview.DrawConnections(spriteBatch, __instance.Cam);
            spriteBatch.End();
        }
    }

    [HarmonyPatch(typeof(Submarine), nameof(Submarine.DrawFront))]
    private static class EditorDebugOverlay
    {
        static void Postfix(SpriteBatch spriteBatch, bool editing)
        {
            if (!editing || Screen.Selected is not SubEditorScreen editor || !ShowNavigationMesh) { return; }
            spriteBatch.End();
            MeshPreview.DrawFill(spriteBatch.GraphicsDevice,editor.Cam);
            spriteBatch.Begin(SpriteSortMode.BackToFront, BlendState.NonPremultiplied, transformMatrix: editor.Cam.Transform);
            MeshPreview.DrawConnections(spriteBatch, editor.Cam);
        }
    }

    [HarmonyPatch]
    private static class NavigationOverlay
    {
        static IEnumerable<System.Reflection.MethodBase> TargetMethods()
        {
            yield return AccessTools.DeclaredMethod(typeof(GameScreen), nameof(GameScreen.Draw));
            yield return AccessTools.DeclaredMethod(typeof(SubEditorScreen), nameof(SubEditorScreen.Draw));
        }

        static void Postfix(Screen __instance, SpriteBatch spriteBatch)
        {
            if (Screen.Selected == __instance && ShowNavigationMesh) { NavigationDisplay.Draw(spriteBatch, __instance.Cam, selection, remoteRoute, helms); }
        }
    }
}
