using Barotrauma;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

public sealed partial class PathFindingOverhaul
{
    private static GUIButton? editorMeshButton, testMeshButton;
    private static bool showEditorMesh;

    private static GUIButton CreateMeshButton(RectTransform rect) => new(rect,"Show NavMesh")
    {
        Selected = showEditorMesh,
        OnClicked = (_,_) =>
        {
            showEditorMesh = !showEditorMesh;
            if (editorMeshButton != null) { editorMeshButton.Selected = showEditorMesh; }
            if (testMeshButton != null) { testMeshButton.Selected = showEditorMesh; }
            if (!showEditorMesh) { MeshPreview.Clear(); }
            return true;
        }
    };

    [HarmonyPatch(typeof(SubEditorScreen),"CreateUI")]
    private static class EditorMeshButtonCreated
    {
        static void Postfix(SubEditorScreen __instance) => InstallEditorMeshButton(__instance);
    }

    private static void InstallEditorMeshButton(SubEditorScreen editor)
    {
        var layout = editor.showEntitiesPanel?.Children.OfType<GUILayoutGroup>().FirstOrDefault();
        if (layout == null || editorMeshButton?.RectTransform.Parent == layout.RectTransform) { return; }
        if (editorMeshButton != null) { editorMeshButton.RectTransform.Parent = null; }
        editorMeshButton = CreateMeshButton(new RectTransform(new Vector2(1,0.1f),layout.RectTransform));
        editorMeshButton.RectTransform.SetAsFirstChild();
    }

    [HarmonyPatch(typeof(TestGameMode),"AddToGUIUpdateListGameModeSpecific")]
    private static class TestMeshButtonUpdate
    {
        static void Postfix()
        {
            if (!NavigationWorld.Instance.IsEditorTest || Screen.Selected != GameMain.GameScreen) { return; }
            testMeshButton ??= CreateMeshButton(new RectTransform(new Point(GUI.IntScale(144),GUI.IntScale(32)),
                GUI.Canvas,Anchor.TopCenter) { AbsoluteOffset = new Point(-GUI.IntScale(152),GUI.IntScale(8)) });
            testMeshButton.AddToGUIUpdateList();
        }
    }

    private static void RemoveTestMeshButton()
    {
        if (testMeshButton == null) { return; }
        testMeshButton.RectTransform.Parent = null;
        testMeshButton = null;
    }

    private static void RemoveEditorMeshButtons()
    {
        RemoveTestMeshButton();
        if (editorMeshButton != null) { editorMeshButton.RectTransform.Parent = null; editorMeshButton = null; }
        showEditorMesh = false;
    }
}
