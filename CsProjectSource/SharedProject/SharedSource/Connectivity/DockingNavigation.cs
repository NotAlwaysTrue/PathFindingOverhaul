using System.Reflection;
using System.Reflection.Emit;
using Barotrauma;
using Barotrauma.Items.Components;
using HarmonyLib;
using Microsoft.Xna.Framework;

namespace PathFindingRework;

internal sealed partial class NavigationWorld
{
    private sealed record DockingPassage(Hull Room, Gap Hatch, Gap Middle, Hull Other);
    internal readonly record struct DockingExit(Hull Approach, Gap Hatch, PassageAnchor Anchor, Gap? Middle);

    private readonly Dictionary<Hull, DockingPassage> dockingPassages = new();

    internal void ConnectDockingPassage(DockingPort port)
    {
        if (frozen) { InvalidateOutsideGaps(); }
        if (!frozen || !port.Docked || port.DockingTarget is not { Docked: true } peer || peer.DockingTarget != port ||
            !dockingAnchors.TryGetValue(port, out var first) || !dockingAnchors.TryGetValue(peer, out var second)) { return; }
        if (first.Gap.linkedTo.OfType<Hull>().FirstOrDefault(h => !h.ShouldBeSaved && !h.Removed) is not Hull a ||
            second.Gap.linkedTo.OfType<Hull>().FirstOrDefault(h => !h.ShouldBeSaved && !h.Removed) is not Hull b || a == b) { return; }
        var middle = port.Item.linkedTo.Concat(peer.Item.linkedTo).OfType<Gap>()
            .FirstOrDefault(g => !g.ShouldBeSaved && !g.Removed && g.linkedTo.Contains(a) && g.linkedTo.Contains(b));
        if (middle == null || dockingPassages.ContainsKey(a) || dockingPassages.ContainsKey(b)) { return; }
        dockingPassages.Add(a, new(first.Hull, first.Gap, middle, b));
        dockingPassages.Add(b, new(second.Hull, second.Gap, middle, a));
    }

    internal void RemoveDockingPassage(Hull hull)
    {
        if (dockingPassages.Remove(hull, out var passage))
        {
            dockingPassages.Remove(passage.Other);
            InvalidateOutsideGaps();
        }
    }

    internal bool IsDockingPassage(Hull? hull) => hull != null && dockingPassages.ContainsKey(hull);

    // A character in a newly created docking hull can start on either side's baked mesh.
    // The game's temporary hulls and middle gap describe the live approach to each hatch.
    internal IEnumerable<DockingExit> DockingExits(Hull hull, AgentShape shape, float width)
    {
        if (!dockingPassages.TryGetValue(hull, out var passage)) { yield break; }
        if (Exit(hull, passage, null) is { } local) { yield return local; }
        if (Usable(passage.Middle, width, shape) && dockingPassages.TryGetValue(passage.Other, out var other) &&
            Exit(passage.Other, other, passage.Middle) is { } remote) { yield return remote; }

        DockingExit? Exit(Hull approach, DockingPassage side, Gap? middle)
        {
            if (side.Room.Removed || !Usable(side.Hatch, width, shape, ignoreDoorAccess: true)) { return null; }
            var room = Geometry(RegionKey.Room(side.Room), shape);
            foreach (var anchor in SideAnchors(room,side.Hatch,shape))
            {
                if (Reachable(anchor.Face,shape)) { return new(approach,side.Hatch,anchor,middle); }
            }
            return null;
        }
    }
}

[HarmonyPatch(typeof(DockingPort), nameof(DockingPort.Lock))]
internal static class DockingPassageLocked
{
    static void Postfix(DockingPort __instance)
    {
        if (NavigationSettings.Core) { NavigationWorld.Instance.ConnectDockingPassage(__instance); }
    }
}

[HarmonyPatch(typeof(Hull), nameof(Hull.Remove))]
internal static class DockingPassageRemoved
{
    static void Prefix(Hull __instance) => NavigationWorld.Instance.RemoveDockingPassage(__instance);
}

// The return order normally finishes as soon as the character's coordinate frame changes.
// The attachment's temporary hull can already use the destination submarine's frame.
[HarmonyPatch]
internal static class ReturnThroughDockingPassage
{
    static IEnumerable<MethodBase> TargetMethods()
    {
        yield return AccessTools.DeclaredMethod(typeof(AIObjectiveReturn), "Act");
        yield return AccessTools.DeclaredMethod(typeof(AIObjectiveReturn), "CheckObjectiveState");
    }

    static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        var submarine = AccessTools.PropertyGetter(typeof(Character), nameof(Character.Submarine));
        var target = AccessTools.PropertyGetter(typeof(AIObjectiveReturn), nameof(AIObjectiveReturn.Target));
        var compare = AccessTools.DeclaredMethod(typeof(ReturnThroughDockingPassage), nameof(ReturnFrame));
        var code = instructions.ToList();
        for (int i = 0; i < code.Count; i++)
        {
            var instruction = code[i];
            if (i + 2 < code.Count && instruction.Calls(submarine) && code[i + 1].opcode == OpCodes.Ldarg_0 && code[i + 2].Calls(target))
            {
                yield return new CodeInstruction(OpCodes.Ldarg_0).MoveLabelsFrom(instruction);
                yield return new CodeInstruction(OpCodes.Call, compare);
            }
            else { yield return instruction; }
        }
    }

    private static Submarine? ReturnFrame(Character character, AIObjectiveReturn objective) =>
        NavigationSettings.Crew && character.Submarine == objective.Target && NavigationWorld.Instance.IsDockingPassage(character.CurrentHull)
            ? null : character.Submarine;
}
