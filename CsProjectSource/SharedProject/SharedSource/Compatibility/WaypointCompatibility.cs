using System.Xml.Linq;
using Barotrauma;
using HarmonyLib;

namespace PathFindingOverhaul;

// Older releases removed untagged path entities before the campaign serialized the boat.
// Repair the campaign copy before IdRemap runs. The next ordinary save persists the graph.
[HarmonyPatch(typeof(SaveUtil), nameof(SaveUtil.LoadOwnedSubmarines))]
internal static class WaypointCompatibility
{
    static void Postfix(XDocument saveDoc, SubmarineInfo selectedSub, List<SubmarineInfo> __result)
    {
        var session = saveDoc.Root;
        if (session?.Attribute("selectedcontentpackagenames")?.Value.Split('|').Any(name =>
            name.Equals("PathFinding Overhaul", StringComparison.OrdinalIgnoreCase) ||
            name.Equals("Path Finding Overhaul", StringComparison.OrdinalIgnoreCase)) != true) { return; }
#if CLIENT
        // The server saves the upgraded campaign before distributing it to clients.
        if (session.GetAttributeBool("ismultiplayer", false)) { return; }
#endif
        var reported = new HashSet<string>();
        foreach (var info in __result.Prepend(selectedSub).Distinct())
        {
            if (info?.SubmarineElement is not XElement root || !Vessels(root).Any(MissingPaths)) { continue; }
            // The original XML may still be in use by the game's background hash task.
            var copy = new XElement(root);
            bool changed = false;
            foreach (var boat in Vessels(copy).Where(MissingPaths))
            {
                string? name = (string?)boat.Attribute("name");
                if (string.IsNullOrEmpty(name)) { continue; }
                try
                {
                    var templates = SubmarineInfo.SavedSubmarines.Where(s => s.Name == name && !s.IsFileCorrupted)
                        .Take(2).ToArray();
                    if (templates.Length == 1 && templates[0].SubmarineElement is XElement original &&
                        TryRestore(boat, original))
                    {
                        changed = true;
                        if (reported.Add(name)) { DebugConsole.NewMessage($"PathFindingOverhaul: restored vanilla waypoints for {name}."); }
                    }
                    else if (reported.Add(name))
                    {
                        DebugConsole.AddWarning($"PathFindingOverhaul: no matching waypoint graph for {name}. The saved layout was kept.");
                    }
                }
                catch (Exception ex)
                {
                    DebugConsole.AddWarning($"PathFindingOverhaul: could not restore waypoints for {name}: {ex.Message}");
                }
            }
            if (changed) { info.SubmarineElement = copy; }
        }
    }

    private static IEnumerable<XElement> Vessels(XElement root) => root.Descendants("LinkedSubmarine").Prepend(root);

    private static bool PlainPath(XElement point) =>
        ((string?)point.Attribute("spawn") ?? "Path") is "Path" or "Disabled" &&
        string.IsNullOrWhiteSpace((string?)point.Attribute("tags"));

    private static bool MissingPaths(XElement boat) => !boat.Elements("WayPoint").Any(PlainPath);

    private readonly record struct EntityKey(XName Type, string? Rect, string? Identifier,
        string? X, string? Y, string? Spawn, string? Tags);

    private static EntityKey Key(XElement e) => new(e.Name, (string?)e.Attribute("rect"), (string?)e.Attribute("identifier"),
        (string?)e.Attribute("x"), (string?)e.Attribute("y"), (string?)e.Attribute("spawn"), (string?)e.Attribute("tags"));

    internal static bool TryRestore(XElement boat, XElement original)
    {
        if (!MissingPaths(boat) || MissingPaths(original) || !boat.Elements("Hull").Any() ||
            (string?)boat.Attribute("name") != (string?)original.Attribute("name")) { return false; }

        // Entity IDs compact between rounds. Identify the layout and reference targets by geometry.
        static bool PartOfLayout(XElement e) => e.Name.LocalName is "Hull" or "Gap" or "Structure" ||
            e.Name == "WayPoint" && !PlainPath(e);
        var layout = boat.Elements().Where(PartOfLayout).ToLookup(Key);
        var templateLayout = original.Elements().Where(PartOfLayout).ToLookup(Key);
        if (layout.Count != templateLayout.Count || templateLayout.Any(g => layout[g.Key].Count() != g.Count())) { return false; }

        var source = original.Elements().Where(e => e.Attribute("ID") != null).ToDictionary(e => (int)e.Attribute("ID")!);
        var targets = boat.Elements().Where(e => e.Attribute("ID") != null).ToLookup(Key);
        int nextId = boat.Elements().Max(e => (int?)e.Attribute("ID") ?? 0);
        var ids = new Dictionary<int, int>();
        var additions = new List<XElement>();
        foreach (var point in original.Elements("WayPoint").Where(PlainPath))
        {
            if (++nextId >= Entity.ReservedIDStart) { return false; }
            ids.Add((int)point.Attribute("ID")!, nextId);
            var clone = new XElement(point);
            clone.SetAttributeValue("ID", nextId);
            additions.Add(clone);
        }

        static bool IsLink(XAttribute a) => a.Name.LocalName.StartsWith("linkedto", StringComparison.OrdinalIgnoreCase);
        XElement? Resolve(XElement entity)
        {
            var matches = targets[Key(entity)].Take(2).ToArray();
            return matches.Length == 1 ? matches[0] : null;
        }
        var backlinks = new List<(XElement Target, int Id)>();
        foreach (var point in additions)
        {
            foreach (var attr in point.Attributes().Where(a => IsLink(a) || a.Name.LocalName is "gap" or "ladders"))
            {
                int oldId = (int)attr;
                if (!source.TryGetValue(oldId, out var entity) ||
                    entity.Name != (attr.Name.LocalName switch { "gap" => "Gap", "ladders" => "Item", _ => "WayPoint" }))
                { return false; }
                if (!ids.TryGetValue(oldId, out int id))
                {
                    if ((int?)Resolve(entity)?.Attribute("ID") is not int targetId || targetId <= 0) { return false; }
                    id = targetId;
                }
                attr.SetValue(id);
            }
        }
        // Tagged points survived, but their links to the removed nodes did not.
        foreach (var marker in original.Elements("WayPoint").Where(w => !PlainPath(w)))
        {
            foreach (var link in marker.Attributes().Where(IsLink))
            {
                if (!ids.TryGetValue((int)link, out int id)) { continue; }
                if (Resolve(marker) is not XElement target) { return false; }
                backlinks.Add((target, id));
            }
        }

        // Commit only after every reference has a unique destination.
        boat.Add(additions);
        foreach (var group in backlinks.GroupBy(link => link.Target))
        {
            var links = group.Key.Attributes().Where(IsLink).ToArray();
            var values = links.Select(a => (int)a).Concat(group.Select(l => l.Id)).Distinct().ToArray();
            foreach (var attr in links) { attr.Remove(); }
            for (int i = 0; i < values.Length; i++) { group.Key.SetAttributeValue($"linkedto{i}", values[i]); }
        }
        return true;
    }
}
