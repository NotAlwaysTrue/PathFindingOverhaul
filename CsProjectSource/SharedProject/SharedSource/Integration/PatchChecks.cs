using System.Reflection;
using System.Runtime.CompilerServices;
using HarmonyLib.Public.Patching;

namespace PathFindingOverhaul;

internal static class PatchChecks
{
    // HarmonyX exposes the registered patches directly. Read only the counts,
    // without building a Patches snapshot and a distinct collection of owners.
    // Never cache patch presence across requests or posture changes.
    internal static bool Patched(MethodInfo method) =>
        PatchManager.GetPatchInfo(method) is { } info &&
        (info.prefixes.Length != 0 || info.postfixes.Length != 0 || info.transpilers.Length != 0 ||
         info.finalizers.Length != 0 || info.ilmanipulators.Length != 0);

    // Delegates are immutable. A combined delegate is a new key even if its
    // last Method and Target are identical to the original game's callback.
    private sealed class Invocation(Delegate callback)
    {
        internal readonly bool Single = callback.GetInvocationList().Length == 1;
    }

    private static readonly ConditionalWeakTable<Delegate, Invocation> invocations = new();
    internal static bool Single(Delegate callback) =>
        invocations.GetValue(callback, static key => new Invocation(key)).Single;
}
