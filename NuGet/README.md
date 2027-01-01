# PathFindingOverhaul.ReferenceAssemblies

API `3.0.0-preview.2` targets the PFO `2.2.1` runtime and matching API Core DLL.

Compile a .NET 8 Barotrauma plugin against [PathFinding Overhaul](https://github.com/NotAlwaysTrue/PathFindingOverhaul). This package contains six target-specific compiler references and the shared PathFindingOverhaul.Core reference for Barotrauma 1.15.40.0.

Add the package to your BaroPlugin project's `CsProjectSource/References.props`.

```xml
<ItemGroup>
  <PackageReference Include="PathFindingOverhaul.ReferenceAssemblies" Version="[3.0.0-preview.2]" PrivateAssets="all" />
</ItemGroup>
```

NuGet imports `build/PathFindingOverhaul.ReferenceAssemblies.targets`. It uses `PlatformName` (Windows, Linux or Mac) and `BuildTarget` (Client or Server) from the project to select the game reference alongside Core. Both stay out of the runtime output.

Rebuild API 2 callers for [API 3](https://github.com/NotAlwaysTrue/PathFindingOverhaul/blob/main/Docs/NavMeshQuery.md#migrating-to-api-3). Check validation status and handle terminal door waits before assuming a path reaches its goal.

Install the matching mod separately, load it above your plugin and declare the dependency in `filelist.xml`.

```xml
<Dependency identifier="pfo" names="PathFinding Overhaul" order="Above" />
```

## API guides

- [NavMeshQuery](https://github.com/NotAlwaysTrue/PathFindingOverhaul/blob/main/Docs/NavMeshQuery.md) covers asynchronous character and vessel queries. Version 1.1.11 adds single-request submission, passage exclusions and opt-in destructive paths. If you enable destruction, check `IsPartial` and revalidate `DestructionTarget` before acting. The caller controls tool use and replanning.
- [VesselNavigation](https://github.com/NotAlwaysTrue/PathFindingOverhaul/blob/main/Docs/VesselNavigation.md) covers game-thread routing and collision prediction.
- [Navigation markers](https://github.com/NotAlwaysTrue/PathFindingOverhaul/blob/main/Docs/NavigationMarkers.md) covers client overlays and custom markers.

## Build locally

Run the following command from the mod repository root. It builds all six projects and writes one package to `bin/Packages`.

```powershell
dotnet pack NuGet/PathFindingOverhaul.ReferenceAssemblies.csproj -c Release
```

## License

Original code and documentation are available under the [MIT License](https://github.com/NotAlwaysTrue/PathFindingOverhaul/blob/main/LICENSE). Third-party code and game assets remain subject to their own terms.

OrcaSolver.cs adapts RVO2-CS under Apache-2.0. The runtime mod ships Clipper2 under BSL-1.0 (Boost Software License). See the [third-party licenses](https://github.com/NotAlwaysTrue/PathFindingOverhaul/tree/main/Content).
