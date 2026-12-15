# PathFindingOverhaul.ReferenceAssemblies

Compile a .NET 8 Barotrauma plugin against [PathFinding Overhaul](https://github.com/NotAlwaysTrue/PathFindingOverhaul). This package contains six compiler reference assemblies for Barotrauma 1.15.38.1.

Add the package to your BaroPlugin project's `CsProjectSource/References.props`.

```xml
<ItemGroup>
  <PackageReference Include="PathFindingOverhaul.ReferenceAssemblies" Version="1.1.6" PrivateAssets="all" />
</ItemGroup>
```

NuGet imports `build/PathFindingOverhaul.ReferenceAssemblies.targets`. It uses `PlatformName` (Windows, Linux or Mac) and `BuildTarget` (Client or Server) from the project to select one reference. The reference stays out of the runtime output.

Install the matching mod separately, load it above your plugin and declare the dependency in `filelist.xml`.

```xml
<Dependency identifier="pfo" names="PathFinding Overhaul" order="Above" />
```

To build the package from the mod repository root, run the following command. It builds all six projects and writes one package to `bin/Packages`.

```powershell
dotnet pack NuGet/PathFindingOverhaul.ReferenceAssemblies.csproj -c Release
```
