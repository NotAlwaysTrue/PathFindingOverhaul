# Publish PathFindingOverhaul.ReferenceAssemblies

[Run the NuGet workflow](https://github.com/NotAlwaysTrue/PathFindingOverhaul/actions/workflows/nuget.yml) manually from GitHub Actions. Each run builds one .NET 8 package from this repository with the .NET 10 SDK. It includes six compiler references for Barotrauma 1.15.40.0. See [README.md](README.md) for the consumer setup.

## One-time setup

1. Put [nuget.yml](../.github/workflows/nuget.yml) on the default branch to enable manual dispatch. Keep the workflow and package sources together on each release branch.
2. In [GitHub Environments](https://github.com/NotAlwaysTrue/PathFindingOverhaul/settings/environments), create `nuget`, allow only the exact release branch name `main` and add the environment secret `NUGET_USER`. Use your personal nuget.org profile name, even if the package owner is an organization.
3. In [nuget.org Trusted Publishing](https://www.nuget.org/account/trustedpublishing), select the intended package owner and add a GitHub policy. Use the following values.

| Field | Value |
|---|---|
| Repository owner | `NotAlwaysTrue` |
| Repository | `PathFindingOverhaul` |
| Workflow file | `nuget.yml` |
| Environment | `nuget` |
| Package ID / glob | `PathFindingOverhaul.ReferenceAssemblies` |
| Scope | Allow new packages and versions for the first publish. Allow new versions only afterward. |

Only the publish job can request the short-lived API key via [NuGet Trusted Publishing](https://learn.microsoft.com/en-us/nuget/nuget-org/trusted-publishing). No stored API key is needed.

## Run a release

1. Check `PackageVersion` in [the package project](PathFindingOverhaul.ReferenceAssemblies.csproj) and update the [package README](README.md). Match the API package version to both Core versions and `NavMeshQuery.ApiVersion`. Set `ApiMajor` to the API major. Match the runtime version in `CsProjectSource/BuildData.props` to `modversion` in `filelist.xml`. PFO 2.2.1 ships API 3.0.0-preview.2. Confirm the package owner, license terms and the availability of the intended version on nuget.org. Verify that the package declares MIT and includes LICENSE.
2. Select **Actions > NuGet reference assemblies > Run workflow**. Leave `publish_version` empty for a build-only run. Download the `reference-package` artifact and compare its SHA-256 with the run summary if testing locally.
3. To publish, choose the intended branch under **Use workflow from** (for example, `main`) and enter the exact `PackageVersion` without a leading `v`. The run pins checkout to the selected commit, verifies the package repository SHA, compares the six game references and the Core reference with the compiler outputs and verifies the artifact checksum before uploading. A version mismatch or duplicate push fails the run. Pushes, tags and releases never start the workflow.
4. After indexing, restore the version shown in the [package README](README.md) from nuget.org in a plugin that directly references PFO. Build it for both Client and Server. AdvancedAIFramework binds PFO at runtime and its template needs no PFO package reference.

For a local build with the same checks, run `./NuGet/Pack.ps1` in PowerShell 7. The package stays in `bin/Packages`. Local builds never upload files.
