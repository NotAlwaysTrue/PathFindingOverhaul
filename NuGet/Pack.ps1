# Run from any directory with PowerShell 7 and the .NET SDK.
param([string]$ExpectedVersion)

$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
$mod = 'PathFindingOverhaul'
$id = "$mod.ReferenceAssemblies"
$project = "$PSScriptRoot/$id.csproj"
$projectXml = [xml](Get-Content -LiteralPath $project -Raw)
$version = $projectXml.Project.PropertyGroup.PackageVersion
if (!$version) { throw "Cannot read PackageVersion from $project" }
if ($ExpectedVersion -and $ExpectedVersion -cne $version) {
    throw "Requested '$ExpectedVersion' does not match $id $version."
}
$manifest = [xml](Get-Content -LiteralPath "$root/filelist.xml" -Raw)
# NuGet prerelease labels do not belong in the game's numeric modversion.
$runtimeVersion = ($version -split '-', 2)[0]
if ($manifest.contentpackage.modversion -cne $runtimeVersion) {
    throw "PackageVersion $version does not match filelist.xml."
}

dotnet pack $project -m:1 -c Release -o "$root/bin/Packages" | Out-Host
if ($LASTEXITCODE) { throw "Pack failed for $project" }

$package = "$root/bin/Packages/$id.$version.nupkg"
$zip = [IO.Compression.ZipFile]::OpenRead($package)
try {
    $reader = [IO.StreamReader]::new($zip.GetEntry("$id.nuspec").Open())
    try { $spec = [xml]$reader.ReadToEnd() } finally { $reader.Dispose() }
    $metadata = $spec.package.metadata
    if ($metadata.id -cne $id -or $metadata.version -cne $version -or
        $metadata.repository.url -cne 'https://github.com/NotAlwaysTrue/PathFindingOverhaul' -or
        $spec.GetElementsByTagName('dependency').Count) {
        throw "Unexpected package metadata in $package"
    }
    if ($env:GITHUB_ACTIONS -eq 'true' -and $metadata.repository.commit -ne $env:GITHUB_SHA) {
        throw "Package repository commit does not match the workflow commit."
    }

    $dlls = @($zip.Entries | Where-Object FullName -like '*.dll')
    if ($dlls.Count -ne 7 -or !$zip.GetEntry("assemblies/PathFindingOverhaul.Core.dll") -or !$zip.GetEntry("build/$id.targets") -or
        !$zip.GetEntry('lib/net8.0/_._') -or !$zip.GetEntry('README.md') -or
        ($zip.Entries.FullName -match '^(content|ref/|runtimes/|tools/)')) {
        throw "Unexpected package assets in $package"
    }

    $core = $zip.GetEntry('assemblies/PathFindingOverhaul.Core.dll').Open()
    try {
        $ref = "$root/PathFindingOverhaul.Core/obj/Release/net8.0/ref/PathFindingOverhaul.Core.dll"
        if ((Get-FileHash -InputStream $core).Hash -ne (Get-FileHash -LiteralPath $ref).Hash) {
            throw "Core reference assembly mismatch in $package"
        }
    } finally { $core.Dispose() }

    foreach ($platform in 'Windows','Linux','Mac') {
        foreach ($side in 'Client','Server') {
            $dll = "$mod$side.dll"
            $entry = $zip.GetEntry("assemblies/$platform/$dll")
            if (!$entry) { throw "Missing $platform/$dll in $package" }
            $source = "$root/CsProjectSource/obj/$platform$side/$platform/Release/net8.0/ref/$dll"
            $stream = $entry.Open()
            try {
                if ((Get-FileHash -InputStream $stream).Hash -ne (Get-FileHash -LiteralPath $source).Hash) {
                    throw "Reference assembly mismatch for $platform/$dll in $package"
                }
            } finally { $stream.Dispose() }
        }
    }
} finally { $zip.Dispose() }

Get-FileHash -LiteralPath $package
