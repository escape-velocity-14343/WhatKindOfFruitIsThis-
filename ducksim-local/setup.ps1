param()
$ErrorActionPreference = 'Stop'

$version = '2.1.1'
$library = Join-Path $PSScriptRoot "lib/ftclib-$version.jar"
if (Test-Path -LiteralPath $library) { return }

$gradleRoot = $env:GRADLE_USER_HOME
if (!$gradleRoot) { $gradleRoot = Join-Path $env:USERPROFILE '.gradle' }
$cache = Join-Path $gradleRoot "caches/modules-2/files-2.1/org.ftclib.ftclib/core/$version"
$artifact = $null
if (Test-Path -LiteralPath $cache) {
    $artifact = Get-ChildItem -LiteralPath $cache -Filter "core-$version.aar" -Recurse -File | Select-Object -First 1
}
$workspace = Join-Path ([IO.Path]::GetTempPath()) ("ducksim-ftclib-" + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $workspace | Out-Null
try {
    $archivePath = if ($artifact) { $artifact.FullName } else {
        $download = Join-Path $workspace 'core.aar'
        Invoke-WebRequest -Uri "https://repo.maven.apache.org/maven2/org/ftclib/ftclib/core/$version/core-$version.aar" -OutFile $download
        $download
    }
    $archive = [IO.Compression.ZipFile]::OpenRead($archivePath)
    try {
        $classes = $archive.GetEntry('classes.jar')
        if (!$classes) { throw 'The FTCLib AAR does not include classes.jar.' }
        New-Item -ItemType Directory -Path (Split-Path $library) -Force | Out-Null
        $staged = Join-Path $workspace 'classes.jar'
        [IO.Compression.ZipFileExtensions]::ExtractToFile($classes, $staged)
        Move-Item -LiteralPath $staged -Destination $library
    } finally {
        $archive.Dispose()
    }
} finally {
    Get-ChildItem -LiteralPath $workspace -File | Remove-Item
    Remove-Item -LiteralPath $workspace
}
