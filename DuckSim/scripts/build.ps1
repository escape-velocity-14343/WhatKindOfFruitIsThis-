param([switch]$Package, [switch]$Test)
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
Set-Location (Join-Path $PSScriptRoot '..')

$javaRoot = $env:JAVA_HOME
if (!$javaRoot) {
    $version = & java -XshowSettings:properties -version 2>&1 | ForEach-Object { "$_" }
    $javaRoot = ($version | Select-String '^    java.home = (.+)$').Matches[0].Groups[1].Value
}
function JdkTool($name) {
    $path = Join-Path $javaRoot "bin/$name.exe"
    if (!(Test-Path -LiteralPath $path)) { throw "Missing $name in $javaRoot. Set JAVA_HOME to a JDK 25 or newer." }
    $path
}

$build = Join-Path (Get-Location) 'build'
$intermediate = Join-Path $build ([Guid]::NewGuid().ToString('N'))
$classes = Join-Path $intermediate 'classes'
$inputDir = Join-Path $intermediate 'input'
New-Item -ItemType Directory -Force $classes,$inputDir | Out-Null
try {
    $sources = Get-ChildItem src,vendor/pedro -Recurse -Filter '*.java' | ForEach-Object FullName
    & (JdkTool javac) --release 25 -encoding UTF-8 -d $classes @sources
    Copy-Item examples/RobotCode.java $classes
    New-Item -ItemType Directory -Force "$classes/META-INF" | Out-Null
    Copy-Item vendor/pedro/LICENSE "$classes/META-INF/LICENSE-pedro.txt"
    $jar = Join-Path $inputDir 'DuckSim.jar'
    & (JdkTool jar) --create --file $jar --main-class ducksim.App -C $classes .
    Copy-Item $jar (Join-Path $build 'DuckSim.jar') -Force
    if ($Test) {
        $testClasses = Join-Path $intermediate 'tests'
        New-Item -ItemType Directory $testClasses | Out-Null
        & (JdkTool javac) --release 25 -encoding UTF-8 -cp $jar -d $testClasses tests/Smoke.java
        & (JdkTool java) -ea -cp "$jar;$testClasses" ducksim.Smoke
    }
    if ($Package) {
        $packageDir = Join-Path $intermediate 'package'
        & (JdkTool jpackage) --type app-image --name DuckSim --app-version 0.6.0 --vendor 'Escape Velocity' --input $inputDir --main-jar DuckSim.jar --main-class ducksim.App --dest $packageDir --add-modules java.desktop,jdk.compiler,jdk.zipfs --jlink-options '--strip-debug --no-man-pages --no-header-files' --java-options '--enable-native-access=ALL-UNNAMED'
        Copy-Item examples/ftc-project (Join-Path $packageDir 'DuckSim/FTC Starter') -Recurse
        $archive = Join-Path $build 'DuckSim-Windows.zip'
        Compress-Archive -LiteralPath (Join-Path $packageDir 'DuckSim') -DestinationPath $archive -Force
        Write-Host "Windows app: $archive"
    }
    Write-Host "Java app: $(Join-Path $build 'DuckSim.jar')"
} finally {
    $resolved = (Resolve-Path -LiteralPath $intermediate).Path
    if ($resolved.StartsWith($build + [IO.Path]::DirectorySeparatorChar, [StringComparison]::OrdinalIgnoreCase)) {
        Remove-Item -LiteralPath $resolved -Recurse -Force
    }
}
