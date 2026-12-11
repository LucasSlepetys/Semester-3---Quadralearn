# AI VALIDATION ONLY - optional development check, not a user bench test.
# This folder can be deleted without affecting firmware or the PC interfaces.
# No linking, execution, upload or hardware access.
# Each header is checked alone/twice, then all headers together, in C and C++.
param(
    [string]$CCompiler = '',
    [string]$CppCompiler = ''
)

$ErrorActionPreference = 'Stop'
$firmwareRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$libraryRoot = Join-Path $firmwareRoot 'lib'

function Find-Compiler([string]$ExplicitPath, [string]$Name) {
    if ($ExplicitPath) {
        if (-not (Test-Path -LiteralPath $ExplicitPath -PathType Leaf)) {
            throw "Compiler not found: $ExplicitPath"
        }
        return (Resolve-Path -LiteralPath $ExplicitPath).Path
    }
    $found = Get-Command $Name -ErrorAction SilentlyContinue
    if ($found) { return $found.Source }
    $fallback = Join-Path 'C:\msys64\mingw64\bin' $Name
    if (Test-Path -LiteralPath $fallback -PathType Leaf) { return $fallback }
    throw "Cannot find $Name. Supply -CCompiler and -CppCompiler with their full paths."
}

$cPath = Find-Compiler $CCompiler 'gcc.exe'
$cppPath = Find-Compiler $CppCompiler 'g++.exe'
$includeDirs = @(Get-ChildItem -LiteralPath $libraryRoot -Directory | ForEach-Object {
    $srcDir = Join-Path $_.FullName 'src'
    if (Test-Path -LiteralPath $srcDir -PathType Container) { $srcDir }
})
$headers = @($includeDirs | ForEach-Object { Get-ChildItem -LiteralPath $_ -Filter '*.h' -File } | Sort-Object Name)
if ($headers.Count -eq 0) { throw 'No public headers were found.' }
$includeArgs = @($includeDirs | ForEach-Object { '-I'; $_ })
$checks = 0
$originalPath = $env:PATH

try {
    # Prefer the compiler's own runtime DLLs over an active Python/Conda environment.
    $env:PATH = (Split-Path -Parent $cPath) + ';' + (Split-Path -Parent $cppPath) + ';' + $originalPath
    foreach ($language in @('c', 'c++')) {
        $compiler = if ($language -eq 'c') { $cPath } else { $cppPath }
        $standard = if ($language -eq 'c') { '-std=c11' } else { '-std=c++11' }
        $flags = @('-x', $language, $standard, '-Wall', '-Wextra', '-Werror', '-pedantic', '-fsyntax-only')
        foreach ($header in $headers) {
            $source = '#include "' + $header.Name + '"' + "`n" + '#include "' + $header.Name + '"' + "`n"
            # Reserved headers have no declarations yet; C still needs a nonempty unit.
            $source += "typedef int header_check_translation_unit;`n"
            $source | & $compiler @flags @includeArgs '-'
            if ($LASTEXITCODE -ne 0) { throw "Header check failed: $($header.Name) ($language). See compiler output above." }
            $checks++
        }
        $combined = ($headers | ForEach-Object { '#include "' + $_.Name + '"' }) -join "`n"
        $combined += "`ntypedef int header_check_translation_unit;`n"
        $combined | & $compiler @flags @includeArgs '-'
        if ($LASTEXITCODE -ne 0) { throw "Combined header check failed ($language). See compiler output above." }
        $checks++
    }
}
finally {
    $env:PATH = $originalPath
}

Write-Host "AI VALIDATION PASS: $checks compile-only checks for $($headers.Count) headers in C and C++."
Write-Host 'This checks declarations/includes only. No locomotion behaviour, linking or hardware was tested.'
