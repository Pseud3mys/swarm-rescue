# Crée (ou met à jour) une Release GitHub par étape à partir des tags etape-* et de docs/releases/<tag>.md.
# Prérequis : GitHub CLI (winget install GitHub.cli), puis `gh auth login`. Les tags doivent être poussés.
#   powershell -File perf/publier_releases.ps1
$ErrorActionPreference = "Stop"
$repo = "Pseud3mys/swarm-rescue"
# gh fraîchement installé : le terminal ouvert avant l'installation ne l'a pas dans son PATH
if (-not (Get-Command gh -ErrorAction SilentlyContinue)) {
    foreach ($p in @("C:\Program Files\GitHub CLI", "$env:LOCALAPPDATA\Programs\GitHub CLI")) {
        if (Test-Path "$p\gh.exe") { $env:Path += ";$p"; break }
    }
}
Set-Location (Split-Path -Parent $PSScriptRoot)
foreach ($f in Get-ChildItem docs/releases/etape-*.md | Sort-Object Name) {
    $tag = $f.BaseName
    $titre = (Get-Content $f -TotalCount 1 -Encoding UTF8) -replace '^##\s*', ''
    $ErrorActionPreference = "Continue"      # « release not found » est le cas normal avant la création
    $null = gh release view $tag --repo $repo 2>&1
    $existe = ($LASTEXITCODE -eq 0)
    $ErrorActionPreference = "Stop"
    if ($existe) {
        gh release edit $tag --repo $repo --title "$titre" --notes-file $f.FullName
    } elseif ($tag -eq "etape-5-maj-collisions") {
        gh release create $tag --repo $repo --title "$titre" --notes-file $f.FullName --latest --verify-tag
    } else {
        gh release create $tag --repo $repo --title "$titre" --notes-file $f.FullName --latest=false --verify-tag
    }
}
gh release list --repo $repo
