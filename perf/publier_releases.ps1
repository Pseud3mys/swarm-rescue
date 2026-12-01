# Crée (ou met à jour) une Release GitHub par étape à partir des tags etape-* et de docs/releases/<tag>.md.
# Prérequis : GitHub CLI (winget install GitHub.cli), puis `gh auth login`. Les tags doivent être poussés.
#   powershell -File perf/publier_releases.ps1
$ErrorActionPreference = "Stop"
$repo = "Pseud3mys/swarm-rescue"
Set-Location (Split-Path -Parent $PSScriptRoot)
foreach ($f in Get-ChildItem docs/releases/etape-*.md | Sort-Object Name) {
    $tag = $f.BaseName
    $titre = (Get-Content $f -TotalCount 1) -replace '^##\s*', ''
    $existe = $false
    gh release view $tag --repo $repo *> $null
    if ($LASTEXITCODE -eq 0) { $existe = $true }
    if ($existe) {
        gh release edit $tag --repo $repo --title "$titre" --notes-file $f.FullName
    } elseif ($tag -eq "etape-5-maj-collisions") {
        gh release create $tag --repo $repo --title "$titre" --notes-file $f.FullName --latest --verify-tag
    } else {
        gh release create $tag --repo $repo --title "$titre" --notes-file $f.FullName --latest=false --verify-tag
    }
}
gh release list --repo $repo
