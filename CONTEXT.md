---
title: "FARRedux"
type: mod-record
description: "Performance-optimized KSP 1.12.5 fork of Ferram Aerospace Research Continued (v0.17 Maxwell base) targeting KSPBurst voxelization, lower GC pressure, and drop-in FerramAerospaceResearch compatibility."
status: fork
version: "0.17.0.0"
repo: "git@github-ksp:rafonium/FARRedux.git"
---

# FARRedux — Mod Record Contract (L2)

One job: maintain, optimize, build, test, and package **FAR Redux**, a drop-in KSP 1.12.5 performance fork of `KSPModStewards/Ferram-Aerospace-Research` (GPLv3).

## Inputs
- Reference (every run): `../../_shared/ksp-1.12.5-rules.md`
- Reference (every run): `../../_shared/git-github-policy.md`
- Working (this run): `FerramAerospaceResearch/`, `FerramAerospaceResearch.Base/`, `ferramGraph/`
- Working (this run): `GameData/FerramAerospaceResearch/`
- Working (tests): `KspTests/FerramAerospaceResearch.UnitTests/`
- Working (plan): `docs/OPTIMIZATION_PLAN.md`

Do NOT load: sibling mods under `../`, workspace `../../dist/`, `Unity/`, or scratch `work/` directories.

## Invariants
1. Keep assembly names (`FerramAerospaceResearch`, `FerramAerospaceResearch.Base`, `ferramGraph`), `[KSPAssembly("FerramAerospaceResearch", ...)]`, and `GameData/FerramAerospaceResearch/` drop-in compatible with FAR-aware mods (`Trajectories`, `B9_Aerospace_ProceduralWings`, `MechJeb2`, MM `:NEEDS[FerramAerospaceResearch]`).
2. Preserve upstream GPLv3 `LICENSE` and upstream attribution (`ferram4`, `dkavolis`, `KSPModStewards`) untouched.
3. Dependencies in KSP: `ModuleManager`, `ModularFlightIntegrator`, `KSPCommunityFixes` (>= 1.36.0), and `000_KSPBurst`.

## Process
1. Edit C# sources under `FerramAerospaceResearch/`, `FerramAerospaceResearch.Base/`, and `ferramGraph/`.
2. Build and PE-verify via `.\ksp-dev.cmd build FARRedux -Configuration Release` from `D:\Game\ksp-mod-dev`.
3. Run fast offline unit tests via `.\ksp-dev.cmd dotnet test forks\FARRedux\KspTests\FerramAerospaceResearch.UnitTests\FerramAerospaceResearch.UnitTests.csproj --configuration Release` (requires `en-US` / invariant culture for formatting/config round-trip tests on non-US Windows locales).
4. Stage for live testing only per `../../_shared/ksp-1.12.5-rules.md` (note: FAR requires its full `GameData/FerramAerospaceResearch/` configs/shaders/RealChuteLite, so standalone `-Target gamedata -ConfirmGameDataDeploy` + `sync-mods.ps1` requires explicit user approval).

## Outputs
- Release tree -> `../../dist/FARRedux/GameData/FerramAerospaceResearch/`
- Standalone Git repo -> `git@github-ksp:rafonium/FARRedux.git` (`main`, with `upstream` -> `KSPModStewards/Ferram-Aerospace-Research`)

## Check
`.\ksp-dev.cmd build FARRedux` passes `Mono.Cecil` verification (`Net_4_0`, `net48`, zero leaked KSP DLLs), `FerramAerospaceResearch.UnitTests` passes, and `git status` shows no untracked binaries or `work/` files.
