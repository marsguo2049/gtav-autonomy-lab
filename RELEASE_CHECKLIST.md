# Release checklist

## Completed for the local publication candidate

- [x] Separate candidate directory; original workspace left intact.
- [x] GPL-3.0 license retained.
- [x] Upstream repositories and citations documented.
- [x] GTA files, save games, archives and generated datasets excluded.
- [x] Compiled binaries, build caches, dumps and raw logs excluded.
- [x] API-key/token/private-key pattern scan: no matches.
- [x] Local account/path scan: no private identity matches; the only initial
      false positives were GTA model names containing `surfer`.
- [x] Experimental `GoToWaypoint` source removed from the stable candidate.
- [x] C++ project source/resource references present.
- [x] Python AST parsing passed for all included Python files.
- [x] Main Python entry points import and expose `--help` successfully.
- [x] Repository is small enough for normal Git: no forbidden artifacts and no
      large files.

## Post-publication follow-up

- [ ] Perform a clean native build using only documented dependency inputs.
- [ ] Run the Python pytest suite in the publication environment.
- [x] Create the Git repository and inspect the exact staged diff.
- [x] Push the reviewed source-only repository to GitHub.
- [x] Review the GitHub rendering, file list, license and public visibility.

The repository was published publicly after explicit owner approval on
2026-08-24. Subsequent releases should repeat the artifact, identity and secret
scans in this checklist before they are pushed.
