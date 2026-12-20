# Maintaining this release repo

This is a curated public export, not the working repo. It holds what someone needs to
build and run a step_servo and the Push-T SCARA. Engineering notes, bench logs, reviews
and datasets stay private.

| Artifact | Canonical home | Published where |
|---|---|---|
| Schematic, PCB, BOM, Gerbers | EasyEDA Pro project | OSHWLab |
| Firmware, SCARA scripts, notebooks | private working repo | here, via `release/export.sh` |
| Printable parts | CAD tool | Printables |
| Models and datasets | Hugging Face (`ToleranceStack`) | Hugging Face |

Do not develop here. Change the working repo, run `release/export.sh` there (it rewrites
`firmware/`, `scara/`, `training/`, `hardware/` and `docs/` in this folder), review the
diff, then commit and push. `README.md`, `MAINTAINING.md` and the licenses are edited
here directly.
