# Documentation rules

- Use a CLI workspace example with one node type per crate and graph wiring in YAML. Show only shipped commands, flags, and paths. Keep runtime-API construction in tests.
- Quote figures exactly as printed in their shipped benchmark package. Cite that package. Do not round a number or publish one without its evidence.
- State supported behavior, limitations, and what to do. Do not turn user docs into project history. Keep privacy and dash ledgers from growing. Removal of shipped claims or assets needs a maintainer ruling.
- Edit literals by hand and run the doc pins that parse them. If a changed README claim leaves a contradictory stale phrase, add it to `public_surface_phrases.txt`.

Run `./tools/scripts/check_public_surface.sh --self-test` and `./tools/scripts/check_public_surface.sh` from the repo root.
