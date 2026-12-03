# VexLibraries

Run builds, test suites, and packaging from the owning library directory.
The [library guide](README.md) lists the targets and installation commands.

## Library boundaries

- Guantune, GuanLog, and VexCommands are leaf libraries. GuanID may use
  GuanLog's public API. GuanTrain may use public Guantune and GuanLog APIs.
- Keep GuanID and GuanTrain independent of each other. If both need shared
  code, give it its own small library with a public API.
- Keep builds, tests, and packaging scoped to the owning library. Any sibling
  dependency must be an explicit, independently installable package.

Use conventional commits. Preserve existing file bytes and line endings
when moving files. Build robot targets with the PROS CLI.
