# Command Scheduler

This folder preserves the command scheduler layer that was removed from the
`firmware/qwerty` PROS project. It is kept as a source archive and is not part
of the qwerty build.

The original header groups are preserved under `include/`:

- `CommandScheduler/`
- `Commands/`
- `Subsystems/`
- `Triggers/`

Some application-specific commands still refer to qwerty types, so this folder
is not currently packaged as a standalone PROS template.
