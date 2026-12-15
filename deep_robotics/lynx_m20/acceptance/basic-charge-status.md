# M20 Pro Charging status

Preserves the existing charge status stream and adds a read-only observation in `info`. Separates missing and stale feedback from real raw state, preserves zero codes and reports nonzero fault codes without guessing an enum or dock presence.

## Remaining device validation

Confirm which native codes correspond to idle, docking and charging with actual recordings. This branch never writes a charging command.
