# M20 Pro Native localization status

Adds a read-only `localization_status` query backed by cached native reports. Exposes the raw vendor code and a finite raw confidence value, and distinguishes missing, stale and malformed reports. It leaves reliability and confidence scale unverified.

## Remaining device validation

Compare the source with an actual localized and unlocalized M20 Pro. Vendor state-code semantics and the confidence scale still need confirmation.
