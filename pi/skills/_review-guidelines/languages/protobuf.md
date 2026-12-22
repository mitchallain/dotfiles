# Protobuf Preferences

- Follow AIP-180 / AIP-185 backward-compatibility rules; flag wire or JSON breaking changes (reused tags, type changes, field/enum removals or renames, moving fields into/out of `oneof`, changed defaults) as **High**.
- Removed fields and enum values must `reserved` both tag number and name.
- Include a `*_UNSPECIFIED = 0` sentinel value in enums.
