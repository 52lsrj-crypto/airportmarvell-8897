# Releases

[**V1.1.0 · AirportMarvell · macOS 12–26**](RELEASE_NOTES.md) · [Changelog](../CHANGELOG.md)

One build per system range: macOS 12, 13, 14.0, 14.4, 15.2 and 26. Only the macOS 12 range has run on hardware, through V1.0.0; the V1.1.0 Monterey build matches that binary slot for slot. The 13, 14, 15 and 26 builds passed build, layout, symbol and package checks; the 26 build was also compared slot by slot against the shipping macOS 26 kernel collection.

## Earlier

[**V1.0.0 · AirportMarvell · Monterey · WPA2-Enterprise**](RELEASE_NOTES.md) · [Changelog](../CHANGELOG.md)

The Monterey build booted on a Surface Pro 4. Switching to a saved WPA2-Enterprise network restored HTTPS connectivity. Gateway ping remained unanswered. Six concurrent downloads ran for 60 seconds without triggering TX BA protection.

## Experimental packages

| Version | Date | Changes |
|---|---|---|
| [fix20](fix20.md) | 2026-12-10 | Added `install.sh` and corrected the manual installation and rollback steps. The driver is unchanged. |
| [fix20](../CHANGELOG.md#fix20--2026-12-07) | 2026-12-07 | Fixed WPA2-Personal joins when macOS supplies an empty key. |
| fix19 | 2026-12-03 | Updated bilingual documentation, anonymized test notes and included the firmware notice. |
| [fix19](../CHANGELOG.md#fix19--2026-11-24) | 2026-11-24 | Corrected RX ring rollover. One hour of local HTTP traffic completed without a stall. |

Repacked archives kept the original filenames. The December 10 edition of `Marvell8897AirportItlwm-fix20.zip` includes the installer.
