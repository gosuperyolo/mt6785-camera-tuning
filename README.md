# mt6785-camera-tuning

Turns the camera libraries of the Moto G60s (MT6785) into tuning files for libcamera (IPA `mtkisp50`, version 1 of its
format).

    python3 camera-tuning.py <folder with the original files> <output folder>

The first folder is searched with everything below it for the libraries of Android 12, builds S3RLS32.114-25-3 and
S3RLS32.114-25-13. Their names and checksums are in the script (`SOURCES`).

| camera | original files | output |
|---|---|---|
| OV64B40, main | `mot_lisbon_ov64b40_*`, `libCamera_motlisbonov64b40*` | `ov64b40.yaml` |
| OV16A1Q, front | `mot_lisbon_ov16a1q_*`, `libCamera_motlisbonov16a1q*` | `ov16a1q.yaml` |
| S5K5E9, macro | `mot_lisbon_s5k5e9_*`, `libCamera_motlisbons5k5e9*` | `s5k5e9.yaml` |
| S5K4H7, ultra wide | `mot_lisbon_s5k4h7_*`, `libCamera_motlisbons5k4h7*` | `s5k4h7.yaml` |

Some values of the main camera are used for the others too, so its files are always needed. `reference.json` holds what
the calibration of the single camera module starts from.

The files are on the vendor partition of the phone, in `lib64`. They are only read, nothing in them is executed. Files with
another content are refused. An output file that is up to date is not touched, and after an error the old one stays.

The exit code is 0 when all of them are there, 1 when one could not be made, and 2 for wrong arguments.

The original files belong to the manufacturer and are not part of this repository. What the script makes of them is for
the phone they come from.

Python 3, no further modules. MIT license, see `LICENSE`.
