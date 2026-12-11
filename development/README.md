# development/

Files from the MOON build that lived only on the Windows laptop: CAD for the
3D-printed parts, the actuator schematic, and one sketch that never made it
into `archive/`. Nothing here is built or tested by CI.

## cad/

Printable parts and their sources, copied as-is from the laptop's
`MOON 3D Prints` folder and Downloads (Apr to Sep 2026).

- `.scad`: OpenSCAD sources (`dsgc_helix_v5`, `antenna_extender`)
- `.stl`: exported meshes. The `Part Studio 1 - Part N` files are Onshape
  exports; `Part Studio 1 (2026-08-26).stl` is an earlier export of the same
  studio that was saved separately.
- `CE3MAX_updated_version_feeder_base.3mf`: Cura project for the Creality
  Ender-3 Max
- `Fim de Curso - KW12-3.stp`: vendor model of the KW12-3 limit switch

Sliced `.gcode` and the Cura installer are left out on purpose: the gcode is
specific to one printer and slicer profile, and either is regenerated from
the files here.

## docs/

- `actuator-schematic.html`: the MOON / Yaw Actuator wiring schematic
  (Sep 2026, open in a browser). It predates the controller_final wiring in
  `WIRING.md`, which wins where the two differ.
- `circuit_image.png`: Cirkit Designer wiring diagram of the IMU-era build
  (Uno, L298N, MPU-style IMU, three buttons, buzzer), the hardware
  the abandoned `firmware/actuator_v1_imu/` was written for
- `Azimuth_Protractor-Page.pdf`: a printable azimuth protractor
- `cantenna-feed-mount-v2-drawing.pdf`: drawing of the Cantenna Feed
  Mount V2 assembly (Jul 2026)

## firmware/actuator_v1_imu/

`actuator_v1.ino` from 2026-09-18: an abandoned experiment that added an
IMU (`Imu.h`) and a buzzer (`Buzzer.h`) to actuator_v1. It is not a newer
version of `archive/actuator_v1/`; the design went a different way. Those
headers and the `Config.h` it was built with were not next to it on the
laptop, so it does not compile on its own and `tools/syntax_check.sh` does
not scan this folder. Kept for reference only.
