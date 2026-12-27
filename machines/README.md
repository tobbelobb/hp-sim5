# Machine catalogue

The [catalogue](catalog.json) pairs each scene and line-layering choice with
an RRF virtual SD config, a Klipper config and the available compiled prints.
The scene's `machine:catalog` nickname identifies it even when an experiment
copies the scene to another directory. Use [the Python reader](__init__.py)
or [the JavaScript reader](catalog.js) to select a variant.

## Adding a machine to Autocal

1. Give the nominal, unlayered machine a nickname equal to the scene's
   `machine_type`. Put CLI aliases on that entry too. For example, `hp5r` and
   `hp5_pulley_reduced` select `hangprinter_5_pulley_reduced`. Add the layered
   entry for the same scene with its own firmware paths.
2. Select or add a `sweep_profiles` entry for that type. `axes` lists the RRF
   M584 motion axes in cable order. The drivers run from 40.0 upwards.
   Anchor indices start at zero. `carrying_anchors` support the load,
   `must_be_fixed_anchors` stay in the fixed set, and
   `nonpositive_fixed_anchors` may only hold or reel in while fixed.
   Omitted lists are empty. The two optional scales tune the collector's
   default fixed target and measured travel.
3. For a new type, update the Python `MachineType` enum and dataset schema.
   Run `npm run check`. The selection tests check each alias, both firmware
   paths, M584 drivers, M669 anchors and sweep constraints. The print journey
   exercises the paired profiles on both simulator backends.

Several scenes can use the same controller. For example, the worn HP4 scene
uses the ordinary HP4 sweep profile. An explicit firmware config or experiment
scene still overrides its own defaults. The catalogue supplies no measured
anchor coordinates, calibrated spool data or simulator observations to the fit.
