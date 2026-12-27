# Modern camera screen

The compact (536x240) on-road camera screen. `onroad-model`, `onroad-scene`,
`onroad-components`, `onroad-raster` and `onroad-ingest` are ported from
`openpilot/selfdrive/ui/onroad_native/crates` of `ajouatom/openpilot` at `7390c30`
(MIT, the license of this repository). The font in `openpilot/selfdrive/assets/onroad/fonts`
is under the OFL next to it.

    messages the UI received -> ingest -> UiSnapshot -> components -> Scene -> raster -> texture -> raylib

`onroad-view` is ours. It draws into a texture with the GL context raylib opened and restores
the GL state it changed. Without GLES 3 it draws the same picture on the CPU.

Take a later upstream change by applying the diff of the same file. `components/src/tokens.rs` is
generated from `tokens.json` upstream; do not edit either by hand. These parts differ on purpose:

| Part | Difference |
|---|---|
| `ingest` | Reads `openpilot-cereal` events the UI already decoded. Without the Parallax steering, OBD and road-camera curve speed fields, which our schema does not have. The junction label comes from `carState` and never states a side. |
| `ingest`, `components` | The camera limit of the stock navigation comes from `carState` when `carrotMan` has none and no phone navigation is connected. The compact sign carries `CAM` on its lower edge for a camera limit. |
| `raster` | Without the screen recorder, panel color correction and WebGL. |
| Not ported | `app`, `platform`, `recorder`, `replay`, `webgl`: the UI process owns the display, touch and recording. |
