# rb-rowser

Richard Burns Rally (PC, 2004) in the browser: a native rewrite of its car physics, its cars, textures and
stages exported to standard formats, driven online against ghosts. Bring your own copy of the game.

## Layout

- `scene/`: the frame scene types of `docs/scene.md`, the standard for assets, levels and drawing.
- `import/`: `rbr-import <game> <out>`, the game's files to glb, dds, levels and the car dataset.
- `sim/`: the car sim. No files, no game values.

Odin dev-2026-10 (`mise.toml`), as openwavu, so code moves between the two.

## Data

- `physics.rbz`: plain zip. Per car `Physics/<car>/common.lsp`, surface `gravel|tarmac|snow.lsp`,
  `r_*.lsp` setup ranges and torque curve, `setups/d_*.lsp` default setups. S-expression text.
