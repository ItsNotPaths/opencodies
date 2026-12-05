# rb-rowser

Richard Burns Rally (PC, 2004) in the browser: a native rewrite of its car physics, its cars, textures and
stages exported to standard formats, driven online against ghosts. Bring your own copy of the game.

## Layout

- `scene/`: the frame scene types of `docs/scene.md`, the standard for assets, levels and drawing.
- `import/`: `rbr-import <game> <out>`, the game's files to glb, dds, levels and the car dataset.
- `sim/`: the car sim. No files, no game values.
- `loader/`: the importer's forms files into sim values, for the host (libforms); a level as one standard glb too.
- `levelgen/`: `rbr-levelgen <out.glb>`, a test ground as one standard glb level.

Odin dev-2026-10 (`mise.toml`), as openwavu, so code moves between the two.

## Build

Tools from `mise.toml` (Odin, cmake, ninja), plus git and a C compiler.

```
./download-deps.sh   # vendor/: forms, and Unicorn 2.1.4 trimmed to x86
./copy-opencodies.sh # vendor/opencodies: the world's Zig sim, from ../opencodies at its last commit
./build.sh           # the vendored libraries, then build/rbr-import and build/rbr-levelgen
odin test tests -vet -strict-style
```

## Data

- `physics.rbz`: plain zip. Per car `Physics/<car>/common.lsp`, surface `gravel|tarmac|snow.lsp`,
  `r_*.lsp` setup ranges and torque curve, `setups/d_*.lsp` default setups. S-expression text.
