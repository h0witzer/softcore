# Softcore

Real-time soft bodies for CAD assemblies: springs, rubber boots, hoses, gripper fingers and cloth.

You model every part straight, the way it is made. Softcore reads its mesh and its material, and then the part
bends, squashes and swings live while the assembly moves. It works from the shape alone: no features, no
names, no "this is a spring" setting. The motion is meant to look right at viewport speed. It is not a stress
analysis and never reports a stress.

## Play with it

**In the browser:** <https://h0witzer.github.io/softcore/>. Drag any soft part. There is a hose, a gripper, a
boot, two lamp springs, a cloth to drop on things, and a board where you draw your own canvas wing with battens
and watch it fly. The two cloth scenes need a browser with WebGPU (current Chrome or Edge) and a real graphics
card; the others run on the processor.

![The six scenes of the page](docs/page.png)

**In SolidCraft:** a test build of the app with soft parts in real assemblies. On Windows, download
`solidcraft-softcore-windows-x64.zip` from the [latest release](https://github.com/h0witzer/softcore/releases/latest),
unpack it and start `solidcraft.exe`. It installs nothing. It is an experiment and not a SolidCraft release, so please
report its trouble here and not to SolidCraft. It is not signed: if Windows says "Windows protected your PC", choose
**More info**, then **Run anyway**.

On other systems, build the experimental branch
[`softcore-parts`](https://github.com/h0witzer/solidcraft/tree/softcore-parts) from source:

```sh
git clone --branch softcore-parts --depth 1 https://github.com/h0witzer/solidcraft
cd solidcraft
cargo run --release -p solidcraft
```

SolidCraft's own [building.md](https://github.com/h0witzer/solidcraft/blob/softcore-parts/docs/building.md) says
what a build needs. The first one takes a while.

Then open one of the assemblies in [`designs`](designs) (they are in the zip too):

- **Balanced arm on its springs:** ten soft parts. Three springs carry the arm.
- **Shock absorber with a weight:** 54 kg on one spring.
- **Shock absorber**, **Rubber boot**, **Hose on an arm**, **Soft gripper**.

![The balanced arm in SolidCraft](docs/arm-in-solidcraft.png)

Wait until the notice about measuring is gone (up to 15 seconds for the arm). Then:

- **Drag a part.** Stiff parts move by their joints and the soft ones follow. Soft parts can be pulled too.
- **Assemble > Motion > Forces** makes it run by itself: weight pulls, springs push back, and you pull against
  them. Turn it off and everything is back where the design has it. Nothing is saved.
- **Your own part:** right-click a component, **Make Soft**, and give it a joint on one or two of its faces.
  Soft rubber is 1 to 5 MPa.
- **Your own cables:** right-click a cable, **Make Soft**. It needs a round section, two anchors and a set length. Its two
  anchors hold it, and it bends and swings between them.

## Known trouble

- Long parts work in SolidCraft (springs, boots, hoses, fingers). Balls and chunky rubber blocks do not yet; the
  gripper on the page shows the method for those.
- A soft part pushes only on the two parts that hold it, so friction does not carry anything there yet.
- Stiff parts do not push on each other, except by joint limits.
- A soft cable is held at two places only: it does not slide through a stay in between. Cables do not touch each other or
  the parts yet, and flat ones stay stiff.
- Speed is measured on one desktop only: 12 cores, RTX 3090. The balanced arm takes about 4.5 cores.

[`docs/SPEC.md`](docs/SPEC.md) has the whole plan, how it works, every measurement against paper, and what is
missing.

## What to look at in a review

- `src/fine.rs`: the straight part is filled with small cubes and solved once. That gives the stiffness of about
  40 slices along it.
- `src/chain.rs`: the slices run live, all solved together in each step, with contact and friction.
- `src/part.rs`: the one door for an application. `Soft::lean` says what a part will do to its two holds, so that
  the joint solver can solve both as one. `Soft::follow` then moves it.
- `gpu/`: cloth on the graphics card, after the Neural Deformable Optimizer.
- In the SolidCraft branch: `crates/dynamics/src/system/live.rs` (the joint solver, one step at a time) and
  `crates/ui-egui/src/viewport_forces.rs` (the two tied together).

Please report what breaks as an [issue](https://github.com/h0witzer/softcore/issues): the design, what you pulled, and what
happened.

```sh
cargo test --release      # the checks against paper
sh demo/build.sh          # builds the page: target/softcore-demo.html (needs the wasm32-unknown-unknown target and Python)
```

## License

MIT or Apache-2.0, at your choice, except the folder `gpu`. That one is a new implementation of
[NeDO](https://github.com/zhojyu/nedo) by Zhou, Zhou, Cao, Macklin and Chen, and its code is
under Apache-2.0 alone; see [`gpu/NOTICE`](gpu/NOTICE).

**The cloth network is for non-commercial use only.** The file `gpu/net/cloth.net` was trained on from NeDO's published
weights, and their author asks that those be treated as
[non-commercial, for research only](https://github.com/zhojyu/nedo/issues/3), because of the motion data they
were trained on. That also goes for whatever contains the file: the demo page, `softcore-demo.html` in the releases, and
anything you build with the `gpu` crate. Until 31 December 2026 this page said Apache-2.0 for the network too, which was wrong.
The hoses, boots, springs, grippers and cables don't use it, nor does the SolidCraft test build.

SolidCraft is a project of its own, by [its maintainers](https://github.com/tangency-labs/solidcraft).
