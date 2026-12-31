# Soft parts in SolidCraft

Status: draft, 2026-12-30. Five assemblies move live inside SolidCraft, the balanced arm with its ten soft parts
among them, on an experimental branch of a fork
([`softcore-parts`](https://github.com/h0witzer/solidcraft/tree/softcore-parts)). The solver is a separate crate (this
repository). It is developed with the permission of SolidCraft's maintainer. None of it is part of SolidCraft yet.

## What runs in SolidCraft now

On the branch, from SolidCraft 0.78.0:

- `soft.set`, `soft.clear` and `soft.list`; Make Soft, Make Stiff and Stiffness in a component's right-click menu.
  A part made stiff keeps its stiffness for when it is made soft again. One that nothing says the stiffness of asks for it.
- The joint rule: only the joint that places a soft part counts in the assembly. Without it the shock is
  locked; with it the rod goes through its whole stroke.
- The part is drawn bent in a pointer drag, in Drive Joints and in a playing motion study, and stays bent
  afterwards. It is picked, lit and selected on its bent shape, by the same faces.
- The app talks to Softcore through one door, `src/part.rs`: in go the straight mesh, its material and the held
  triangles; out comes the bent mesh. A hold is told as the place the whole straight part would have if that
  hold alone held it, so no ends, axes or lengths are asked for.

Measured with the shock (steel wire 7.8 mm, 6 turns, 136 mm free height, 10,780 triangles, RTX 3090): 99
frames a second while the rod is pulled, which is the screen's own limit; nothing used at rest; the spring 14
to 16 % stiffer than the formula; 3.4 s of measuring when the part is made soft.

More assemblies run through the same door, 2026-12-30:

- A shift lever in a ball joint with a rubber boot of six folds (wall 1.6 mm, 4 MPa). It leans and twists with the
  lever. Leaning 24 degrees it goes 0.05 mm into its housing at most. At 30 degrees the folds on the tight side are
  pressed solid and 0.49 mm is left (0.96 without contact), so the ball joint stops at 25.
- A hydraulic hose (13 mm outside, 6.5 mm bore, 245 mm, 25 MPa) across the elbow of an arm. It is modeled
  straight, standing out of its lower fitting; the joint to the upper fitting bends it round. The elbow goes from
  -90 to 40 degrees.
- A gripper: three jaws on linked slides, each with a ribbed silicone finger (2 MPa, 74 mm), closing 24 mm on a
  light bulb. The fingers bend back over the glass and never go into it (0.00 mm, measured with the design's own
  meshes); each takes 5 ms a frame, 7 at worst.

- The balanced arm of the test assembly below: ten soft parts at once. What it was measured at is with its list
  of conditions.

Contact: a soft part gives way to every stiff part that is in a contact set with it, by that part's own mesh, and
the set no longer stops a joint at a soft part. When no set has two stiff parts, nothing is checked while a joint
moves, and a pull costs what it does without contact sets. Two stiff parts in one set still stop it, so a part between two
stiff ones that touch each other needs a set with each. It counts once the part has come to where its joints hold it.

Not there yet:

- More than two holds, soft parts touching each other, friction from the design's own materials (it is 0.6 for all),
  soft parts left out of `inspect.interference`, thick pads that squash where they are pressed, a saved measurement (it is worked out again each time the design
  is opened), stiffness as an expression.
- While a whole component is moved with Move/Copy, its soft parts are drawn straight: the renderer has one moving
  layer.
- `ui.render`, exported animations and the read-only pick of the control channel still see the straight part.
- Tests in SolidCraft's own suite.

## What it does

You mark a part as soft. When the assembly moves, the part bends, stretches, squashes and settles
live in the viewport. You model it in its straight, relaxed shape. That shape stays the real part.

It covers cables and hoses, coil springs, rubber boots, rubber parts such as gripper fingers, and
cloth.

It shows plausible motion. It does not calculate stress or force, and it never reports either.

## Rules

1. **The straight body is the part.** Mass, bill of materials, drawings, measurements and STEP
   export use it. The bent shape is a picture of the part and is never saved.
2. **Joints hold soft parts.** There is no separate tool for held faces.
3. **A soft part pushes back on what holds it.** Decided 2026-12-30. The first builds left this out only to keep
   them simple. On the branch it does so while forces are on; with forces off, joints move soft parts and soft
   parts move nothing. See "Pushing back".
4. **Names, never positions.** The held area is the face the joint already names. Nothing is found
   by nearness, order or count.
5. **The window never waits for the solver.** If the solver falls behind, the soft motion runs
   slower. The viewport does not.
6. **The body's shape decides how it moves, never its history.** A part is often made by many features,
   and an imported part has none. Nobody is asked what kind of part it is.
7. **No mode for soft parts.** Soft is a property of a component. A soft part that has settled costs nothing.
   Whether the whole mechanism runs by itself is one switch, off when a design opens (see "Forces on and off").

## Using it

1. Model each soft part straight, in a component of its own.
2. Right-click the component and choose **Soft**.
3. Add a joint at each end that is held. The Joint command is the one people already use.
4. For parts that touch something, put both in a contact set.
5. Drag a part, use Drive Joints, or play a motion study. The soft parts follow, then settle.

### Softness

There is one setting: how stiff the material is.

- It starts from the Young's modulus on the material's card, if there is one.
- The person can type another value, in MPa or in Shore A. Gent's formula turns Shore A into MPa: 30
  gives 1.1, 50 gives 2.5 and 70 gives 5.5.
- The built-in materials have a density and no stiffness. This feature needs a stiffness for rubber,
  silicone and spring steel at least.
- A SolidCraft cable is not as stiff as its material: many thin strands bend far more easily than a solid copper bar,
  and the outside shape does not show that. It starts from 30 MPa. That is a stranded wire in silicone, 1.3 mm outside
  with 16 strands of 0.08 mm: the strands alone give 27 MPa over the whole section. The hose on the test page uses 20 MPa.
- Weight comes from the material's density.

A steel coil acts as a spring because of its shape. A folded rubber tube acts as a boot for the same
reason. A surface body has no thickness, so it also needs a weight per area. SolidCraft already knows
whether a body is a solid or a surface.

### Joints on a soft part

| Joint at the end | What the end can do |
|---|---|
| Rigid | nothing: the face is clamped |
| Revolute | turn about the joint's axis (a swivel fitting) |
| Ball | follow the line between the part's two ends (a spring hook on a pin) |
| any other | refused in the first version, with the reason |

A spring's hook is not worked out as it swings on its pin. Both ends are held, and each points along the
line from one pin to the other. A revolute end turns about its own axis only, as far as that lets it. An end
free to turn any way takes its twist from the other end, so that a pin never twists a spring; with two such
ends the part goes round with the part its first joint is on.

One joint **places** the part: it says where the straight body sits. SolidCraft records which one when
the part is marked Soft or gets its first joint. The component's Soft settings show it as **Placed
by**, and the person can choose another. If that joint is deleted or suppressed, the command records
another of the part's joints and says which. All other joints only pull their own end of the part.

The joint must be on a face of the soft part. A joint on a bare point is refused, because it names
nothing to hold. An imported solid (STEP) has faces, so it works in the same way. An imported mesh (STL)
must go through Convert Mesh first if it has to be held.

### Cables

A cable of a design that already has a set length needs no modeling and no joints. Right-click it, or many at once, and
choose **Make Soft**. Its two anchors hold it:

- An anchor with a direction clamps it that way. One without lets it follow the line between the two ends.
- It starts out bowing to the side the design has it, so that wires laid side by side go the same way.
- On the way from straight to its place its far end first turns along the line between the ends, and only then as it is
  held. A wire that comes back the way it left could else turn either way round, and one of the two winds it up.
- Nothing is measured. For a round wire the stiffness of a slice is known on paper, so it bends at once
  (`Straight::wire`, 16 slices).
- Its body in the design stays the cable at rest. Only what is drawn moves.

Refused for now, each with the reason: a route with no length, more than two anchors, a flat cable, and one that lies on
a guide.

A part held only by a soft part is not held at all. It is listed as floating, as it is today. In a
boot over a wrist, the wrist needs its own joint inside the boot.

### What the person sees

- The part is drawn bent whenever it is held at two ends, also when nothing moves and when a design
  has just been opened.
- After a move it swings, slows down and stops.
- A cable or boot that is too short for the pose is drawn in the theme's warning color. The Browser
  row says the same in words.
- Clicking a bent part picks the same named face as on the straight part.
- Pictures and motion study animations show the bent shape. STEP files and drawings show the straight
  part, so there it can stick out through its neighbors. The export says so.

### Pulling a soft part

Press on a soft part and drag: that part bends after the pointer. Let go, and it swings back and settles. It
works in the same view as dragging a jointed part, with no command to start.

- Its ends stay where their joints hold them. With forces off the joints do not move. With forces on they do, as
  far as the part pushes them.
- The design stays as it is: nothing is saved and there is nothing to undo. Escape lets go.
- **The hand is only so strong.** It gets the measure of its strength from the part: at each place, how far that
  place gives. So a thin cable and a stiff spring both come after the pointer, and neither is pulled out of shape
  by a pointer at the other side of the screen.
- A press up to 6 points beside the part counts too, unless something is in front. A coil spring is mostly gaps.
- To move the mechanism, drag a stiff part.

Checked on the balanced arm's ten soft parts of seven kinds, each pulled at 3 places, 6 ways and 4 distances up
to half a meter: a boot gives up to 28 mm, a fingertip 48, a spring 13 to 21 and a cable about 120. Let go, every
one goes back: the boots and springs exactly and within a second, a finger within 0.6 mm (it lies against the
ball), the cables within 1.2 mm after swinging for 3 to 10 seconds. Should a part ever move faster than a
kilometer a second it starts over, straight, instead of flying off.

In the app, a cable, both boots, a finger and a lower spring were pulled for 400 frames each: 96 to 99 frames a
second, the screen's own limit. The four smaller examples (boot, hose, gripper, shock) can be pulled the same way. The joints read the same before, during and after, and seven seconds after it
is let go each part is back where it was, to the pixel.

### Contact

Contact sets keep their meaning: these parts touch and do not pass through each other. Today a
contact set stops the joint at the first touch. A pair with a soft part in it does not stop the
joint: the soft part gives way. Two stiff parts still stop it.

Interference checks skip pairs with a soft part and list them as "soft, not checked". The straight
body would report clashes that the bent part does not have.

## The change to the joint solve

Tested in SolidCraft on 2026-12-29: two rings with a hinge between them, and a boot between the rings.

| The boot is joined to | Drive the hinge to 40° |
|---|---|
| one ring (rigid) | turns to 40° |
| both rings (rigid, rigid) | does not move: "angle stopped where a closed loop can no longer close" |
| both rings (rigid, ball) | does not move, same reason |

The new rule: **the joint solve never goes through a soft part.** A soft part is always the end of a
chain. It is placed by one joint. Its other joints close no loop, take away no degree of freedom and
cause no conflict. The solve hands them to the soft solver as "this face goes to this frame".

This belongs in the spanning tree in `crates/doc/src/joints.rs`, so that Drive Joints, dragging,
motion studies, Find Limits and degrees of freedom all get it from one place.

## What is saved

On the component, in one optional field:

```
soft: {
  stiffness: number or expression; empty means from the material,
  placed_by: joint id, always written; empty while the part has no joint
  stiff: true for a part made stiff again, which keeps the other two for when it is next made soft
}
```

- It is on the component and not on the body. Component ids are lasting; bodies are still referred to
  by name (#5308). Every placement of the component is then soft in the same way.
- A soft component has exactly one body in the first version. Otherwise Soft is refused, with the
  reason.
- A cable has the same field on its route, without `placed_by`.
- It needs one file each in `crates/doc/src/format/pending/`. Older designs need no conversion.
- A release without this feature opens the design with the parts straight. A mechanism with a part
  held at both ends is locked there.

## Commands

| Command | Does |
|---|---|
| `soft.set` | component, or cables (their routes); stiffness?, placed_by? One undo step |
| `soft.clear` | makes the component, or the cables, stiff again; it keeps its stiffness. Warns if its joints will then lock a mechanism |
| `soft.list` | each soft part, its stiffness, held faces, and whether it is too short |

Screenshots, renders and `motion.export_animation` without a window use the same solver, so agents
and the CLI see the same shapes.

## The solver

It is this crate, moved to `crates/softcore`: layer 1, beside `crates/dynamics`. It knows nothing of
documents. It gets meshes, held faces and moving frames, and it gives back vertex positions.

### How a solid is solved

A long part (a boot, a spring, a cable) is **measured once, then run as a chain**:

1. Fill the straight body with small cubes. Only filled space is read, so an imported part works like
   any other. Walls that come close and do not join stay apart.
2. Hold one end, load the other in six ways, and solve all the cubes. This is slow and is done once.
3. Cut the part into about 40 slices along the material. The result says how stiff each slice is in every
   direction, and how each point of its wall moves when the slice is loaded.
4. Live, only the slices are solved, all of them together in each step. The folds and walls follow from
   what each slice carries.
5. Walls that face each other across a gap are found in step 2. Live, they push on each other and do not
   pass through. A boot's folds stack up on the inside of a bend.

Checked on 2026-12-29:

| Shape | Check | Result |
|---|---|---|
| Round bar, 6 mm | stretch, sideways, twist against paper | within 1 %, 1 %, 2.5 % |
| Coil, 2 mm wire, 5 turns | stretch against the spring formula | within 4 % |
| Lamp spring, 0.8 mm wire, 60 turns, 87 mm between pins | pull while live, against the spring formula | 5 % too stiff at 5 mm; 11 % with coarser cubes |
| The same, plucked while 40 mm longer | beats a second | 26; a plain string would give 18, and a coil's own stiffness adds to that |
| Boot, 1.4 mm wall, 8 folds, bent 45° | every one of 35,557 cubes solved in the bent state | points 0.05 mm apart typically, 0.24 mm at worst; end force 15 to 17 % too high |

The stiffness itself depends on how fine the cubes are. For the boot, the stretch stiffness is 203 N/m
with 0.84 mm cubes, 163 with 0.63 mm and 145 with 0.46 mm.

### How soft parts touch stiff ones

A soft part touches the stiff part's own mesh, holes and sharp edges included. The distance to it is
exact to the triangle.

- Points that feel the stiff part are spread over the whole soft surface, closer together than the wire
  or wall is thick. A thin edge cannot slip between two of them.
- Contact is measured from where a step starts. A light coil pulled hard can go 3 mm in one step, and
  it is stopped on the side it came from.
- Every point that would end up inside is pushed out. The pushes are solved together with the part, so
  they do not fight its stiffness.
- Friction holds a soft part where it lies, up to what the push allows.

Checked on 2026-12-29:

| Case | Deepest into the stiff part |
|---|---|
| Lamp spring pulled 4, 20 and 60 mm across a 9 mm bar | 0.11 mm, never past it |
| The same across the edge of a 1 mm plate | 0.04 mm, never past it |
| Hose, boot at 45° and 60° | 0.02 mm |
| Gripper on a ball, a vase and a sharp-edged block | 0.13, 0.06 and 0.26 mm |

A chunky part (a gripper pad) is put in a **cage of cells** that moves the mesh with it. A cell must be
no larger than the thinnest wall. A flat surface body is cloth.

The solver chooses between them from the shape. The person never sees the choice. That choice is not
written yet: today the caller makes it.

### Cloth

A flat piece is cut exactly to its outline (`src/cut.rs`): points along the outline, points of a square grid
along the grain inside it, and triangles between them. No triangle goes across the outline, so a slit stays
open however narrow it is. From there the piece runs on the **graphics card**, in a crate of its own (`gpu/`).

The method is the Neural Deformable Optimizer (NeDO: Zhou, Zhou, Cao, Macklin and Chen, December 2026;
code under Apache-2.0). It works like this:

- Every step looks for the shape with the lowest energy. The energies are ordinary physics: threads that
  pull, fabric that shears and bends, wood that bends, seams, air, contact and friction.
- A very small neural network says where each point should go next. It has 113,574 numbers (228 KB). It
  sees one point and its neighbors, never the whole cloth, so any size and shape works. It does not
  decide the result. The energies do.
- **Layers never pass through each other.** Between every two pieces that could meet in a step lies a
  plane that neither may cross. This is geometry, whatever the network says.

The network started from the authors' own and was trained further for thin fabric, battens and rubber
(`gpu/net/README.md`). Their weights are for non-commercial use only, by their author's word, so ours are too.

- **Fabrics.** Silk, cotton, wool and canvas are described by what a fabric laboratory measures: weight,
  stretch, shear and bending.
- **Battens.** A wooden batten sewn to the cloth is a part of its own. It bends by its section and its
  material, at any angle to the grain. It can be clamped at either end or in between, and it lies on the floor
  and on parts like the cloth does. Battens do not touch each other yet. A batten so stiff that one step cannot
  carry it is made softer, but never so much that it shows.
- **Threads are softer than real ones**, as stiff as the passes of one step can carry. They stiffen as they
  give, from about 8 % on. In a hard flap they stretch by 3 to 4 %.

A frame takes 12 steps of 6 passes each (720 steps a second). Four things around the network keep a rough
hand or a hard slider from blowing the cloth up:

- **A hand is only so strong.** The mouse pulls like a pinch with a force limit, not like a clamp. Cloth that
  can go no further stays where it is, however far the mouse goes on.
- **A motor is only so strong.** The hubs of the wings turn at most 10 rad/s. A quicker beat takes a shorter
  stroke, and the page shows the stroke the wings really make.
- **No motion comes from nowhere.** What a step leaves unsolved would turn into speed. So every step adds up
  the energy of each loose piece, and slows the piece down by what is not accounted for. A pass that leaves
  more energy than it found is taken back. The step a piece may take never shrinks to nothing, though: before
  12-30 a stiff spar could creep a few centimeters out of place and then jump back.
- **The first guess remembers.** Each step starts from how every point lately sped up. Without that the
  passes hold the cloth back a little in every step, and it swings as if through syrup.

Checked on 2026-12-30, all on the card:

| Case | Result |
|---|---|
| Ash batten, sag of its tip | 21.5 mm, beam theory 21.3 mm |
| Strip hanging over an edge, bending stiffness | silk, cotton and canvas 13 to 18 % below the value put in, with coarse and finer grids alike |
| Hung curtain, 600 mm long | 0.7 mm longer; 0.5 % at most while it falls |
| Drape test, share of the ring still covered | silk 42 %, cotton 53 %, canvas 85 % |
| Two seconds of swinging by two corners, against a run with 13 times the work | silk 4 mm off on average, wool 4, cotton 6, canvas 11; the first swing keeps 93 to 97 % of its energy, the second 82 to 122 % |
| 44 rough cases: 4 fabrics shaken, pulled through the floor and a ball, yanked and let go, in a gale of 8 m/s, wings with every slider at most and with the stroke slider jumping | nothing blew up, nothing crossed, and what is let go comes to rest |
| The most any side of a triangle stretched in those | cloth on or over something 36 %; hung in the gale silk 71 %, wool 53 %, cotton 49 %; wings with everything at most 34 to 51 % (99 of 100 under 28 % in all of them) |
| 110 random designs for the canvas board, flown for 2 seconds each: 1 to 8 pieces, 0 to 6 battens, still, flapping, turned by a motor or by the wind | none blew up, no triangle crossed another |
| 1,200 random outlines, cut only | area right to 0.4 %, no triangle turned over, no point lighter than a hundredth of a cell |

`gpu/examples/rough.rs` runs the 44 cases, `gpu/examples/lively.rs` the swinging, `gpu/examples/designs.rs` the
random designs and `demo/examples/cut.rs` the outlines.

A cloth's motion is therefore believable and not exact, which is what this feature promises.

### The canvas board

The page's Canvas scene is a drawing board beside the flying model (`demo/src/design.rs`, `demo/board.js`). A
person draws the flat piece, lays battens on it, puts clamps where a hub holds them, and it flies at once.

- **What is drawn:** an outline with straight or bowed edges, battens of ash, spruce, bamboo or balsa in any
  section, and clamps.
- **How often:** one piece, a mirrored pair, or 2 to 12 around the middle.
- **What moves it:** nothing, a flapping hub, a motor, or the wind alone. A windmill speeds up by how the air
  pushes its sails.
- **How it stands:** flat, facing the wind or anything between. One piece can climb around a mast as a screw; it
  is then cut longer toward the mast, as a real one has to be.
- **Cut fuller:** how much wider the canvas is than the space between its battens, so that it bellies.
- **What it tells:** the weight, the lift, the push along the wind, how far it really swings or how fast it turns.
  Lift and push are plausible, not exact.
- The design is kept in the browser. It can be saved to a file and opened again.
- An outline that cannot be cut (it crosses itself, or the copies overlap) is named, and the last good one goes
  on flying.
- The grid is about 2,200 points. A card that cannot keep up in the first three seconds gets a coarser one.

Not there yet: free flight, holes, more than one outline in a design, and the cutting pattern as DXF or SVG.

### Rubber on the same solver

The solver also takes solid rubber. A clamped bar of 90 mm follows its exact motion to 0.3 mm typically and
1.0 at worst, with 8 passes of the network in each step where cloth needs 6. Not done yet: finer cells (this
bar droops 3.3 mm where a beam droops 9.2), rubber's own surface against parts, and the gripper itself.

### What the crate has now

| | State |
|---|---|
| Measured chain, for boots | works live |
| Measured chain, for springs | works live, rings when plucked |
| Contact of every soft part with a stiff part's own mesh, with friction | works live |
| Cage around a closed mesh, for rubber blocks | works live |
| Cloth with battens and air, that never passes through itself | works live, on the graphics card |
| Drawing one's own canvas with battens and watching it fly | works live |
| Solid rubber on the graphics card | motion checked on a bar; not on the page yet |
| Line of nodes with bend and twist, for a straight hose | works live |

Each step has a fixed length. The same movement gives the same shape on the same computer.

Checks that pass today, against values worked out on paper: a hose's sag (4.38 mm, paper 4.66), the
twist at which a hose kicks out sideways, a hanging rubber bar's stretch (4.00 mm, paper 3.89), and a
ball held by friction alone.

### Before the crate can move

- Units become mm at its boundary, as in `crates/dynamics`.
- Its own small math module goes. It uses the app's vectors.
- It meets the workspace lints (no unwrap, no panic, checked input, limits on every size). It already
  has no unsafe code, and it already runs in a browser. Only the cloth's crate has a dependency that
  matters, `wgpu`, and the app has that already.
- It gets SolidCraft's license, MIT or Apache-2.0.
- SolidCraft lets no new geometry math into its app crates (`cargo xtask app-geometry`). The branch has twelve such functions:
  where the holds put a part, how a cable leaves its anchors, where the pointer's ray meets a part, and two in the joint
  solver. They go into this crate or into solidcore. The other quick checks of the repository pass (2026-12-31).

## In the app

- **Where it hooks in.** A joint drag and a playing study both show their frames through
  `Session::drag_preview`, which changes no design, adds no undo step and saves nothing. The soft
  shapes sit beside it and read the same moved placements.
- **After the release** the design has a new pose, and the soft parts must go on moving. So the live
  shapes belong to the soft parts and their joints, not to one version of the design. They are rebuilt
  when a soft part's body, its settings or its joints change.
- **Off the window thread.** One worker steps the solver. The window draws the newest finished shape.
- **Several cores.** Soft parts that do not touch each other are solved at the same time. In the
  browser they are solved one after another.
- **Sleep.** A part sleeps when all of it has moved slower than 1 mm/s for half a second. A drag, a
  drive, a playing study or an edit that moves a held end wakes it.
- **Opening a design.** Each part starts straight at its placing joint. Its other ends move to their
  places off the window thread. Until that is done the part is drawn straight.
- **Study time.** A study plays 24 steps a second at 1×. The soft motion uses that as its clock.
  Exported animations use the same clock, and each frame waits for the solver.
- **Drawing.** The viewport keeps a part's triangles on the graphics card and uploads only its placement. A
  soft part's points and normals go up for every frame in which it bends. Each point goes once, and the list
  of which three make a triangle stays on the card: a sixth of the bytes of whole triangles. A part at rest
  sends nothing. Two placements of one soft part have two shapes, so they cannot share one copy.
- **The mesh.** The display mesh already lists which face each triangle belongs to (`tri_face`). The
  held face's name gives the held vertices from that. Long triangles on a straight cable are split
  along its length first.
- **Exact geometry stays exact.** The bent mesh is for display only. No operation, pick name or
  measurement is decided on it.

## Pushing back

Built on the branch, 2026-12-30. Springs hold the arm up, a dropped weight bobs, and the pointer pulls the
mechanism against its springs.

- **One solve.** In every step each soft part first says what it will do to its two holds: the force and moment on
  each, and how much less for every small move and turn of either (`Soft::lean`). Its own weight and swing are in
  that. The mechanism solves its joints with these as one, and then the soft part goes where its holds went
  (`Soft::follow`). What it did beyond what it had said, its holds get in the next step.
- **Why not hand the force over once a step?** That works for a heavy part and blows up for a light or stiff one. It was
  tried first: a 20 gram mass on the shock's spring and 1 kg on a taut steel cord both flew off.
- **The stiff side** is `crates/dynamics`, which has masses, joints, motors, springs, links and stops. It got a way
  to run one step at a time (`Live`). A step is 1/960 of a second, for both sides.

Checked against paper, one mass on a soft part:

| Held up by | Mass | Result |
|---|---|---|
| Shock spring, 45.6 N/mm, 0.53 kg itself | 50 kg | 4.78 beats a second, paper 4.80; rests 10.84 mm down, paper 10.82 |
| | 10 kg | 10.63 beats a second, paper 10.65 |
| | 0.02 kg | 66.7 beats a second, paper 70.9 |
| Taut steel cord, 3 mm, 200 mm long, 7,190 N/mm | 50 kg | 57.7 beats a second, paper 60.4; soon still, 0.0682 mm down as on paper |
| | 0.2 kg | too quick for the step to follow: it comes to rest where it should |

### In SolidCraft

The shock absorber with a steel weight of about 54 kg on its rod: turned on, it drops 27.1 mm, bounces 4.30 times a
second (paper 4.28) and comes to rest 13.57 mm down. With no damper it loses 1 mm of its 27 in 6 seconds, as steel does.
With 600 N s/m on the slide it is at rest after a few bounces.

The balanced arm with its ten soft parts hangs in its springs alone. They had to be chosen for that: 52.5 turns in each
lower spring and 46 in the upper one. The shoulder rests at -19 degrees and the elbow at 15, modeled at -18 and 12. The
wrist and the jaws are held by position drives. It runs in real time and takes about 4.5 cores of a 12-core desktop.
**Only this one desktop is measured.**

A step must not ask the system for memory. In a program with much in its memory all threads wait for the one that finds
a place, and the arm ran at 0.72 of real time until a step kept its numbers on the stack. The crate is also compiled
in one unit (`[profile.release.package.softcore]`), so that its small functions are inlined.

What it leaves out so far:

- A soft part pushes only on the two parts that hold it. A part it merely touches does not feel it, so friction does
  not carry the ball yet.
- Stiff parts do not push on each other, except by a joint's limits. A clock needs that, for its escape wheel and pallets.
- Friction in joints, and the most a drive can push. Turning forces on says so when a joint has one.
- A part that nothing ties to the ground stays where it is instead of falling out of the picture.
- An edit while forces are on starts the mechanism again from where the design has it.

**Yanked about, 2026-12-31:** dragged up to 900 mm back and forth in two thirds of a second and let go, the balanced arm
lost soft parts in 7 of 12 runs. The joint solver took steps whose joints had not come together: parts were then meters
from where they belong. It now takes the directions of its joints again while they close in, and a step whose joints do
not hold to a ten-thousandth of a millimeter is never used: the bodies lose their speed and go on from where they are. The
pointer pulls as if it were at most 30 mm ahead, however far it is. With both, 0 of 12 runs are lost, the fastest part
goes 45 m/s, and in 230,400 steps the way out was never needed.

### Forces on and off

Decided 2026-12-30: forces can be turned on and off. A mechanism can take minutes or hours to come to rest, and a
clock never does, so nothing may wait for it to settle.

- **Off:** as today. Joints move soft parts, and the mechanism stays where it is put.
- **On:** the mechanism runs by itself, under weight, soft parts, dampers and position drives, until forces are turned
  off. The pointer pulls any part that can move, as a stiff spring would.
- Forces are off when a design is opened.
- Nothing of it is saved. Turning them off puts everything back where the design has it, with nothing to undo.
- The command is `motion.forces`, with a button beside the motion study's. It lights up while they are on.
- The mechanism runs on a thread of its own, so the window never waits for it. If it falls behind the clock it runs
  slower, not in jumps, and `motion.forces` says how fast it runs.
- Once nothing got further than a tenth of a millimeter in three seconds it stops working until something is pulled. A
  mechanism that is balanced well may wander by less than that for good. That does not matter; what must never happen
  is motion that builds up.

## Speed

Measured on one core of the processor, for one frame. At 60 frames a second there are 16.7 ms.

| Scene | Desktop | Browser |
|---|---|---|
| One hose | 1.4 ms | 1.3 ms |
| Gripper with two rubber fingers | 9 to 10 ms, up to 17 | 13 ms |
| One boot at 45° | 4 ms, up to 8 | 5 ms |
| Lamp with two springs | 3.5 ms, up to 7 | 3 ms |
| One spring pulled aside with the mouse | 5 to 18 ms | 4 to 9 ms |
| Two springs jammed against the arm, the slowest frame | 233 ms | not tried |

Cloth on the graphics card (RTX 3090):

| Scene | Desktop | Browser |
|---|---|---|
| The canvas board's seven designs, 2,300 to 2,650 points | 11 to 14 ms | real time |
| Cloth of 2,500 points, hung or on something | 12 to 14 ms | real time |
| Silk pulled off a table with the mouse | not tried | 0.81 of real time |

**Only this one card is measured.** A laptop's card will be several times slower. The canvas board then takes a
coarser grid by itself. Most of the time is spent on steps and passes, whatever the size: 200 points take 10 ms.
Without a graphics card there is no cloth.

Measuring takes about half of what it did before 12-30: the shock's spring 3.4 s (was 6.7), a boot 8 to 10 s
(estimated from the boot tests, 15 s against 27). It is done once for each shape. It belongs off the window thread, and the
result is kept until the body changes. The part is drawn straight until then.

The balanced arm in SolidCraft (337,000 triangles, 12 cores, RTX 3090, a build without the release's link-time
optimization):

| | Before | Now |
|---|---|---|
| Frames a second while the arm is pulled with the pointer | 37 | 56 to 71, four runs |
| The same arm with nothing soft | | 98, the screen's own limit |
| The window's work for a frame while a study plays | 31 ms | 5.9 ms |

Each soft part runs on a thread of its own, 1.5 to 2.5 ms a frame and a finger against the ball 4 to 6. What held
the window up was not that but: whole triangles sent for every frame, a contact check with nothing in it that
could stop a joint, and edge lines that bent every point again. **Only this one desktop is measured.**

A walking robot in SolidCraft, 20 moving parts and 45 soft wires, on the same desktop:

| | Before | Now |
|---|---|---|
| A step of its walk, the wires bending along (2026-12-31) | | 4 to 5 ms |
| With forces on, how fast it runs (1 is real time) | 0.39 | 0.98 |
| The same with the wires stiff | 1.0 | 1.0 |

The wires themselves cost 6.7 ms a frame, each on a thread of its own. What held the robot up was the joint solver,
which went through its equations a number at a time where it could take whole rows, and one thread that worked out for every wire
how its ends go with the robot's parts. Each wire's own thread does that now.

After the design is opened its parts are measured for about 15 seconds. Until then they are drawn straight. Wires need no
measuring.

## The test assembly: the balanced arm

A desk-lamp arm with a rubber gripper. Every soft part is modeled straight.

| Soft part | Material | Held by |
|---|---|---|
| Base boot | rubber | base ring (rigid), lower arm (rigid) |
| Two lower springs | spring steel | pin on the base (ball), collar on the lower arm (ball) |
| Upper spring | spring steel | pin above the elbow (ball), collar on the upper arm (ball) |
| Wrist boot | rubber | upper arm ring (rigid), gripper ring (rigid) |
| Rear cable | cable | base (rigid), clip on the upper arm (rigid) |
| Front cable | cable | clip on the upper arm (rigid), gripper (rigid) |
| Three fingers | silicone | one jaw each (rigid) |

One spring comes in as a STEP file, so that the arm also tests a part with no history.

Stiff joints: shoulder, elbow, wrist (inside the boot), and three jaw slides linked to move together.
The ball is joined to the gripper. Friction does not carry it yet, because a part that a soft one only
touches does not feel it. The three fingers and the ball are one contact set.

| It passes when | 2026-12-30 |
|---|---|
| 1. The shoulder, elbow and wrist move through their full range with every soft part joined. | Yes, at all eight corners of the range. |
| 2. The springs' ends stay on their pins and the boots' ends stay on their rings. | Yes. |
| 3. The fingers squash against the ball and spring back when the jaws open. | They bend along it, 0.15 mm into it at most, and stand straight again. The rubber bends more than it squashes. |
| 4. Letting go of a fast drag makes the cables swing and settle. Then nothing uses the processor. | Yes. Until the evening of 12-30 the upper spring trembled for good where nobody saw it, and kept one core busy: it was as stiff as steel and as light as plastic. The solver now settles that too. |
| 5. The bill of materials and mass are the same in every pose. | Yes, 2.02 kg in five poses. |
| 6. Dragging it stays at 60 frames a second on a desktop. | About 60: 56 to 71 in four runs. |

Deepest in a stiff part without a contact set, over the whole range: 0.37 mm (the rear cable where it goes into its
fitting). The fingers, the front cable and both boots have a contact set, the rear cable and the springs have none.
Each boot's set holds only the one part inside it, so that this part does not show through when the boot is pulled
by hand. That costs the arm no frames.

## Order of work

**In this repository first:**

1. ~~The boot: measure it once, run it as a chain, folds that stack.~~ Done 2026-12-29.
2. ~~Springs live by the same method.~~ Done 2026-12-29.
3. ~~Contact with a part's real mesh.~~ Done 2026-12-29.
4. ~~Cloth on the graphics card, the NeDO way.~~ Done 2026-12-29.
5. The gripper's rubber on the same solver.
6. Choose the method from the shape.
7. ~~A real assembly moving in SolidCraft: the shock absorber.~~ Done 2026-12-30 on a branch.
8. ~~The balanced arm, in SolidCraft.~~ Done 2026-12-30 on the same branch.
9. ~~Soft parts push back, with forces on and off.~~ Done 2026-12-30 on the same branch.

**Then SolidCraft, one behavior in each pull request:**

| # | Pull request | What a person can do after it |
|---|---|---|
| 0 | An issue with this document, and the owner's yes | nothing yet |
| 1 | The solver crate with its tests | nothing yet |
| 2 | Soft on a component, and the joint rule | drive a hinge with a boot joined at both sides. Commands only |
| 3 | Soft solids held at their ends, drawn live | see cables, springs and boots move in a drag, a drive and a study |
| 4 | Stiffness for built-in materials, and a cable material | leave the softness alone in most cases |
| 5 | Soft parts in contact sets | squash gripper fingers |
| 6 | Pull a soft part with the mouse | |
| 6b | A step at a time in `crates/dynamics`, then forces on and off | let springs carry a mechanism, and pull it by hand |
| 7 | Soft surface bodies, with air | flap a wing |

Pull request 3 changes the motion study player, which #42498 also changes. The two need to be agreed
first.

Done 2026-12-31, out of order: cable routes (`route.create`) with a diameter, a length and two anchors are made soft as
they are (see Cables).

## Later

- A soft part touching another soft part. Today two springs pass through each other.
- A long part that branches, such as a Y-shaped hose. The chain has no branches.
- Bodies of two materials, such as rubber bonded to a steel collar.
- Parts that are bent when relaxed.
- Soft parts inside a linked subassembly.

## Known limits of the first version

- Drawings and STEP show the part straight.
- A soft part pulled by hand goes through whatever it has no contact set with. Two parts are enough in the set: the
  soft one and the one in its way. A set with every neighbor costs up to ten times as much.
- A cable that can fold to either side may come up on the other side after the design is opened again,
  because its shape is not saved.
- If a study is scrubbed quickly, the held ends are moved along the way in small steps, so the soft
  part arrives late.
- Bent further than its folds have room for, a boot passes a little into itself. The test boot does so
  past about 60°, and trembles a little there.
- A spring pulled hard over a round bar trembles by less than 0.1 mm.
- Stiff threads are the network's weak spot: very stiff silk swings 9 to 12 cm away from the exact motion within half a second.
- Yanked about, the gripper drops the part it holds.
- A spring jammed against the arm with the mouse makes some frames slow, up to a quarter of a second on
  the desktop. It does not blow up.
- Light fabric in a gale stretches more than real fabric does (see Cloth).
- Cloth does not touch other soft parts yet.
- Very stiff rubber is untested in the cage. The gripper is tested from 0.4 to 1.2 MPa, about Shore A 10 to 30.

## Questions for the owner

1. The app works in the background for a few seconds after a move, until the parts settle. The
   contributing rules say to ask about that first. Is it acceptable?
2. On #9719 (25 December) it was proposed that contact and impact of deforming parts belong to
   FieldCraft. This feature needs contact to squash a finger, but it reports no pressure, stress or
   force. Is "SolidCraft shows the shape, FieldCraft gives the numbers" the right line?
3. The cloth solver carries a small neural network, 228 KB, made by further training of a published one
   whose weights are for non-commercial use only. It can't go into the app like that. A network trained from
   nothing on our own scenes could. Is a small network acceptable in the app then?
4. Is **Soft** the right word in the app? "Flexible" already means a subassembly whose joints move.
