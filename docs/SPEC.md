# Soft parts in SolidCraft

Status: draft, 2026-12-29. Nothing here is in SolidCraft yet. The solver exists as a separate crate
(this repository). The owner has not been asked yet.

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
3. **A soft part never holds the mechanism.** Joints move the soft part. The soft part does not
   push back on the joints. (See "Later" for when that changes.)
4. **Names, never positions.** The held area is the face the joint already names. Nothing is found
   by nearness, order or count.
5. **The window never waits for the solver.** If the solver falls behind, the soft motion runs
   slower. The viewport does not.
6. **No new mode.** Soft is a property of a component. A soft part that has settled costs nothing.

## Using it

1. Model each soft part straight, in a component of its own.
2. Right-click the component and choose **Soft**. Choose the kind and the softness.
3. Add a joint at each end that is held. The Joint command is the one people already use.
4. For parts that touch something, put both in a contact set.
5. Drag a part, use Drive Joints, or play a motion study. The soft parts follow, then settle.

### Kinds

SolidCraft suggests a kind from the feature that made the body. The person can change it.

| Kind | Suggested when the body is made by | Softness is set as | Starting value |
|---|---|---|---|
| Cable | Sweep, Cable Body | bending modulus, MPa | 20 |
| Spring | Coil | stiffness, N/mm | from the Coil feature and steel, see below |
| Boot | Revolve | Shore A | 50 |
| Rubber | any other solid | Shore A | 30 |
| Cloth | any open surface | weight, g/m², and stretch | to be chosen |

- **Spring stiffness** is `G d⁴ / (8 D³ n)`, with the wire diameter `d`, coil diameter `D` and turns
  `n` read from the Coil feature and `G` = 79 GPa for steel.
  Example: 1 mm wire, 11 mm coil diameter and 30 turns gives 0.25 N/mm.
- **Shore A** becomes Young's modulus with Gent's formula: 30 gives 1.1 MPa, 50 gives 2.5 MPa and
  70 gives 5.5 MPa.
- If the material's card has a Young's modulus, Boot and Rubber start from that value.
- **Weight** comes from the body's material. If none is assigned, the soft motion uses a density for
  the kind (rubber: 1.1 g/cm³). The part's mass properties do not change.

### Joints on a soft part

| Joint at the end | What the end can do |
|---|---|
| Rigid | nothing: the face is clamped |
| Revolute | turn about the joint's axis (a swivel fitting) |
| Ball | turn any way (a spring hook on a pin) |
| any other | refused in the first version, with the reason |

One joint **places** the part: it says where the straight body sits. SolidCraft records which one when
the part is marked Soft or gets its first joint. The component's Soft settings show it as **Placed
by**, and the person can choose another. If that joint is deleted or suppressed, the command records
another of the part's joints and says which. All other joints only pull their own end of the part.

The joint must be on a face of the soft part. A joint on a bare point is refused, because it names
nothing to hold.

A part held only by a soft part is not held at all. It is listed as floating, as it is today. In a
boot over a wrist, the wrist needs its own joint inside the boot.

### What the person sees

- The part is drawn bent whenever it is held at two ends, also when nothing moves and when a design
  has just been opened.
- After a move it swings, slows down and stops.
- A cable or boot that is too short for the pose is drawn in the theme's warning colour. The Browser
  row says the same in words.
- Clicking a bent part picks the same named face as on the straight part.
- Pictures and motion study animations show the bent shape. STEP files and drawings show the straight
  part, so there it can stick out through its neighbours. The export says so.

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
  kind: cable | spring | boot | rubber | cloth,
  softness: number or expression, in the kind's unit,
  placed_by: joint id, always written; empty while the part has no joint
}
```

- It is on the component and not on the body. Component ids are lasting; bodies are still referred to
  by name (#5308). Every placement of the component is then soft in the same way.
- A soft component has exactly one body in the first version. Otherwise Soft is refused, with the
  reason.
- It needs one file in `crates/doc/src/format/pending/`. Older designs need no conversion.
- A release without this feature opens the design with the parts straight. A mechanism with a part
  held at both ends is locked there.

## Commands

| Command | Does |
|---|---|
| `soft.set` | component, kind?, softness?, placed_by? One undo step |
| `soft.clear` | makes the component stiff again. Warns if its joints will then lock a mechanism |
| `soft.list` | each soft part, its kind, softness, held faces, and whether it is too short |

Screenshots, renders and `motion.export_animation` without a window use the same solver, so agents
and the CLI see the same shapes.

## The solver

It is this crate, moved to `crates/softcore`: layer 1, beside `crates/dynamics`. It knows nothing of
documents. It gets meshes, held faces and moving frames, and it gives back vertex positions.

| How it solves | Used for | State |
|---|---|---|
| **Spine:** a line of nodes from one held end to the other, with stretch, bend and twist. The mesh follows the line | cable | works |
| | spring, boot | to build: a spine that can stretch and squash a lot |
| **Cage:** a lattice of cells around the mesh | rubber | works |
| **Sheet:** the mesh's own triangles, with air | cloth | works |

- A **spring** is one spine along its axis and not a spine along the wire. That needs about 15 nodes
  where the wire would need several hundred. The wire keeps its thickness as the coils open.
- A **boot** is also a spine. The cage's cells are larger than a boot's wall, so it would glue the
  folds together. If a spine looks wrong on a sharp bend, the next thing to try is a sheet with
  thickness.
- Each step has a fixed length. The same movement gives the same shape on the same computer.

Checks that pass today, against values worked out on paper: a cable's sag (4.38 mm, paper 4.66), the
twist at which a cable kicks out sideways, a hanging rubber bar's stretch (4.00 mm, paper 3.89), and
a ball held by friction alone.

### Before the crate can move

- Units become mm at its boundary, as in `crates/dynamics`.
- Its own small maths module goes. It uses the app's vectors.
- It meets the workspace lints (no unwrap, no panic, checked input, limits on every size). It already
  has no unsafe code and no dependencies, and it already runs in a browser.
- It gets SolidCraft's licence, MIT or Apache-2.0.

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
- **Drawing.** The viewport keeps a part's triangles on the graphics card and uploads only its
  placement. A soft part needs its vertices and normals uploaded every frame. This is new. Two
  placements of one soft part have two shapes, so they cannot share one copy.
- **The mesh.** The display mesh already lists which face each triangle belongs to (`tri_face`). The
  held face's name gives the held vertices from that. Long triangles on a straight cable are split
  along its length first.
- **Exact geometry stays exact.** The bent mesh is for display only. No operation, pick name or
  measurement is decided on it.

## Speed

Measured on one core, for one frame. At 60 frames a second there are 16.7 ms.

| Scene | Desktop | Browser |
|---|---|---|
| One hose | 1.1 ms | 1.3 ms |
| Gripper with two rubber pads | 7.4 to 8.3 ms, up to 11 | 11 to 13 ms |
| Two cloth wings | 1.1 ms | 1.5 ms |

The balanced arm has ten soft parts: two cables, three springs, two boots and three fingers. The
fingers will cost the most. My estimate is that the
arm needs several cores on a desktop and larger cells in the browser. **This is not measured.** It is
the first thing the balanced arm has to show.

## The test assembly: the balanced arm

A desk-lamp arm with a rubber gripper. Every soft part is modelled straight.

| Soft part | Kind | Held by |
|---|---|---|
| Base boot | Boot | base ring (rigid), lower arm (rigid) |
| Two lower springs | Spring | pin on the base (ball), collar on the lower arm (ball) |
| Upper spring | Spring | pin above the elbow (ball), collar on the upper arm (ball) |
| Wrist boot | Boot | upper arm ring (rigid), gripper ring (rigid) |
| Rear cable | Cable | base (rigid), clip on the upper arm (rigid) |
| Front cable | Cable | clip on the upper arm (rigid), gripper (rigid) |
| Three fingers | Rubber | one jaw each (rigid) |

Stiff joints: shoulder, elbow, wrist (inside the boot), and three jaw slides linked to move together.
The ball is joined to the gripper. In the first version friction does not carry it, because a soft
part does not move a stiff one. The three fingers and the ball are one contact set.

It passes when:

1. The shoulder, elbow and wrist move through their full range with every soft part joined.
2. The springs' ends stay on their pins and the boots' ends stay on their rings.
3. The fingers squash against the ball and spring back when the jaws open.
4. Letting go of a fast drag makes the cables swing and settle. Then nothing uses the processor.
5. The bill of materials and mass are the same in every pose.
6. Dragging it stays at 60 frames a second on a desktop.

## Order of work

**In this repository first:**

1. Springs: a spine that stretches. Check it against the spring formula.
2. Boots on the same spine.
3. Contact with a part's real mesh. Today a stiff part is only a rounded box.
4. The balanced arm, built in SolidCraft and exported as meshes, running on the test page.

**Then SolidCraft, one behaviour in each pull request:**

| # | Pull request | What a person can do after it |
|---|---|---|
| 0 | An issue with this document, and the owner's yes | nothing yet |
| 1 | The solver crate with its tests | nothing yet |
| 2 | Soft on a component, and the joint rule | drive a hinge with a boot joined at both sides. Commands only |
| 3 | Cables and springs drawn live | see them move in a drag, a drive and a study |
| 4 | Boots | the same for boots |
| 5 | Rubber and contact sets | squash gripper fingers |
| 6 | Pull a soft part with the mouse | |
| 7 | Cloth, with air | flap a wing |

Pull request 3 changes the motion study player, which #42498 also changes. The two need to be agreed
first.

Existing cable routes (`route.create`) already have a diameter, lengths and anchors on parts. Making
them soft comes after 7.

## Later

- **Soft parts that push back.** Springs hold the arm up, a dropped arm bobs, and friction carries the
  ball. This needs the rigid-body solver (#9719) running live. The soft solver should give the force
  at each held face from the start, inside the code only, so that this can be added without a rewrite.
- A soft part touching another soft part, or itself.
- Bodies of two materials, such as rubber bonded to a steel collar.
- Parts that are bent when relaxed.
- Soft parts inside a linked subassembly.

## Known limits of the first version

- Drawings and STEP show the part straight.
- A cable that can fold to either side may come up on the other side after the design is opened again,
  because its shape is not saved.
- If a study is scrubbed quickly, the held ends are moved along the way in small steps, so the soft
  part arrives late.
- Very stiff rubber is untested. The gripper is tested from 0.4 to 1.2 MPa, about Shore A 10 to 30.

## Questions for the owner

1. The app works in the background for a few seconds after a move, until the parts settle. The
   contributing rules say to ask about that first. Is it acceptable?
2. On #9719 (25 December) it was proposed that contact and impact of deforming parts belong to
   FieldCraft. This feature needs contact to squash a finger, but it reports no pressure, stress or
   force. Is "SolidCraft shows the shape, FieldCraft gives the numbers" the right line?
3. Is **Soft** the right word in the app? "Flexible" already means a subassembly whose joints move.
