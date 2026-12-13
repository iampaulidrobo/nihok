# Pauli: Nihok's mobile form

> **Done on the 0.95 m model** (commit d3ae6b2). Nihok is now a suit worn by a 6 ft person (1.90 m outside,
> `scripts/fit_to_wearer.py`), so the sizes and margins below are for the old model, and Pauli now means the
> wearer lying face down inside it. The poses are a starting
> point; `tools/render.py` and `nihok_pose.py` still hard-code the old standing height (0.7125) and wheel contacts
> (`PRONE_HEIGHT`, `SUPPORT`), so update those before re-running the searches.

How Nihok becomes Pauli, the robot on wheels for Season 2. This is a design study done on the
`n_s_my_robot.urdf.xacro` (read-only), without editing it. Every number here comes from the scripts in
[`tools/`](tools), which read the xacro directly.

![Nihok standing, and Pauli](images/01_nihok_to_pauli.png)

**Pauli pose:** lie face-down on the chest wheels, **head up, legs tucked over the back, hands folded at the sides**.

| Joint | Angle |
|---|---|
| neck / head | −90° / 0° (head straight up, looking forward) |
| hip / knee / ankle (both legs) | 65° / 115° / 90° |
| shoulder / elbow / wrist (left; right is mirrored) | 20° / −110° / −110° |

| | Nihok (standing) | Prone, nothing moved | **Pauli** |
|---|---|---|---|
| Length × width × height | 0.14 × 0.875 × 0.95 m | 0.95 × 0.875 × 0.14 m | **0.37 × 0.48 × 0.32 m** |
| Centre of mass (CoM) | 59.5 cm high | 7.8 cm high, **4.8 cm behind the rear wheels: tips back** | 13.4 cm high, **4.0 cm inside the wheels** |
| Holding torque | — | — | knee 9.4 N·m and hip 0.3 N·m per leg; arms ≈ 0 |

Mass is 74 kg throughout. The legs are 28 kg of it, which is what decides the pose.

## 1. Lying down as it is

The four chest wheels (r = 25 mm) and the castor are on the front of the chest. So the mobile form is Nihok lying
face-down: the whole body pitched 90° forward, with the head pointing in the driving direction. All five contacts
touch the floor exactly, with no joint moved. The chest has 35 mm of ground clearance and the limbs 60 mm.

![Prone, nothing moved](images/02_prone_straight.png)

**It doesn't stay level.** The wheels only cover 13 cm of the body's length (x −0.07 to +0.06 m), and the legs pull
the CoM 4.8 cm behind the rear wheels. Nihok rocks back about 5° onto its toes, the front wheels lift about 1 cm,
and the feet drag. The straight pose is the nicest one for water, but it needs the wheels or the mass moved.

## 2. What "comfortable" means here

A pose has to pass all of these:

1. **Balanced:** the CoM is at least 3 cm inside the wheel contacts.
2. **Nothing drags:** every non-wheel part is at least 2 cm off the floor (or water).
3. **No self-collision:** limbs don't pass through the chest, the neck or each other.
4. **The head can see:** no leg in front of the head. Arms may sit in front, because they are lower than the head.

Among the poses that pass, the most comfortable is the one with the **least motor torque needed to hold it
against gravity**, then the one that is **lowest and shortest**.

## 3. Head up and legs tucked

[`tools/search_legs.py`](tools/search_legs.py) tried 345,000 neck/head/hip/knee/ankle combinations in 5° steps, and
10,135 passed. The obvious "seal" pose (lying on the belly, head up, shins up) still tips back by 1.9 cm, because
the shins stay behind the hips. To balance, the legs have to come forward over the back.

![Seal vs tucked](images/03_head_up_legs_tucked.png)

The trade-off between height and holding torque is lopsided, so the lowest tuck wins:

| Height | Hip / knee / ankle | Holding torque per leg |
|---|---|---|
| **0.32 m (pick)** | **65° / 115° / 90°** | **9.7 N·m** |
| 0.40 m | 70° / 90° / 150° | 9.0 N·m |
| 0.50 m | 75° / 55° / 145° | 6.1 N·m |
| 0.69 m (legs straight up) | 90° / 0° / 0° | 0 N·m |

A neck of −90° (head straight up) beats −45°/−45° by 3 cm in length, and it puts the head highest: the top of
the head is 21 cm above the floor, which matters in water.

## 4. Folding the hands

Lying prone, the arm joints turn about the vertical axis, so the arms move flat in the plane of the floor and
gravity costs them nothing. [`tools/search_arms.py`](tools/search_arms.py) tried 363,000 shoulder/elbow/wrist
folds, and 30,416 passed.

![Arm folds](images/04_arms_folded.png)

| Fold | Shoulder / elbow / wrist | Length × width | CoM inside the wheels |
|---|---|---|---|
| Arms out | 0 / 0 / 0 | 0.37 × 0.875 m | 4.2 cm |
| **P1: hands folded at the sides (pick)** | **20° / −110° / −110°** | **0.37 × 0.48 m** | **4.0 cm** |
| P2: sphinx, paws forward | 45° / 100° / 95° | 0.47 × 0.42 m | 5.7 cm |
| P3: swept back | −20° / −110° / 110° | 0.37 × 0.47 m | 3.0 cm (the limit) |

The arms weigh 14 kg, so sweeping them back pulls the CoM toward the tipping edge. **P1** keeps the length and the
balance. **P2** is the most stable and its paws act like a bow in water, but it is 10 cm longer.

## 5. What the xacro needs before Pauli can exist

| # | Change | Why |
|---|---|---|
| 1 | Neck, head, hip, knee and ankle axes → `0 1 0` | They are diagonal Blender-export leftovers (e.g. `0.707 0.707 0`), so bending a leg also swings it sideways and the tuck isn't possible |
| 2 | Shoulder, elbow and wrist axes → `1 0 0` | Same reason (now `0.707 0 0.707`); prone, this axis points straight up |
| 3 | `effort` > 0 on those joints (knees about 10 N·m or more) | All are `effort="0"` now, so they are unpowered and the robot collapses in Gazebo |
| 4 | Right shoulder and elbow limits → ±3.14 | They are 0..3.14 and can't take the mirrored (negative) angle |
| 5 | Wheel joints → `continuous`, powered | They are `revolute` with a limit of ±3.14 (half a turn) and effort 0; `n_leftsecondary_joint` is locked at 0..0 |
| 6 | Add a DiffDrive plugin | The bridge already passes `cmd_vel`/`odom`/`tf`, but nothing in Gazebo uses them |
| 7 | Move the lidar and IMU off the right thigh (`n_vrightsecondary_link`) | Prone with the legs tucked, the thigh is tilted, so the scan plane isn't horizontal |
| 8 | Add `base_footprint` | The root is `n_chest_link`; Nav2 needs a frame on the floor, and the chest is 0.7125 m up standing but 0.085 m up as Pauli |
| 9 | Spawn Pauli prone in sim: `-z 0.09 -P 1.5708` | Nihok can't roll itself over yet; `n_gazebo.launch.py` only passes `-z` |

Smaller issues:
- The castor's collision sphere (r 17.3 mm) is bigger than its visual sphere (15 mm), so it hangs 2.3 mm below
  the wheels and the front pair may lose grip.
- The wheels are tiny for the weight: 25 mm radius under 74 kg, with a 0.14 m track and a 0.13 m wheelbase.

## 6. Hardware changes that would make Pauli better

These are estimates, not searched yet:

- **Hips on the back face of the chest** (now at mid-thickness): the legs could fold in flat 5 cm layers on the back
  instead of the 32 cm-high arch.
- **Shoulders about 3 cm out from the chest sides** (now on the side faces): the arms could lie flat along the body,
  bringing the width from 0.48 m to about 0.31 m.
- **Rear wheels about 8 cm further back** (x −0.07 → −0.15 m): the straight "swimmer" pose would balance with a 3 cm
  margin, without folding anything.

## Reproduce

```bash
cd design/pauli/tools
python3 render.py            # images/*.png, and prints the numbers above
python3 search_legs.py       # leg tuck search (~1 min)
python3 search_arms.py       # arm fold search (~1.5 min); add --behind to keep the arms behind the head
```

Only `numpy` and `matplotlib` are needed. The scripts read `src/nihok_description/urdf/n_s_my_robot.urdf.xacro`
and pose the joints with the clean axes from section 5 (see [`tools/nihok_pose.py`](tools/nihok_pose.py)).
