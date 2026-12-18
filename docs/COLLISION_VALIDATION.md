# Independent collision validation

This report records how WorkcellFit's collision distance was validated. It is
a validation record, not part of the runtime engine. The engine has no
runtime collision-library dependency: link meshes become convex hulls,
fixtures are boxes, and the project's own GJK code computes the distance.

**Result in one sentence.** The distance function matches closed-form analytic
cases and agrees with the independent C++ engine Python-FCL (0.7.0.11) to
float64 precision on 82 pairs; the only label differences are 4 exact-contact
pairs where both engines report distance 0.0 m and only the collision label
differs by convention.

Two checks exist and they answer different questions. Neither one validates
the convex hull as a model of the real link, the URDF data or what happens
between sampled joint states. Collision screening remains sampled, not
continuous.

## 1. Analytic ground truth

`tests/test_collision_ground_truth.py` checks the distance function against
formulas written directly in the test. No collision library and no GJK code
produces the expected value. All 37 cases pass; the largest absolute error is
below `1e-12` m.

| Case | What is checked | Expected |
| --- | --- | --- |
| Axis-aligned boxes, one axis | 4 offsets | `sum of per-axis gaps`, norm |
| Axis-aligned boxes, two or three axes | 4 size and offset pairs | same axis-gap formula |
| Overlapping boxes | 4 offsets | 0 |
| Exactly touching boxes | face contact and edge contact | 0, labelled collision |
| Small clearances | 1e-2 to 1e-8 m | the gap, within 1e-10 m |
| Gap below 1e-9 m | 1e-10 m | reads 0; documented numerical floor |
| Symmetry and translation | same pair both ways, shifted by 1 m and by 1000 m | same distance |
| Cube rotated 45 degrees about z | against a box face | `d - h*sqrt(2) - h` |
| Two cubes rotated 45 degrees | along x | `d - 2*h*sqrt(2)` |
| Yaw-rotated box, 8 angles | extreme edge against a box face | the gap |
| Freely rotated tetrahedron | extreme vertex against a box face | the gap |
| Octahedron and box | support along x | 1.000 m |
| Rotated cube at face contact | 45 degrees, exact touch | 0, labelled collision |

Two behaviours are important:

- **Touching is a collision in WorkcellFit.** The engine treats a distance at
  or below `1e-9` m as contact. That is the conservative choice for a
  screening tool.
- **The distance floor is about 1 nm.** A gap of `1e-10` m reads as 0,
  because the algorithm stops when the closest point is within `1e-9` m of
  the origin. No robot cell has features at that scale.

Run the analytic tests in the normal project environment:

```bash
./.venv/Scripts/python -m pytest tests/test_collision_ground_truth.py
```

## 2. Independent engine: GJK against Python-FCL

### What the two engines are

Both engines answer one question: how far apart are two convex shapes?

- **GJK** (Gilbert, Johnson, Keerthi) works with *extreme points*. For any
  direction it asks each shape for its farthest vertex. It puts a few such
  points in a small shape (a point, a line, a triangle, a tetrahedron) and
  moves that shape toward the origin of the *difference* of the two bodies.
  If the origin is inside the small shape, the bodies overlap. If not, the
  distance to the nearest face is the clearance. WorkcellFit's version is
  about 90 lines of NumPy in `workcellfit/collision/gjk.py` and was written
  for this project.
- **FCL** (Flexible Collision Library) is a widely used C++ library, and
  python-fcl wraps it. It also uses GJK for convex pairs, but with its own
  C++ implementation, its own simplex solver, a precomputed convex mesh and
  bounding-volume tree, and an extra step (EPA) that reports how deep two
  bodies overlap. MoveIt and other robotics stacks use FCL.

The two are not the same program. They share the *idea*, not the code, the
arithmetic or the author. A match is good evidence that the support function,
simplex handling, tolerance and transform use are correct. It is not proof of
the hull, the URDF or the kinematics: both engines receive the same convex
hulls, so a wrong hull would pass both. Only the analytic tests are
independent of the whole collision idea.

### Method

`workcellfit/collision/crosscheck.py` and `scripts/collision_validation.py`
build a fixed-seed dataset and send each pair to both engines with the same
data:

- same local vertex cloud for each body;
- same 4x4 world pose (GJK transforms the vertices, FCL takes `Transform(R, t)`
  from the same matrix);
- FCL uses `fcl.Convex` of the convex hull, so it sees the same convex body,
  not a primitive approximation;
- FCL's distance is clamped at 0 because it returns a negative penetration
  depth for overlapping bodies.

Categories: separated, near-contact, exact touching, overlapping, translated,
rotated (boxes and random hulls), and UR10e link hulls against 60 mm box
fixtures from random joint configurations. The comparison is validation-only;
no engine module imports `fcl`. The optional tests in
`tests/test_collision_fcl.py` skip when python-fcl is not installed.

### Install and run

python-fcl 0.7.0.11 was installed from a wheel
(`cp311-cp311-win_amd64`) in a separate virtual environment with no compiler
step. It is never added to the project environment and never imported by an
engine module.

```bash
python -m venv "$LOCALAPPDATA/Temp/wcf-fcl-venv"
"$LOCALAPPDATA/Temp/wcf-fcl-venv/Scripts/python" -m pip install python-fcl scipy pyyaml pytest
PYTHONPATH=. "$LOCALAPPDATA/Temp/wcf-fcl-venv/Scripts/python" \
    scripts/collision_validation.py --json results/collision_validation.json
```

The default seed is 20261213. `scripts/check.py` runs this step automatically
when Python-FCL is present in the active environment.

### Result, seed 20261213

Environment: Windows development machine, Python 3.11.9, python-fcl 0.7.0.11.
Numbers are also recorded in `BENCHMARKS.md` section 5.

| Measure | Value |
| --- | ---: |
| Comparisons | 82 |
| Label agreement | 78 of 82 (95.1%) |
| False negatives (GJK clear, FCL colliding) | 0 |
| False positives (GJK colliding, FCL clear) | 4 |
| of those, exact-contact differences | 4 |
| Mean absolute clearance error | 4.4e-18 m |
| Maximum absolute clearance error | 5.6e-17 m |
| Unresolved disagreements | 0 |
| GJK total time | 0.08 s |
| FCL total time | 0.29 s |

All comparisons agree on collision state except the four exact-touch pairs.
Those pairs give 0.0 m in both engines, so the distance is identical; only the
label differs, because FCL's `collide()` needs real overlap while WorkcellFit
calls distance zero a collision. That is a convention, not an error, and it is
conservative.

The same dataset with seeds 7 and 99 gives the same counts, no false
negatives, no unresolved rows, and a maximum error of 1.1e-16 and 6.9e-17 m.
The largest error is float64 round-off in the last bit of a metre value.

Per-category results, seed 20261213:

| Category | Pairs | Label agreement | Max error | GJK time | FCL time |
| --- | ---: | ---: | ---: | ---: | ---: |
| separated | 20 | 20 | 0.000000 mm | 0.011 s | 0.056 s |
| near-contact | 12 | 12 | 0.000000 mm | 0.005 s | 0.035 s |
| touching | 4 | 0 | 0.000000 mm | 0.001 s | 0.008 s |
| overlapping | 8 | 8 | 0.000000 mm | 0.017 s | 0.024 s |
| translated | 10 | 10 | 0.000000 mm | 0.005 s | 0.027 s |
| rotated | 16 | 16 | 0.000000 mm | 0.024 s | 0.048 s |
| robot-link | 12 | 12 | 0.000000 mm | 0.034 s | 0.149 s |

FCL is about four times slower here because each call builds the convex shape
and its bounding-volume tree. That is a setup cost in this harness, not a
fair engine-speed comparison.

## 3. What the numbers support, and what they do not

Supported:

- The GJK distance for convex hulls agrees with an independent implementation
  to float64 precision on 82 pairs, including robot link hulls and rotated
  bodies.
- No false negative was found in any of the three seeds.
- Axis-aligned clearances match a closed-form formula.
- The collision arithmetic is independent of the grid search, robustness and
  dense validation code.

Not supported:

- That the convex hull is a good model of the real link. Both engines use the
  same hull.
- That the URDF, the collision mesh origins or the forward kinematics match
  the physical robot.
- That a sampled path is collision-free. This work validates one distance
  call; it says nothing about what happens between two sampled joint states.
- That FCL is a certified oracle. It is a second implementation, not a
  standard.
- Penetration depth. WorkcellFit reports zero for every overlap; FCL's
  negative depth is clamped away on purpose.
- Contact with real CAD meshes, friction, deformation or safety margins.

The analytic tests do not share FCL's GJK idea, so a shared conceptual error
in both engines would still fail those tests.

## 4. Files to study

- `workcellfit/collision/gjk.py`: support function, simplex update and
  termination for the convex distance.
- `workcellfit/collision/geometry.py`: convex hulls, boxes and vertex
  transforms.
- `workcellfit/collision/scene.py`: UR10e link hulls, fixtures and sampled
  path collision.
- `workcellfit/collision/crosscheck.py`: fixed-seed dataset, GJK and FCL
  queries, report metrics.
- `scripts/collision_validation.py`: reproducible comparison and JSON output.
- `tests/test_collision_ground_truth.py`: closed-form analytic cases.
- `tests/test_collision_fcl.py`: optional comparison tests against Python-FCL.
