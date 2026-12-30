# Maintaining CHORD

This page is for the people who change the code. It gives the reasons and the numbers behind the code, the settings and the tests. [How CHORD works](chord.md) explains the method first, and this page uses its words. [The README](../README.md) says how to build and run the package.

Each figure has a label. "Measured" means that a run of the matching code of release 1.0.0 gave the figure, in simulation. "Measured with this version" means that the code that this page describes gave it. "Measured on a development version" means that an earlier state of the matching code gave it, and the text says what differs where that matters. "Derived" means that the figure follows by arithmetic or algebra. "Inferred" means that the statement fits the measurements but is not proved by them, and the text names the measurement that would settle it. A figure after "+-" is two standard errors, unless the text says otherwise.

## How the figures were made

Most figures come from simulated matches whose true pose is known. This part says how a match was drawn, so that a reader can judge the figures and draw such matches again.

Most figures of this page were measured with release 1.0.0, and nobody has measured them again. The matching code has changed since then in five places. These are the cast, the walls of an occupancy grid, the depth of these walls, the limit of the last stage, and the ring of an earlier scan. A figure that was measured with this version says so where it stands.

### The simulated matches

The rooms come from five public datasets of 2D laser scans, which are aces, fr079, intel, mit_csail and mit_killian. [The note on the test data](../chord_localisation/test/data/README.md) gives their source. A dataset scan covers half a turn. Each simulated match was made in these steps:

1. A dataset scan is closed to a whole turn with its shortest range. Its end-points make a closed polygon, which is the room.
2. A scan is cast against that polygon from the pose of the dataset scan. Its end-points are the corners of the reference map. There are 180 corners for a match against a map, and 360 for a match against a scan.
3. The true pose is drawn evenly inside the room. It lies at least 0.5 m from each corner, and each range from it is longer than 0.5 m.
4. The initial estimate is drawn evenly within 0.2 m of the true pose along x and along y, and within 0.786 rad of its heading. The two rules of step 3 apply to it with 0.25 m.
5. The scan is cast from the true pose with 360 rays, and each range gets Gaussian noise. In the runs with missing rays, some rays are then lost.
6. A wrong map has Gaussian noise of 0.05 m on each corner, along x and along y. The matcher sees only this map. A right map has no such noise. Against a scan, a second scan with its own noise is cast from the initial estimate. Its end-points are the reference.

The checks on development versions also used the rooms of a sixth public dataset. It is the laserazos dataset of A. Censi, which the [X1SMSM paper](https://doi.org/10.1016/j.array.2023.100288) also uses and links.

A match is left out when no pose far enough from the walls is found in a million draws. That happens in 31 of 10000 matches against a map and in 35 of 10000 against a scan. No figure for the noise is given to CHORD, so no match has an acceptance test.

A match is called far off when it ends more than 0.1 m or 0.1 rad from the true pose. A robust deviation is 1.4826 times a median of absolute values, which is the standard deviation for Gaussian noise.

### The settings of FSM and X1SMSM

The two earlier methods ran on the same matches, each with the settings that its authors use for the same task.

| | X1SMSM | FSM against a map | FSM against a scan |
| --- | --- | --- | --- |
| Code | the public code of the paper | `fsm_localisation`, December 2026 | the same |
| Source of the settings | the published runs | the shipped parameter file for amelioration mode | the published scan matching runs |
| Translation steps | 2 | 2 | 5 |
| Bounds of the restarts | 0.2 m and pi/4 rad | 0.2 m and pi/4 rad | 0.2 m and 0.786 rad |
| Rays of the finest virtual scan | 16 times 360 | 8 times 360 | 8 times 360 |
| What it is told about the noise | the noise of the ranges and of the map | nothing | nothing |

X1SMSM is made for maps, and its paper has no settings for scan matching. In scan matching it had the settings for maps, and the noise of the earlier scan as the noise of the map. X1SMSM draws its restarts from the entropy of the machine, so its figures change a little from run to run.

### What the figures can and cannot show

No default of CHORD was chosen on the matches of the accuracy tables. One part is an exception. The second look of the search for the heading was added after wrong headings on these matches. For that part the tables are no independent check.

A run on 19940 fresh matches gave the same picture. At a range noise of 0.03 m, no match against a right map was far off. Against a wrong map it was 6.02 %, and against a scan 0.08 %. Against a scan at 0.10 m it was 2.61 % (measured).

The accuracy tables compare whole methods. They do not say which part of a method makes the difference.

## Casting a virtual scan

The caster finds the nearest edge that each ray meets. It runs about 13 to 23 times in a match (measured), so its cost matters.

The caster goes over the edges once. An edge can only meet the rays that point between the bearings of its two ends, so it is tested against those rays alone. In a room where no wall hides another, that makes about one test for each ray. A loop over all pairs would make one test for each pair of a ray and an edge (derived).

The caster works with inverse ranges until it has seen the last edge. Let d be the direction of a ray and t one end of an edge. Let e be the vector from there to the other end, and write `a x b` for `a.x * b.y - a.y * b.x`. The line of the edge then gives the ray this inverse range (derived):

```
1 / range = (d x e) / (t x e)
```

The right side is linear in d, so no ray needs a division. The nearest wall is the one with the largest inverse range. After the last edge, the caster turns the inverse range of each ray into a range.

- No edge spans more than half a turn. When the bearings of its ends differ by more, the edge passes behind ray 0, where the bearing jumps by a turn. The code then goes the short way round.
- The bearings of the corners come from a polynomial (Abramowitz and Stegun, formula 4.4.49), which is right to 2e-8 rad and has no branches. An approximate bearing cannot make a range wrong. It only chooses which rays are tested, and the test uses the exact coordinates.
- A ray must not be left out by a small error of a bearing. The span of each edge is therefore widened at both ends by 1/1000 of the angle between two rays. For 360 rays that is 1.7e-5 rad, about 870 times the error of the bearing. At 300000 rays the two are about equal (derived). This is why `most_rays_per_turn` is 300000.
- A ray through a corner has to meet one of the two edges there. The test accepts a ray that passes the end of an edge by up to 1e-12 of the length of the edge.
- An edge on one line with the sensor has the product `t x e = 0`, and no ray meets it. This holds only where the product is exactly 0. For a wall at an angle to the axes, rounding can leave about 1e-16 in its place. A ray that points exactly along such a wall then met it in about 30 % of 300000 casts. With release 1.0.0 it was about as often (measured on a development version). The ray and the wall have to agree to about 1e-16 rad for this.
- The directions of the rays are the same for each scan with the same number of rays, so each thread keeps them in a table. The corners are turned into the frame of the sensor and the rays stay as they are. The table holds one number of rays. A thread that changes between two numbers computes the table again at each cast.

At 3600 and 9000 rays, a cast against a map takes 12 to 25 % less time than with release 1.0.0. A cast against a ring with as many edges as rays does not gain. It takes 1 % more time at 3600 rays and 4 % more at 9000 (measured on a development version).

The ranges agree with those of release 1.0.0 to rounding. A match can still end elsewhere. When a match starts at the pose of its ring, each ray goes exactly through a corner. Rounding then decides whether a ray at the end of a jump counts. Of 4985 matches against a scan, 36 moved by more than 0.01 mm, and one of these moved by 177 mm (measured on a development version).

From outside the outline, a ray can miss each edge. It then gets an infinite range. A match never tries a pose outside the reference. The function `solve` does not check its start, so its caller has to give one that lies inside.

A ray that stops at a gap still gets the range to the gap. A step can bring a ray from a wall to a gap, and the slopes of the rays beside it need a range there.

## Occupancy grids

The code turns a grid into closed polygons once, when the map arrives. Each match then casts against edges, as with any other map.

It follows the boundary between the free cells and the others, with the free cell on its left. The cells on the other side are called blocked here. The code then draws the boundary with as few straight parts as fit the cells, at any angle to the rows. A part beside occupied cells is a wall. A part beside unknown cells or beside the end of the grid is a gap.

- Each part runs along the middles of its blocked cells. The map says that the surface lies somewhere in the cell, and the middle is the mean of all places in it (derived). [The depth of the walls](#the-depth-of-the-walls) says how a match corrects this place. A wall of one cell in width becomes a line that is seen from both sides.
- A single blocked cell between free cells would shrink to a point and stop no ray, so it keeps its four sides.
- Two occupied cells can touch at a corner only, as in a thin wall that runs across the grid at 45 degrees. The boundary then turns left and stays beside the same free cell. The two cells belong to one wall, and no ray passes between them.
- A wall through the middles of its cells ends half a cell too early at a free end. A ray that just met this end can pass it (derived).
- A free area that no occupied cell borders is left out, and its cells count as unknown. No ray from there meets a wall, so a match that starts there has no result in any case (derived).

### Which straight line fits a run of cells

The code looks for a line that crosses each blocked cell of a run and no free cell beside the run. Give a line the normal n with `|n.x| + |n.y| = 1` and the offset c, with all lengths in cells. The line crosses the cell with the middle m when `|n * m - c| < 1/2` (derived). A wall therefore passes within half a cell of the middle of each cell that it marks, along a row or along a column.

Take the lines whose normal lies in one quadrant. The condition is then linear in two numbers, which are the share of y in the normal and the offset c. The lines that cross all cells of a run make a convex polygon in these two numbers, and each further cell cuts it. The run goes on until no line is left (derived).

- The free cells beside the run cut the polygon too, because the wall crosses none of them. Without this rule, one diagonal line would take the place of a pillar of 2 by 2 cells (derived).
- The cells of a straight wall all cut the polygon at nearly the same point. The code keeps one corner there and not one for each cell. Without this rule, the time for a straight wall grew with the square of its length (measured on a development version).

### How a boundary is split into parts

The code takes the split with the fewest parts. Of all such splits it takes the one with the least sum of the squared distances between the lines and the middles of their cells.

The code first goes as far as possible from each start. This gives the fewest parts, and the last place at which each part can start. It then goes back from the last part to the first, and finds the best end for each start. Two facts keep the time short. A run that starts earlier reaches no farther, and a run that ends later has no smaller sum of squares (both derived).

| Grid | Time of the conversion |
| --- | --- |
| Hall of 8000 by 60 cells with straight walls | 0.035 s |
| The same with a step of one row in the wall every 1000 cells | 0.039 s |
| 4000 by 4000 cells, only the outer walls | 0.73 s |
| 4000 by 4000 cells, a wall every 40 rows with a step every 1000 cells | 1.17 s |
| 4000 by 4000 cells, 10 % of the cells occupied at random | 3.99 s |
| Three maps of halls | 0.04, 0.07 and 0.09 s |

The times are the least of three runs on one core, with other work on the machine (measured with this version). Release 1.0.0 took 0.3 to 0.7 s for grids of 4000 by 4000 cells (measured in another run). The node handles no scan and no estimate while it converts a map (read from the code).

### The line of a part

The code draws a part along the line with the least squares of the distances to the middles of its cells.

- Each cell of the run counts once. A cell that touches the free cells at a corner only counts too. Without it, the middles would lie too near to the free cells by half the sine of the tilt, in cells. That is 0.85 cm at 20 degrees with cells of 5 cm (derived).
- The middles of the free cells have to lie on the left of the line, and the middles of the cells behind the wall on its right. This has to hold between the first and the last cell that the line crosses. A part whose line breaks this rule takes the line in the middle of all those that cross its cells. On three maps of halls this happened to 1 of 9335 parts, and that part was a gap (measured on a development version that draws these maps as this version does).

On synthetic grids without errors, the outline then lies near the true walls. The median distance was 0.02 cells at a tilt of 3 degrees and of 20 degrees. With release 1.0.0 it was 0.30 and 0.28 cells. Without a tilt it is 0.30 cells for both, because a wall along a row can lie anywhere in its cells (measured on a development version).

### Where two parts meet

Two parts of one kind meet where their lines cross. Both lines have to cross their end cell there, and the point has to lie in one of the two end cells. Otherwise each part ends in the last cell that its line crosses, and each cell between these two gets a corner at its middle.

The outline keeps one rule. The middle of each free cell lies inside, and no edge passes between the middles of two free cells that share a side. So a doorway of one cell in width stays open. The rule does not hold for a free area without a wall, because that area is left out.

There is no closed proof of this rule. Each corner lies in a blocked cell. An edge that joins two blocked cells which follow one another can at most touch the middle of the free cell inside the turn (both derived). The open step is an edge along the line of a part. Nobody has proved that such an edge never parts the middles of two neighbouring free cells. The evidence is a run on random grids. In 72000 random grids with 7303640 free middles, no middle lay outside and no pair was parted (measured with this version). The same held for 900000 further random grids with 43290308 free middles, and for three maps of halls (measured on a development version).

### What the outline loses

- The outline depends slightly on how the map is turned or mirrored. The first side that the code meets decides where the split begins. In rooms with pillars and a doorway, 90 % of the rays agreed to 0.004 cells after a turn or a mirror. For 99 % it was 0.16 cells, and 0.08 % of the rays differed by more than 3 cells (measured on a development version).
- A world whose walls are the cells themselves is not a world of straight walls. A simulator that lets a ray stop in the first occupied cell of a map makes such a world. In two of them the mean position error of the corrections was 13.0 and 12.5 % larger than with release 1.0.0 (measured on a development version, with the depth of the walls).
- A pillar of two to four cells looks narrower than its cells are, because it is drawn along one line or close to one. From one direction it can even vanish. An example is a pillar of two cells in one row and two in the next row, one cell aside. Seen along its line, it stops no ray. The table gives the mean share of the true width that the rays see, from 48 directions (all measured on a development version).

| Cells of the pillar | Release 1.0.0 | Straight walls |
| --- | --- | --- |
| 2 | 0.46 | 0.35 |
| 3 | 0.60 | 0.48 |
| 4 | 0.63 | 0.51 |

## The harmonics and the transform

The code computes the harmonics with FFTW. The harmonics of a low stage are the first ones of a high stage, so one transform of the range differences serves all stages. It is repeated only when the pose moves or when other rays count.

In the cost, harmonic 0 has the weight 1 and the harmonics from 1 on have the weight 2. A real signal has a mirrored harmonic for each of the latter, and the weight 2 stands for the pair. With all harmonics, the cost is then the number of rays times the sum of the squared range differences (derived, Parseval's identity).

- The plan is made with `FFTW_ESTIMATE`. The other usual flag, `FFTW_MEASURE`, times several plans and takes the fastest one. The choice and the last bits of a result could then change from run to run. With `FFTW_ESTIMATE` a run repeats to the last bit on the same machine and build.
- FFTW allows only its transforms to run at the same time. No other call of FFTW is safe beside another one. The code therefore holds a lock of its own while it makes or destroys a plan. The lock is private to the library, so a program that calls FFTW itself has to keep its own calls apart.
- A schedule that ends at harmonic K needs at least `2 * (K + 1)` rays. The Jacobian of harmonic K uses harmonic K + 1, and a scan of n rays has harmonics up to n / 2. With K = 64 that is 130 rays (derived). The constructor of the estimator refuses a lower number, and a match refuses a scan with another number of rays.

## How a step finds its direction

The Jacobian says how the harmonics change when the pose changes. The code computes it from the slope of the virtual scan at each ray.

Take one ray with the unit vector u, and v, which is u after a quarter turn to the left. Let d be its range and t the change of the logarithm of d with the bearing. When the sensor moves by a small shift s and turns by a small angle a, the range changes by (derived)

```
change of d = (-u + t * v) . s + (change of d with the bearing) * a
```

To see this, write the wall point as `q + d * u`. Let `d'` be the change of d with the bearing. The wall runs along `d' * u + d * v`, so `d * u - d' * v` is normal to it. The new end-point has to stay on the wall. That gives the first term, with `t = d' / d`. On a wall, t is the tangent of the angle between the ray and the normal of the wall.

The harmonics of these changes make up the Jacobian. A product with u moves each harmonic by one place, so three transforms give the whole Jacobian. They are the transforms of the weights of the rays, of the weights times t, and of the weights times `d'`. No ray needs a sine or a cosine of its own.

### The jumps of the virtual scan

Where one wall hides another, the range jumps from one ray to the next. A move of the sensor carries the jump over the rays, and each ray that it passes changes its range by the whole jump. The cost cuts each range difference to the limit, so it sees only a change of the size of the limit. The slope therefore counts a jump only up to the limit, relative to the nearer of the two ranges. The jump moves with the end of the nearer wall, and that is why the nearer range counts.

A steep wall can also change the range by more than the limit from ray to ray, and this change must stay whole. The changes on both sides of it are then about as large. So a change is cut only to the largest of three values, which are the limit and the two changes beside it.

The cut decides whether the Jacobian fits the cost. The table compares three forms of the Jacobian with central differences of the limited harmonics 0 to 64. The limit is 0.12 m. The 59 poses lie in rooms of aces, 0.02 m and 0.005 rad from the true pose. Each cell is the size of the error divided by the size of the Jacobian, as the median and the 90th percentile (measured with a Python implementation used during development).

| Form | Columns of the position | Column of the heading |
| --- | --- | --- |
| The jumps are not cut | 1.54 and 2.24 | 5.54 and 11.5 |
| The jumps are cut to the limit, all rays | 1.29 and 1.94 | 5.38 and 11.4 |
| The jumps are cut, only rays within the limit | 0.034 and 0.118 | 0.18 and 0.25 |

### Rays beyond the limit

The cut range difference of a ray beyond the limit does not change when the pose moves a little. Its row of the exact Jacobian is therefore zero, as the last row of the table shows. Up to the stage with K = 12 the code keeps such a ray in the Jacobian all the same. The ray then pulls the pose towards its wall. Far from the true pose, these rays say where to go. In a corridor, only the few rays that meet the end walls fix the position along it. At the start they can all lie beyond the limit (derived).

On the simulated matches the effect is small. Without such rays from the first stage on, the mean position error changed by +0.4 to +2.1 %. With them in all stages it changed by -1.9 +- 1.1 % against a wrong map. In the other three groups it changed by -0.6 to +1.3 % (measured, see [the trial of the settings](#a-trial-of-the-settings)).

## The search for the heading

The search finds the heading at which the stages begin. It turns one virtual scan instead of casting one for each heading.

The first stage matches harmonics up to 8. Harmonic 8 has a period of 45 degrees, so its angle says something about the heading only within much less than half of that (derived). The initial heading can be 45 degrees off, so the search comes first.

A turn of the sensor by m rays moves the virtual scan by m places. This is exact, because the rays of the turned sensor are rays of the sensor before the turn (derived). The turns go in steps of `n / 130` rays, rounded down, for a scan of n rays. That gives the highest harmonic of the schedule two samples in each period. With 360 rays a step is 2 rays, and with 900 rays it is 6 rays.

### Why the search gives each turn two scores

The first score of a turn is the mean absolute range difference. It grows with the size of a difference and not with its square, so a few differences of many metres do not decide the heading.

The first score can be least at a wrong heading. The position of the initial estimate is up to 0.28 m off, so the range differences do not vanish at the true heading. In a room about 1 m wide, the wrong position can raise the score there above the score at a wrong heading. The code therefore gives a second score to some of the turns. These are each turn whose first score is no larger than that of its two neighbours, and the turn 0, which is the initial heading.

1. The turn with the least first score gives the limit on a range difference. The limit is `limit_deviations * 1.4826` times the median absolute range difference there. One limit holds for all turns.
2. For each candidate, the code solves two linear equations. They give the shift of the position that fits the range differences best to first order. Each difference is cut to the limit, and the shift is clamped to `bound_xy_m`.
3. The second score is the mean absolute range difference that is left after the shift. These differences are not cut.

The turn is chosen by the second scores alone. The first scores only name the candidates and give the limit. The shift is thrown away, because the stages find the position better than one linear step does. The second look needs no further cast.

An early version chose the heading by the first score alone. In four rooms of the datasets of about that size, 704 of its 12000 matches ended at a wrong heading. With the second score it was 330 (measured on development versions). The fault is smaller now and not cured. In a room of 1 m by 1.1 m, 97 of 2511 starts still ended at a wrong pose (measured).

### The limit below which two turns fit equally well

In a room that looks the same after a turn, several turns fit the scan equally well. The turn with the least score would then be a choice made by the noise. The code asks instead whether the scan really speaks for another heading, and keeps the turn nearest to the initial heading when it does not.

The limit follows from the scan. The score of a turn is the mean of the absolute range differences of the n rays that count there. Let these absolute differences have the deviation s. The errors of different rays are independent, so the score has the deviation `s / sqrt(n)`. At two turns that fit equally well, s is the same. Both scores hold the noise of the same scan, which moves them the same way, so their covariance is not negative. The deviation of the difference of the two scores is then at most `s * sqrt(1 / n_1 + 1 / n_2)` (derived). Two turns fit equally well when their scores lie closer together than

```
limit = limit_deviations * s * sqrt(1 / n_1 + 1 / n_2)
s     = 1.4826 * median of |a_i - median of a|
```

Here `a` holds the absolute range differences at the candidate with the least second score. `n_1` and `n_2` are the numbers of rays that count at the two turns. The code takes the candidate nearest to the turn 0 among those within the limit of the least score. Of two that are equally near, it takes the one with the lower score.

- The value s comes from a median, so a few rays that show a real difference do not widen the limit.
- The rule has no setting of its own. `limit_deviations` already says from how many deviations on the library takes a range difference for real. A very large value makes all turns equal, and the search then keeps the initial heading.
- With noise alone, one comparison goes wrong with a probability of at most 3.2e-5, the tail of a Gaussian beyond 4 deviations. With 360 rays at most 45 turns are compared. So noise moves the search away from the initial heading in at most 0.14 % of the matches in such a room (derived).
- The rule keeps a wrong heading when too few rays show the right one. Take a room with eight equal walls, 720 rays, a range noise of 0.03 m, and a niche of 0.5 m depth in one wall. The limit is 0.0037 m, and m rays that see the niche raise the score by `0.5 m * m / 720`. The rule needs about 6 such rays (derived).

The next table shows the rule in rooms that look the same after a turn. Each match starts at the true heading, up to 0.1 m off along x and along y. The corners lie 3 m from the centre, where the scanner stands. Each cell holds three shares, at a range noise of 0, 0.01 and 0.03 m. A share counts the matches whose heading ends more than one step of the search from the true one, of 2000 matches (measured). A step is 2 degrees with 360 rays and 2.5 degrees with 720.

| Room | The search alone | The whole match | The stages without the search |
| --- | --- | --- | --- |
| 8 walls, 720 rays | 0 | 0 | 0 |
| 12 walls, 360 rays | 0 | 37, 53 and 55 % | 37, 53 and 55 % |
| 180 walls, 360 rays | 0 | 25, 90 and 90 % | 25, 90 and 90 % |
| 2000 walls, 360 rays | 0 | 21, 87 and 86 % | 20, 87 and 86 % |

So the search keeps the heading, and in three of the rooms the stages turn it away by themselves. The low harmonics say next to nothing about the heading there, so a step in the heading is noise divided by nearly nothing (inferred). The normal equations of the first stage, printed for such a room, would settle it. A cure would have to change the stages.

## The stages

A stage takes damped Gauss-Newton steps on harmonics 0 to K. The order of the harmonics is what makes the method find the pose from farther away.

- The limit on the range differences and the weights of the rays are set at the current pose. They stay the same while a step is tried, so the costs before and after a step are sums over the same rays.
- The damping starts anew in each stage. After a rejected step it is multiplied by `damping_up`, and after a kept step it is divided by `damping_down`.
- `ridge` keeps the linear system solvable when the rays do not fix the pose.
- Two rays beside a jump share its slope. From K = 16 on, one of the two is often beyond the limit and leaves the Jacobian. Half of the slope of the jump is then lost (derived).

One stage with K = 64 in place of the seven stages shows what the order is worth. In scan matching at a range noise of 0.10 m, the share of matches far off rose from 2.6 % to 15.7 %. At 0.03 m it rose from 0.08 % to 2.05 %. Against a right map the mean position error rose by 5.3 +- 4.1 %. Against a wrong map it fell by 4.5 +- 1.9 % (all measured, about 5000 matches in each group). So scan matching needs the coarse stages.

The schedule ends at K = 64 because more harmonics gain little. The table gives the error that the harmonics 0 to K allow at best, divided by the least error that all rays allow. It is the median over 300 poses in rooms of aces (computed from the Jacobians of the scans, with a Python implementation used during development).

| K | 1 | 2 | 4 | 8 | 16 | 32 | 64 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Position | 21.1 | 2.23 | 1.68 | 1.33 | 1.15 | 1.06 | 1.00 |
| Heading | 429 | 6.44 | 3.67 | 2.22 | 1.48 | 1.13 | 0.96 |

The first column shows why one harmonic cannot fix a pose. The last ratio is below 1 because the two sides use different Jacobians. The one of the harmonics counts the jumps of the scan, and the one of the rays does not.

### The choice of the pose

Each stage lowers a cost of its own, with a limit that follows the pose. The last pose therefore need not be the best one. The candidates are the pose at which the stages began and the pose at the end of each stage that moved.

One limit has to hold for all candidates, because two costs with different limits cannot be compared. The least median of the absolute range differences among the candidates gives this limit. The candidate with the least mean of the squared range differences, each cut to the limit, wins. When a candidate fits without any difference, the limit is zero and all costs are zero. The candidate with the least median then wins, so a perfect fit is not lost.

## The last stage

The stages leave three things undone. They leave out what the harmonics above 64 say. They take no step shorter than 1 mm and 0.0001 rad. They also let a ray beyond the limit pull. The last stage does these three things with Gauss-Newton steps on the ranges themselves:

- The limit is computed at the chosen pose, before the first step, and [it settles there](#the-limit-that-settles). It then stays the same, so all steps lower one function of the pose. That function is the mean of the squared range differences, each cut to the limit.
- Only the rays within the limit enter the normal equations. A ray beyond the limit does not pull at all.
- A step has no damping until a try fails to lower the cost. The next try then has the damping `max(damping, damping_start) * damping_up`.
- The stage ends when `sqrt(step' * H * step) / deviation` is below `last_stage_tolerance`. Here `H` is the matrix of the normal equations, and `deviation` is the limit divided by `limit_deviations`. `H` divided by the square of the deviation is the inverse of the covariance of a least-squares estimate. The figure is therefore the length of the step in deviations of the estimate (derived). It needs no setting in metres or radians.
- The stage does not run when the limit is zero or infinite. That happens at a perfect fit, and when no ray counts.
- Against an occupancy grid, [the depth of the walls](#the-depth-of-the-walls) can be a fourth unknown beside x, y and heading.

Without its steps, the median heading error grows by 1 to 10 %. The mean position error grows by 2.7 +- 0.8 % against a right map and by 1.5 +- 0.5 % against a wrong map. In scan matching it falls instead. The fall is 1.9 +- 0.8 % at a range noise of 0.03 m and 0.8 +- 0.4 % at 0.10 m (measured). So the last stage pays against a map, and in scan matching it trades a little position for heading. The covariance needs the last stage, because it takes the rays and the limit of that stage.

### The limit that settles

The code takes the limit of the last stage again from the rays within the limit, until it falls no further. This keeps rays that meet things which the reference lacks from widening the limit.

Let a share e below one half of the rays be wrong by more than the limit that is taken once. The median of all sizes is then the quantile `0.5 / (1 - e)` of the sizes of the right ones. With Gaussian noise the limit grows by the factor (derived)

```
factor = 1.4826 * inverse of the normal distribution at (0.5 + 0.25 / (1 - e))
```

| Wrong rays | 0 | 10 % | 20 % | 30 % | 40 % | 45 % | 49 % |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Limit taken once, times the right one | 1.00 | 1.13 | 1.32 | 1.58 | 2.05 | 2.51 | 3.46 |
| Settled limit, times the right one | 1.00 | 1.00 | 1.01 | 1.01 | 1.02 | 1.03 | 1.03 |

The first row follows from the formula, and the second one was computed from drawn Gaussian numbers. The errors of the wrong rays were drawn evenly between -100 and 100 deviations of the right ones. So 4 % of the wrong rays lie within the right limit, and they widen the settled one a little. When every wrong ray lies beyond the limit that is taken once, the settled limit is 1.00 times the right one at 10, 30 and 45 % of wrong rays (measured on drawn numbers).

- The code leaves out the rays beyond the limit and takes the median of the others. The limit cannot rise by this, and each round that goes on leaves out at least one ray. So the rounds end (derived).
- For Gaussian noise the cut at four deviations leaves the median nearly where it was. A scan without wrong rays therefore keeps its limit (derived). In nine groups of simulated matches the mean position error changed by -0.17 to +0.15 % (measured on a development version).
- The rule has no setting of its own. When more than half of the rays are wrong, no rule that begins with the median of all rays can work (derived).
- Only the last stage uses the rule, because the pose has to be near. At a wrong pose the right range differences have a long tail, and the settled limit cuts it off. The rule in all stages was tried on two recordings of a truck with a SICK LRS-4000. Each scan was corrected from several starts. Then 37 and 21 % of the starts ended more than 5 cm away from the result of the first start. Without the rule it was 16 and 12 % (measured on a development version, over 69 and 62 scans).

The next table shows what the rule does. The wrong rays lie in eight blocks around the turn, and they end at 20 to 90 % of the way to the wall. The corridor is 30 by 2.4 m. The hall has the shape of an L of up to 40 by 25 m, with five pillars. Both have 720 rays. The room is the example room with 360 rays. The range noise is 0.01 m, and the start is up to 0.05 m and 0.05 rad off. A cell gives how many of 3000 matches ended more than 30 mm off. The first number is that with the limit taken once, and the second one that with the settled limit (measured with this version).

| Wrong rays | Corridor | Hall | Room |
| --- | --- | --- | --- |
| 0 | 0 and 0 | 0 and 0 | 0 and 0 |
| 15 % | 21 and 33 | 0 and 0 | 0 and 0 |
| 20 % | 161 and 185 | 0 and 0 | 0 and 0 |
| 25 % | 319 and 344 | 0 and 0 | 1 and 1 |
| 30 % | 497 and 520 | 0 and 0 | 1 and 1 |
| 35 % | 647 and 632 | 3 and 0 | 3 and 2 |
| 40 % | 812 and 729 | 43 and 6 | 150 and 64 |
| 45 % | 996 and 851 | 347 and 38 | 792 and 278 |
| 50 % | 1742 and 1209 | 2528 and 307 | 1892 and 784 |

From 35 % on the rule gains in all three. In the corridor it loses below that. [Where the settled limit loses](#where-the-settled-limit-loses) says why.

## The depth of the walls

Against an occupancy grid, the last stage solves how deep all walls together lie behind their drawn place, beside x, y and heading.

### Why there is a depth

A grid does not say where in a cell the surface lies, so each wall is drawn through the middles of its cells. The error of that place is largely the same for all walls, because one program marks all cells by one rule. The table shows it on 150 simulated grids with 10 matches each, at 3600 rays and a range noise of 0.01 m. In the last three rows, 80 simulated scans marked the cells, and a cell is occupied from a share of hits on. A cell gives the mean position error in millimetres (measured on a development version).

| How the cells were marked | Release 1.0.0 | Straight walls | Straight walls with the depth |
| --- | --- | --- | --- |
| Each cell that a wall touches | 2.48 | 0.77 | 0.77 |
| Each cell that holds a piece of wall of at least half a cell in length | 3.06 | 0.68 | 0.68 |
| From 10 % of the hits on | 6.36 | 4.90 | 3.09 |
| From 25 % of the hits on | 3.36 | 4.06 | 3.12 |
| From 50 % of the hits on | 8.95 | 10.73 | 3.45 |

Without the depth, straight walls make the last two rows worse than release 1.0.0. The drawn walls lay 5.8 and 20.5 mm too deep there in the mean. With all walls moved by these distances, the errors fell to 3.32 and 3.58 mm (measured on a development version).

### The equation

Let all walls lie deeper than drawn by D, along their normals. Let a be the angle between ray i and the normal of its wall. The range of the ray then grows by `D / cos(a)`. The relative slope t of the ray is the tangent of a, so this is `D * sqrt(1 + t^2)` (derived). The root is the rate of the depth.

- The code computes the root for the two changes beside a ray and takes their mean, as it does for the slopes. The root of the mean slope is wrong beside a corner. It doubled the false information there, with 0.187 against 0.090 (computed for two exact walls).
- The code takes the depth out of the equations first and keeps it within its bound. The pose is then the best one with that depth. The damping acts on x, y and heading only.
- A trial is judged by its own depth and its own rates.
- The first depth comes from the equations at the chosen pose. The limit is then taken once more from the range differences that are left after this depth, and the lower of the two limits holds.
- The length of a step that ends the stage counts the depth too.

### The bound

The bound is half a cell to either side, and the reference carries it as `depth_bound_m`. A polygon and the ring of a scan have the bound 0. The code then solves no depth, and the result is that of three unknowns.

Half a cell follows from the grid when the wall passes through the front cell (derived). A mapping program with scattered end-points can mark a cell before or behind the wall. Half a cell is then enough on average while the scatter across the wall stays below about 0.4 cells (derived). The scatter is not in the grid, so the code cannot know it.

### When the depth is solved

The code solves the depth only when the scan fixes it. Take the sum of the squared rates of the rays within the limit. Let S be the part of this sum that is left after x, y and heading have explained what they can. The depth is solved when both of these hold:

- S is more than `least_depth_share` of the sum.
- One deviation of the depth is smaller than its bound. That deviation is the deviation of the range differences divided by the root of S (derived).

Otherwise the depth stays 0, and the field `depth_m` of the result is empty.

The first rule is there for a sensor that sees one wall, or two walls that meet in a corner. A depth then does the same to nearly all ranges as a move of the sensor. Only the rays beside corners say otherwise, and their rates are not exact. With the second rule alone, the position error in a corner rose from 0.47 to 24.8 mm (measured on a development version). In simulated scenes in which the depth cannot be found, the share was at most 0.015 in 95 % of the matches. In scenes in which it can be found, it was at least 0.26 in 95 % of them. On two recordings of trucks it was at least 0.09 in 95 % (measured on a development version). The default of 0.05 is a choice between these figures and does not follow from them.

### What a result says about the depth

The field `depth_m` is positive when the walls lie behind their drawn place. After a failed acceptance test, the depth of the best restart goes into the result together with its pose. The virtual scan and the spread of a result do not contain the depth (read from the code).

A depth that is found need not be one constant of the map. On four recordings of a truck with a Pepperl+Fuchs R2000 UHD, its median was 14 to 18 mm. Two recordings of a truck with a SICK LRS-4000 were corrected against an older map. There, 48 and 50 % of the corrections had the depth on its bound of 25 mm, and the depth changed with the place of the truck (all measured on a development version). It then takes up another error of the map too, or the depth differs between parts of that map (inferred). A depth for each part of the hall would tell the two apart.

The search for the depth makes a correction slower. On a recording of a truck with a SICK LRS-4000 at 9000 rays, the median time of a correction was 1.18 times that without the depth, and a correction had 2.7 more casts in the mean. Outside the casts, about two thirds of the added time went to the slopes of the virtual scans (all measured).

## Missing rays and bridges

The code gives each ray the weight 1 or 0, and bridges short runs of missing rays in the early stages. The weights are set at the current pose and hold for the tries of the step from it.

Let a and b be the ranges of the two measured rays beside a run. Take a ray between them, at the angle s from the first and t from the second. It meets the edge between their end-points at the range `a * b * sin(s + t) / (a * sin(s) + b * sin(t))` (derived). That is the range of a bridge.

Two settings control the bridges. `widest_bridge_rad` says which run is short, in the scan and in the ring of an earlier scan. `bridges_below_harmonic` says how long the bridges in the scan hold. The trial below had a range noise of 0.03 m, and each of the two scans lost its own rays at random. Each cell gives the change of the mean position error, and the share of matches far off. It covers about 5000 fresh matches (measured).

| Change | Against a scan, 10 % missing | Against a scan, 30 % missing |
| --- | --- | --- |
| the defaults, 0.09 rad and 32 | 0, 0.28 % | 0, 0.86 % |
| no bridge at all | +16.0 +- 4.7, 0.60 % | +40.8 +- 6.4, 2.75 % |
| `widest_bridge_rad` for 1 ray of 360 | +1.0 +- 2.6, 0.24 % | +10.8 +- 5.2, 1.59 % |
| `widest_bridge_rad` for 2 rays | -0.9 +- 1.3, 0.24 % | +3.1 +- 3.6, 1.08 % |
| `widest_bridge_rad` for 8 rays | 0.0 +- 0.0, 0.28 % | +1.3 +- 2.1, 0.96 % |
| no bridges in the scan, but in the ring | +2.4 +- 2.9, 0.40 % | +5.7 +- 4.3, 1.30 % |
| bridges in the scan up to K = 48 | +1.2 +- 1.1, 0.30 % | -0.5 +- 1.2, 0.94 % |
| bridges in the scan in all stages | +1.2 +- 1.2, 0.30 % | -0.9 +- 1.4, 0.94 % |

The bridges in the ring are worth the most. Without them, each missing ray of the earlier scan leaves a gap, and the rays of the new scan that stop there do not count. The bridges in the scan itself lower the error only when many rays are missing. How long they hold changes the mean error by about 1 % at most. Runs of 2, 4 and 8 rays cannot be told apart. The default of 0.09 rad stands for 4 rays of 360. The bridges end before the detail is matched, because a straight bridge cuts the corners of a room. Against a map no change moves the mean error by more than 1 % (measured).

At some poses no ray counts. All range differences then have the weight 0, the step is zero, and the stages end where they began. The median and the cost of such a candidate are infinite, so each other candidate is better. When the spread of the result is infinite, the match has no result.

The next table gives the errors with missing rays, at a range noise of 0.03 m and with a right map. In scan matching each of the two scans loses its own rays. Each cell holds the median and the 99th percentile of the position error in millimetres, and the share of matches far off. It covers about 5000 matches (measured).

| Missing | Against a map | Against a scan |
| --- | --- | --- |
| none | 2.4 and 16, 0.00 % | 4.4 and 49, 0.14 % |
| 10 % at random | 2.5 and 17, 0.04 % | 4.9 and 60, 0.24 % |
| 30 % at random | 2.8 and 20, 0.02 % | 6.2 and 96, 0.92 % |
| 10 % in one block | 2.5 and 19, 0.06 % | 4.9 and 77, 0.48 % |
| 25 % in one block | 3.0 and 24, 0.02 % | 6.6 and 162, 2.29 % |

## The noise of the ring

Before the end-points of an earlier scan become its ring, the code moves them onto straight walls that fit their neighbours. Each end-point moves along its ray only. So the order of the end-points and the numbers of the gaps and the jumps stay the same.

### Why the end-points move

The noise of the ring was the main error of the odometry on simulated drives. On 12 drives of 50 m with 3600 rays, a ring without noise lowered the median position error over 20 m of path. It fell to 0.35, 0.22 and 0.10 of that of release 1.0.0, at a range noise of 0.01, 0.03 and 0.10 m (measured on a development version).

Take a wall that the rays meet squarely at the range r, with the angle d between two rays. Two neighbouring end-points lie `r * d` apart. Noise of the deviation s on each range tilts the edge between them by a slope with the deviation (derived)

```
sqrt(2) * s / (r * d)
```

At 3600 rays, 5 m and a noise of 0.01 m this slope is 1.6, and at 360 rays it is 0.16 (derived). With a slope above 1 the ring is a zigzag. A ray that comes from another place then stops at the first fold, and the virtual scan jumps from ray to ray.

### How wide the window is

A line through the end-points of several rays is less tilted by the noise than an edge between two of them. The code takes the end-points of a window of rays around each ray, and fits a line through them by least squares. The window grows from the ray alone to 3, 5, 9 and 17 rays and so on, and to half a turn at most. The end-point goes to the place where its ray meets the last line that the two rules below allow.

Let V be the variance of the slope of the line for a noise of 1. For a window it is 1 over the sum of the squared distances of the end-points from their mean, across the ray. For the ray alone it is `2 / (r * d)^2`, which is that of the edge to the next ray (derived).

The first rule says when the window is wide enough. It stops growing when

```
s^2 * V <= 1 + t^2
```

Here V belongs to the window so far, and t is the slope of the line of the next wider one. The rule compares two lengths. For one unit across the ray, the wall is the vector (1, t), and its squared length is `1 + t^2`. Noise at one deviation adds a vector along the ray with the squared length `s^2 * V`. When the two are equally long, their sum halves the angle between them. Let a be the angle whose tangent is t. The wall then lies `90 - a` degrees from the ray for one sign of the noise, and `90 + a` degrees for the other. The noise tilts it by half of that (derived):

```
(90 - a) / 2 = 45 - a / 2
(90 + a) / 2 = 45 + a / 2
```

The mean of the two is 45 degrees, which is half a right angle, whatever the slant of the wall is (derived). So the window grows until the noise tilts the wall by less than that in the mean of both signs, at one deviation.

With few rays the first rule leaves most end-points alone. For example, 360 rays meet a wall at 5 m squarely. Their end-points stay where they are up to a noise of 0.06 m (derived).

The second rule says when the window is too wide. The range that the new line gives has to agree with the range of each narrower window, or the code keeps the window before. Let q be the variance of the range at the ray for a noise of 1. The two ranges agree when they differ by at most

```
limit_deviations * s * sqrt(q_narrow - q_wide)
```

The root is the deviation of their difference. On a straight wall both ranges are right in the mean. The range of the wider window is the best linear estimate from its rays. The narrower one uses a part of the same rays. The difference of the two is then uncorrelated with the best estimate. The variance of the difference is therefore the difference of the two variances (derived). When a corner or a jump lies in the window, the two ranges disagree by more than that.

- The noise s comes from the second differences of the scan, as in [the rule for a jump](#the-rule-for-a-jump-of-an-earlier-scan). The jumps themselves come from the ranges as the scan gave them.
- A window with fewer than three measured rays decides nothing, and the code goes on to the next wider one. A line through two end-points passes exactly through both, so rounding would decide both rules. Without this condition, the end-points beside a missing ray had an RMS error of 27.3 mm at 3600 rays and a noise of 0.03 m. With it they had 11.5 mm (measured on a development version).
- The line is fitted to the end-points and not to inverse ranges. The mean of an inverse range is too large by the factor `1 + s^2 / r^2` (derived), and this would move all walls the same way.
- The "one deviation" of the first rule does not follow from the derivation. It was chosen after a trial. The trial had steps between keyframes in worlds that were made from occupancy grids. The factors were 0.7, 1, 2 and 4. At a noise of 0.01 m the errors were 0.97, 0.98, 1.03 and 1.14 times those of release 1.0.0. At 0.03 m it was 0.87, 0.87, 0.94 and 1.04 (measured on a development version).

The next table gives what the moved end-points do to the odometry. It holds the median position error over 20 m of path, as a share of that of release 1.0.0 (measured on a development version). The simulated scans have 3600 rays.

| Data | Noise of 0.01 m | 0.03 m | 0.10 m |
| --- | --- | --- | --- |
| 12 simulated drives between walls that are polygons | 0.55 | 0.33 | 0.21 |
| 30 simulated drives in worlds made from occupancy grids | 1.00 | 0.91 | 0.77 |

On recordings of two moving trucks the share was 1.01 and 1.05 (measured on a development version).

The node makes the ring again for each match. At 3600 rays this takes 0.76 ms, against 0.24 ms with release 1.0.0, on a machine with other work. In another run it took 0.33 ms at 3600 rays and 1.07 ms at 9000 (measured on development versions).

### What the ring loses

- A corner is rounded. In the mean of 400 scans, the worst end-point at an inner corner lay up to 0.5 deviations of the noise off. At an outer corner and at the end of a step of 0.10 m it was up to 0.6 deviations (measured on a development version, at 360, 3600 and 9000 rays and a noise of 0.03 and 0.10 m).
- A thin thing close to a wall is pulled towards it. Take 3600 rays, a noise of 0.03 m, and a thing that only one ray meets. At 0.12 m in front of a wall its end-point moved by 67 mm. At 0.30 m in front of the wall it moved by 1 mm or less (measured on a development version).
- A scan without noise keeps its end-points in a room. Among many thin things it does not, because the code reads a noise from the scan that is not there. [Many thin things and few rays](#many-thin-things-and-few-rays) gives the figures.
- A sparse scan with little noise is smoothed further than its noise allows. The code reads the noise from neighbouring measured rays, and when these lie far apart, the shape of the room enters the reading. Take 360 rays of which 80 % are missing at random, and a range noise of 5 mm. The 95th percentile of the position error was then 9.4 mm, against 5.9 mm with the end-points as the scan gave them. The medians were 2.67 and 2.61 mm (measured with this version, 150 matches).

## The jumps of an earlier scan

The ring of an earlier scan joins the end-points of neighbouring rays. Where the scan jumped from a near wall to a far one, the edge between the two end-points is no wall. The function `scanToReference` marks such an edge as a jump.

### The rule for a jump of an earlier scan

The code takes the ranges as the scan gave them, before any end-point moves. It leaves the missing rays out first. For each measured ray i it takes the change of the range from the measured ray before it. The edge between the two is a jump when

```
|r_i - r_(i-1)| > limit + beside
limit = limit_deviations * sqrt(2) * s
s     = 1.4826 * median of |r_(i-1) - 2 * r_i + r_(i+1)| / sqrt(6)
```

Here `beside` is the larger of the two changes beside this one that have its sign, and 0 when neither has.

The value s is the deviation of the noise of one range, and it comes from the scan itself. On a straight wall the range changes almost evenly from ray to ray. The second difference `r_(i-1) - 2 * r_i + r_(i+1)` is therefore close to zero there, and holds hardly anything but noise. Let the noise on each range be independent, with the deviation s. The second difference then has the variance `(1 + 4 + 1) * s^2` and the deviation `sqrt(6) * s`. The change between two ranges has the variance `2 * s^2` and the deviation `sqrt(2) * s` (derived). With 4 deviations and a range noise of 0.03 m, the limit is 0.17 m.

- The term `beside` is there for a wall seen at a flat angle. Such a wall can change the range by more than the limit from ray to ray, and the changes beside it are about as large.
- A change of the other sign does not excuse a change. So one ray that is far nearer than both its neighbours gives two jumps. Without the condition on the sign, neither edge would be a jump. A single false near range could then hide a part of the ring behind it.
- A ring of four measured rays or fewer has no jump, because the rule looks at four rays.
- An edge over a run of missing rays can be a jump too. When it is also a gap, it counts as a gap.
- The rule for the slopes of the virtual scan differs. It takes the larger of the limit and the changes beside a change, and here the two are added. With the larger of the two, the steepest change of a slanted wall would be a jump as soon as it exceeds the limit (derived).

A jump is named by the corner at the end of its edge, as a gap is. For example, take a scan of 360 rays. From ray 100 on, 60 rays meet a wall at 2 m, and the others meet a wall at 5 m. Its jumps are 100 and 160 (measured).

### What a cast makes of a jump

With `JumpEdges::unseen`, a ray that stops at a jump becomes unknown. Each run of such rays gets the range of the farther of the two rays beside the run. The range of an unknown ray matters, because the slopes of the virtual scan come from neighbouring rays. With the farther range the virtual scan jumps where the near wall ends, and the slopes cut that jump to the limit.

- A ray through the end of a jump stops at the wall that ends there, because the end-point of a measured ray lies there.
- The search for the heading casts with `JumpEdges::walls`, whatever `jump_edges` says.
- With several earlier scans, a ray that stops at a jump of one ring shows no wall of that ring. Another ring can still give its range.
- A map has no jumps, so a match against a map does not depend on `jump_edges`.

### Why the default is `unseen`

When the scanner moves, some rays see past the end of the near wall, and the virtual rays stop at the jump. The match then moves away from the earlier scan to make the ranges agree, and a path of such matches comes out too long. Simulated drives with a range noise of 0.03 m show this. Two scans that lie 5 m apart came out 22.0 +- 6.1 mm too far apart with the jumps as walls. With the jumps unseen it was 8.6 +- 4.9 mm (measured on a development version, 95 % intervals).

The table compares the two values on single matches against a scan. A negative difference means that `unseen` is better (measured).

| Range noise | Matches | Far off, `unseen` and `walls` | Difference | Mean position error |
| --- | --- | --- | --- | --- |
| 0.01 to 0.10 m | 39860 | 0.84 % and 0.90 % | -0.055 +- 0.077 points | -4.0 +- 0.9 % |
| 0.20 m | 9965 | 15.19 % and 15.80 % | -0.602 +- 0.396 points | -0.8 +- 0.7 % |

The default was chosen earlier by a rule that was written down before the comparison ran. Of twelve comparisons on fresh simulated matches and drives, `unseen` won five and `walls` won none (measured on a development version).

With the ring of this version, `unseen` gains less. In one simulated case, the RMS position error with the jumps unseen was 0.90 of that with the jumps as walls. With the end-points as the scan gave them it was 0.82 (measured on a development version).

### Limits of the treatment

- A thin post that one ray meets gives two jumps, although it is a real thing. The rays that stop at these jumps do not count (derived).
- The last edge of a wall seen at a flat angle can be marked when a corner follows. The change after it then has the other sign (derived).
- An edge between two walls stays unmarked when its change lies below the limit. The rays that meet it still count, and the limit on the range differences bounds their pull (derived).
- The rule takes the two measured rays beside a missing ray as neighbours. A wall changes the range about twice as much over two spacings as over one. On a steep wall, the edge across the missing ray can therefore be marked (derived).
- At a range noise of 0.10 m, the treatment can make the heading of a path worse. Over 5 m of path, the heading error was 1.15 +- 0.07 times that with the jumps as walls. On a second set of 120 simulated drives it was 1.06 +- 0.07 times (measured on development versions, 95 % intervals). The second figure does not tell the two apart. The cause is not known.
- When a sensor turns in equal steps, the heading errors of the single matches have the same sign and add up. A virtual range between two points of the ring is a mean of two noisy ranges. At the share t of the edge, its variance is `(1 - t)^2 + t^2` times that of one range, when the noise of the two is independent (derived). Noise therefore favours a pose at which the rays fall midway between those of the keyframe. At a range noise of 0.03 m, a match underestimated a turn by 0.0021 degrees for each degree. When the steps were unequal it was 0.0004 degrees (measured on a development version). The moved end-points hardly change this. At 3600 rays and a range noise of 0.01 m it was 0.00037 degrees with them and 0.00041 degrees without them (measured on a development version).

## Several earlier scans

A match against several earlier scans joins one virtual scan from each ring, ray by ray. The rule is that the farthest wall counts, and so does each wall at most a margin nearer.

The space in front of the farthest wall was seen to be free. A nearer wall is therefore an edge where no wall stands, or a thing that has moved. The mean of the walls that count takes out a part of the noise of the earlier scans. With three earlier scans of one place, the error from noise falls to `sqrt((1 + 1/3) / 2)` of that with one. This is 0.82, for end-points that keep the noise of their rays (derived).

The margin is the limit that the search for the heading finds from its first scores. That limit is the first measure of the noise that a match has. The virtual scan of the search itself is cast before the limit is known, with a margin of zero. All casts after the search have the same margin, also those of a restart. With a margin that follows the pose, the choice of the pose would compare virtual scans made by different rules.

The estimate has to lie inside the first ring. A ring that does not contain the tried pose takes no part. The node matches against one keyframe. The covariance has not been checked against several earlier scans.

## The covariance

The code computes a covariance of x, y and heading after the last stage, from the rays within the limit of that stage. It changes no pose and needs no figure for the noise.

### The form of the covariance

The covariance is

```
C   = inverse(A) * B * inverse(A)'
A   = sum of J_i * D_i'
B   = sum of r_i^2 / (1 - h_i) * J_i * J_i'
h_i = J_i' * inverse(sum of J_k * J_k') * J_i
```

`J_i` holds how the range of ray i changes with x, y and heading, from the slopes of the virtual scan. `D_i` holds the same from the slopes of the scan. `r_i` is the range difference of the ray, and `h_i` is its leverage, which the part on the leverage explains. The sums go over the rays within the limit. In the code, `A` is called `bread` and `B` is called `meat`, after the usual name of this shape, which is a sandwich.

The form follows from where the last stage ends. The sum of `J_i * r_i` is zero there. Let e be the error of the pose and `n_i` the noise of the range difference of ray i. Let `D_i` stand for the derivative that its range really has. To first order `r_i = n_i - D_i' * e`, so `e = inverse(A) * sum of J_i * n_i`. For noise that is independent from ray to ray, the covariance of e is `inverse(A) * B * inverse(A)'`. Here `B` sums the variance of `n_i` times `J_i * J_i'` (derived). The true derivative and the variances are not known. The next two parts say what stands in for them.

### The slopes come from two scans

In scan matching the virtual scan is cast against a noisy ring, so its slopes are noisy. With `J_i` in both places, `A` would hold the squares of that noise, and their mean is positive. `A` would then be too large, and the covariance too small. The noise of the scan does not depend on the noise of the ring. It therefore adds nothing to the mean of `J_i * D_i'` (derived). With `J_i` in both places, the errors in x and y were 2.2 times what the covariance predicted. With the slopes of the two scans they were 0.95 and 0.96 times that (measured on a development version).

The slopes of the scan also need a range at a missing ray. On a bridge, the ray takes the range of the bridge. In a wider gap it takes the range of the virtual scan. The slopes at the edge of a wide gap then have the noise of the ring in both factors. With many wide gaps, the covariance comes out too small (derived).

### The leverage of a ray

The match moves the pose until the range differences are small, so a part of the noise of each ray goes into the pose. Let J hold the rows `J_i'`, and let `P = J * inverse(J'J) * J'`. The range differences are then `(I - P) * n`. The leverage `h_i` is the entry of ray i on the diagonal of P. When the noise has the same variance on each ray, the mean of `r_i^2` is `1 - h_i` times that variance (derived). The code therefore divides by `1 - h_i`. This correction is known as HC2 (MacKinnon and White, Journal of Econometrics 29, 1985).

The leverages of all rays add up to 3, because a pose has three unknowns. With 360 rays a leverage is 0.008 on average, and with 10 rays it is 0.3 (derived). So the correction matters with few rays. When the depth of the walls is solved too, there are four unknowns, and the leverages add up to 4 (derived).

### The covariance with a depth

When the last stage has solved the depth of the walls, the depth is a fourth unknown of the covariance. Each `J_i` and each `D_i` then has the rate of the depth as its fourth entry, and `r_i` is what is left after the depth. The code computes the matrix of 4 by 4 numbers and gives out its part for x, y and heading. That part contains the uncertainty that the unknown depth adds to the pose.

In `D_i` the rate comes from the reference too, and not from the scan. The root `sqrt(1 + t^2)` of a noisy slope t is too large on average (derived).

The covariance is then right when one common depth is the only error of the map. All walls of an exact map were drawn 10 mm off, and the squared position error was divided by the covariance of the position. The median was 1.4, as against an exact map. It is 1.39 for a covariance that is known exactly (derived). With three unknowns it was 179. On grids that simulated scans had marked, the covariance stays too small, because each wall also has an error of its own. The median was 99 and 84 there, for cells that are occupied from 25 and from 50 % of the hits on (all measured on a development version).

### When there is no covariance

- The limit is zero or infinite. The last stage does not run then either.
- The matrix `J'J` or the matrix `A` has no inverse, because the rays within the limit do not fix the pose.
- `1 - h_i` of a ray is below the square root of the precision of a double, about 1.5e-8. Such a ray alone fixes a direction. Its range difference is zero whatever its noise is, and rounding hides what is left. This also covers three rays that fix the pose, because each of them has the leverage 1 (derived). A covariance therefore needs at least four rays, and at least five when the depth of the walls is solved.

A second ray can fix the direction too, but only weakly. The leverage of the first ray is then near 1 and not 1, and the result has a covariance. It rests on almost one range difference, so a single one can be far off (derived, not measured).

### How well the covariance predicts the errors

The error ratio divides each error by the deviation that the covariance of its own match predicts, and takes the robust deviation of these values. It is 1 when the covariance is right, and above 1 when the errors are larger than it predicts. The figure `d2 = e' * inverse(C) * e` takes the three errors together. Its median is 2.37 for Gaussian errors and a covariance that is known exactly (derived). All figures of the table are measured. The standard error of a ratio is 0.01 to 0.03, and up to 0.07 against a wrong map.

| Group | Matches | Ratio in x | In y | In heading | Median of `d2` |
| --- | --- | --- | --- | --- | --- |
| Right map, range noise 0.03 and 0.20 m | 19938 | 0.98 | 0.98 | 0.87 | 2.36 |
| Scan matching, 0.01 m | 9965 | 1.06 | 1.07 | 1.10 | 2.92 |
| Scan matching, 0.03 m | 9965 | 0.86 | 0.88 | 1.04 | 2.69 |
| Scan matching, 0.05 m | 9965 | 0.81 | 0.82 | 0.98 | 2.69 |
| Scan matching, 0.10 m | 9965 | 0.83 | 0.84 | 0.85 | 3.02 |
| Scan matching, 0.20 m | 9965 | 1.09 | 1.09 | 0.81 | 4.98 |
| Scan matching, 0.01 to 0.10 m, `jump_edges` at `walls` | 39860 | 0.95 | 0.95 | 0.99 | 2.94 |
| Scan matching, 0.03 and 0.10 m, 20 % missing at random in both scans | 9970 | 0.90 | 0.90 | 0.97 | 3.10 |
| Scan matching, 0.03 and 0.10 m, 50 % missing at random in both scans | 9970 | 1.06 | 1.06 | 0.98 | 3.90 |
| Right map, 0.03 m, 90 % missing at random, about 36 rays left | 4984 | 1.00 | 0.96 | 0.97 | 3.42 |
| Right map, 0.03 m, 97 % missing at random, about 10 rays left | 4984 | 1.00 | 1.02 | 1.15 | 5.23 |
| Wrong map, range noise 0.03 m | 9969 | 3.04 | 3.07 | 4.62 | 60.7 |
| Wrong map, range noise 0.20 m | 9969 | 1.44 | 1.42 | 1.78 | 12.1 |

- In scan matching the covariance can be wrong in both directions. At a range noise of 0.03 to 0.10 m it is too large. The errors that it predicts in x and y are then 13 to 24 % above the real ones. With the jumps as walls it is about 5 %, over 0.01 to 0.10 m. At 0.01 m it is too small, with ratios of 1.06 to 1.10. At 0.20 m it is too small in x and y, with 1.09, and too large in the heading (all derived from measured ratios). The cause has not been looked for.
- Against a right map, the covariance of the heading is too large by about 15 %. The jumps of the virtual scan are the likely cause. A ray that passes the end of a wall holds the heading more firmly than the slopes say (inferred). Matches in rooms without any jump would settle it.
- Against a wrong map the covariance is far too small, for two reasons (derived). All rays on one wall share the error of that wall, and the covariance counts them as independent. The match also takes up the part of the error of the map that looks like a shift or a turn. No form that sees only the range differences can find that part.
- 103 of the 4984 matches with about 10 rays left had no covariance.

## The worst matches against a wrong map

The code can correct [one common depth of the walls of a grid](#the-depth-of-the-walls), and has no cure for any other error of a map. Against a wrong map the largest errors of CHORD are above those of FSM. The covariance shows a caller which results to trust less.

The matches are those of the accuracy tables against a map, 9969 for each group. A worst match ends more than 0.15 m from the true position. The covariance has one direction in the plane along which it predicts the largest deviation. "The tenth" is the tenth of the matches with the largest such deviation, and the nine tenths are the others.

| | Range noise 0.03 m | Range noise 0.20 m |
| --- | --- | --- |
| Noise on the corners of the map | 0.05 m | 0.05 m |
| Position error of CHORD, median, 95th and 99th percentile | 2.5, 11.3 and 28.9 cm | 3.3, 13.4 and 24.0 cm |
| The same over the nine tenths | 2.3, 7.4 and 13.1 cm | 3.2, 11.4 and 19.0 cm |
| Position error of FSM | 3.2, 13.5 and 20.5 cm | 4.6, 16.3 and 22.0 cm |
| The same over the nine tenths | 3.0, 11.5 and 18.0 cm | 4.5, 15.8 and 21.1 cm |
| Worst matches of CHORD | 331 | 384 |
| Of these, in the tenth | 262 | 163 |
| Of these, on the bounds | 199 | 142 |
| Angle between the error and the direction of the largest deviation, worst and other matches | 5 and 35 degrees | 5 and 29 degrees |
| Worst matches of FSM | 366 | 659 |

All figures of the table are measured. The cause is the scene. In a place such as a long corridor, the walls hardly fix the position along one direction. A small error of the map then moves the best fit far along it (derived). Two measurements support this:

- The error of a worst match lies along the direction in which the covariance is largest. At a range noise of 0.03 m, 262 of the 331 worst matches are in the tenth. At 0.20 m it is 163 of 384, which is less than half.
- The search is not at fault. A Python implementation used during development ran 1000 other matches on intel and 1000 on aces. Each worst match among them was run again from the true pose, and 83 % of them ended more than 0.15 m off again. The result of a worst match had a lower cost than the true pose in 96 % of them on intel, and in 93 % on aces (measured).

So a caller can rank its results by that deviation. It cannot read the size of the error from it, because the covariance stays too small against a wrong map. On its worst matches at 0.03 m, CHORD is 22.8 cm off in the median. FSM is 10.0 cm off on them, and the initial estimate 14.1 cm (measured). So on these matches CHORD ends farther from the truth than it began. The library gives no threshold for the deviation, and no part of the code reads it.

## The acceptance test and the restarts

The test exists only for a caller who gives the noise of a range difference. It changes nothing in the first attempt of a match.

- The threshold is `acceptance_deviations` times the noise plus `acceptance_offset_m`. The offset matters only when the noise figure is zero or very small (derived).
- The spread is a mean against a map and a median against a scan. In scan matching, some rays meet places that the earlier scan did not see. Take 240 cases of aces at the true pose, with a range noise of 0.01 m and the jumps as walls. The mean failed the test in 12 % of them, and the median in none (measured with a Python implementation used during development).
- A restart skips the search for the heading, because its pose brings a heading of its own. The bounds stay around the initial estimate.
- The restarts are compared by the least spread, and not by the cost that chooses the pose within one attempt.
- The mean of the test is not cut to a limit. With 360 rays, a range noise of 0.03 m and a right map, the threshold is 0.121 m. Let 5 % of the rays meet things that the map lacks, and be 3 m too short. They alone raise the mean by 0.15 m (derived). Such a match uses up its restarts.
- The spread does not contain the depth of the walls. Take a grid whose walls all lie 2 cm deeper than drawn. The mean of the range differences is then 2 cm or more, even after a perfect match. With a noise of a range difference of 3 mm the threshold is 1.3 cm. Each match then uses up its restarts, as it did with release 1.0.0 (derived).

## Results on the bounds

The matcher cuts each step at the bounds around the start of the match. When the pose that fits best lies beyond a bound, the result therefore mostly ends on it.

The node compares each result with the start of its match, and warns when the two are a bound apart along x, along y or in heading. The matcher puts a coordinate on the bound itself, so only rounding lies between the two. The node allows 1e-9 for it, in metres or radians. A bound of 0 is there to hold the result at the start, so no result counts as lying on it. The library does not make this check.

The first measurement asks how often a match ends on the bound when the true pose is out of reach. It has 80000 matches in the example room, a room with a partition, a room of 8 by 5 m and a hall of 30 by 4 m. Half of them ran against a right map and half against an earlier scan, at a range noise of 1 cm. The start is off along x or along y (measured).

| Start off by | Results on the bound | Lowest share of a room |
| --- | --- | --- |
| 0.10 and 0.18 m | 0 of 32000 | 0 |
| 0.25 m | 16000 of 16000 | 100 % |
| 0.35 m | 93 % of 16000 | 78.5 %, in the hall |
| 0.50 m | 92 % of 16000 | 75.3 %, in the hall |

All other results with the start 0.35 m or 0.50 m off were more than 3 cm off and lay within the bounds. Nothing tells them from a good result. The heading bound was not measured in this way.

The second measurement asks the opposite, which is how often a result lies on a bound although the true pose is within reach. It uses the matches of the accuracy tables, whose start is never farther off than the bounds. Each row has about 10000 matches (measured).

| Matched against | Range noise | Results on a bound | Their position error, median |
| --- | --- | --- | --- |
| a right map | 0.03 m | 0.9 % | 0.3 cm |
| a right map | 0.20 m | 6.6 % | 1.7 cm |
| a wrong map | 0.03 m | 12.6 % | 3.7 cm |
| a wrong map | 0.20 m | 15.1 % | 4.0 cm |
| a scan | 0.03 m | 1.9 % | 0.5 cm |
| a scan | 0.10 m | 5.6 % | 2.0 cm |
| a scan | 0.20 m | 8.7 % | 4.2 cm |

With a right map and a range noise of 0.03 m, the start of each result on `bound_xy_m` was at least 0.18 m off. The true pose lay close to the bound, and the noise put the result on it. With a wrong map it is different. Of the 1242 results on `bound_xy_m` at 0.03 m, 273 had a start less than 0.15 m off. The wrong map had moved the best fit to the bound or beyond it.

So a result on a bound is a reason to doubt the pose. It does not prove that the true pose lies beyond the bound, and a result within the bounds proves nothing.

## The keyframe odometry

The class `Odometry` holds the rules that turn single matches into a path. It takes any matcher, so its tests run without the estimator.

- A scan becomes the keyframe when its match lies far enough from the keyframe. The decision uses the result of the match. A result whose error points forward passes the distance a little earlier, so the path can come out a little too long (inferred). A run that decides by the start of the match in place of its result would show how much.
- A keyframe needs a ring that goes around its sensor. A match has no result when its start lies outside the reference. The ring of a scan that misses about half a turn in one block does not contain the sensor. As a keyframe it would end the odometry, because each match after it would fail. `goesAroundSensor` tests this with the same rule that a match uses. Before this rule, none of 299 whole scans after such a first scan got a pose. With the rule, 298 did (measured).
- The previous motion is continued along an arc, at the same speed and turning rate. It lasts for the time since the last scan with a pose. Take an arc of unit length that turns by the angle w. Its end lies at `sin(w) / w` along the first heading, and at `(1 - cos(w)) / w` to the left of it (derived). The code finds the length of the arc from the motion, and scales the length and the turn by the ratio of the two times.
- After a match with no result, the previous motion is forgotten. With the start from the previous motion, the next match then begins at the last pose. The wheel pose is not forgotten, so with the start from the wheels the next match begins from the wheels again. Without either, each match begins at the keyframe as always. The rule is needed because the start of the match lay outside the ring of the keyframe. The continued motion would put each later start still farther out. Without this rule, no scan got a pose after a gap of 10 s with the shipped file. With it, all scans but the first one did (measured).
- After a refused match, nothing changes. The next motion is counted from the last scan with a pose, and so is the time.
- A stamp that does not move forward gives no time between two scans. The match of that scan does not start from a motion and has no speed limit. The scan is not corrected for the sweep either, because the previous motion may belong to another drive. The match begins at the last pose when a start from a motion is switched on, and at the keyframe otherwise. Its stamp becomes the new base. When recordings are played again from their beginning, the wheels jump back with the stamps, and that is why the wheels are left out too.
- When a start from the wheels has no result, the scan is matched once more from the last pose. The wheels can lead out of the ring, for example when the wheel odometry begins anew elsewhere. None of the 300 scans after such a jump got a pose without this rule, and all of them did with it (measured). The odometry then goes on, but the motion beyond the bounds is lost. `leftWheelsOut` tells the caller.

When each match begins at the keyframe, a scan has to lie within the bounds around the keyframe. So a match can follow a step between two scans only up to `bound_xy_m` less the distance already gone from the keyframe. In the worst case that is `bound_xy_m` less the keyframe distance. When the sensor keeps an even step, the keyframe distance can be half of the bound at most. A shorter step than the keyframe distance then never leads farther than twice that distance, and a longer step makes each scan a keyframe (all derived).

A result within the bounds of a wrong start looks like any other result. After a gap in which the sensor slowed down, the continued motion starts too far on. The match then ends on the bounds or in a wrong place, and the error stays in the path. The node warns of a result on the bounds, and the library leaves that check to its caller. A speed limit does not catch this, because the wrong step is no faster than the drive before the gap. [Limits of odometry mode](odometry-limits.md#the-start-from-the-previous-motion) gives measured examples. The start lies too far on by the change of the speed times the gap. For example, when a sensor stops from 1 m/s at the beginning of a gap of 0.3 s, the start is 0.3 m too far on. That is beyond the bound of 0.2 m (derived).

### Why the shipped file starts from the previous motion

The shipped file takes a new keyframe every 0.50 m or 5 degrees and starts each match from the previous motion. Four settings were compared on the same simulated scans, and this part gives the figures (all measured).

There are 216 drives of at least 40 m, with 10 scans per second, 360 rays and no speed limit. They are spread evenly over nine families of maps. These are two kinds of room, halls, five kinds of corridor, and rooms made from public datasets. One kind of corridor has bare walls, and another has small rooms behind open doors. The top speed of a drive is 0.2 to 1.5 m/s. The sensor turns on the spot and in arcs, and stops now and then. A drive is lost when its last pose lies more than 1 m from the truth. A step is wrong when it is longer than twice the true step plus 5 cm, or turns more than twice the true turn plus 2 degrees.

Each cell of the table holds three figures, for a range noise of 0.01, 0.03 and 0.10 m. The position error is that of the motion over 5 m of path, as the median and the 90th percentile.

| Setting | Lost drives | Drives with three wrong steps in a row | Position error over 5 m |
| --- | --- | --- | --- |
| Previous motion, 0.50 m, as shipped | 1, 9 and 16 | 0, 2 and 14 | 0.4 and 1.3 cm, 1.6 and 5.0 cm, 7.7 and 21.9 cm |
| Keyframe, 0.10 m | 8, 1 and 17 | 0, 2 and 9 | 0.9 and 3.3 cm, 2.4 and 8.0 cm, 12.0 and 33.3 cm |
| Keyframe, 0.15 m | 42, 36 and 40 | 2, 2 and 15 | 1.7 and 64.7 cm, 4.4 and 51.9 cm, 15.1 and 59.9 cm |
| Previous motion, 0.10 m | 1, 10 and 30 | 0, 2 and 19 | 0.9 and 3.3 cm, 2.8 and 9.8 cm, 16.4 and 43.9 cm |

Every scan after the first one got a pose with each setting. A result on the bounds, of which the node warns, does not tell the lost drives apart. With the shipped setting, 5 of the 26 lost drives had one, and so had 27 of the 622 others. With the start at the keyframe every 0.10 m it was 20 of 26 lost drives and 270 of 622 others. With 0.15 m it was all 118 lost drives and 417 of 530 others. No run of wrong steps went on to the end of a drive. The longest one had 13 steps.

The shipped setting has the least position error of the four at each noise. The fourth row has the same start with a keyframe every 0.10 m, and its errors are about twice as large. So the longer keyframe distance is worth having, and it needs a start from a motion.

The start at the keyframe has a ceiling on the speed. The next table gives the lost drives of 72 of these drives at 5, 20 and 40 scans per second. The range noise is 0.03 m.

| Setting | 5 scans per second | 20 | 40 |
| --- | --- | --- | --- |
| Previous motion, 0.50 m, as shipped | 1 | 2 | 1 |
| Keyframe, 0.10 m | 11 | 1 | 1 |
| Keyframe, 0.15 m | 28 | 1 | 1 |
| Previous motion, 0.10 m | 1 | 2 | 2 |

All 11 drives that the start at the keyframe with 0.10 m lost at 5 scans per second had a top speed above 1 m/s. That setting also falls behind in corridors with bare walls at a range noise of 0.01 m. The distance came out 2.9 % too short there, and 6 of 24 drives were lost. The shipped setting lost none of them. A keyframe distance of 0.15 m fails at 10 scans per second, because it is more than half of the bound (derived).

The shipped setting has two weak points. The first one is a gap in the scans in which the sensor brakes, or a long gap in which it stands still. The next table compares it with the start at the keyframe every 0.10 m. Each row has 60 drives, at a range noise of 0.03 m. The error is that of the motion since the last scan before the gap, 5 s after the gap. Each cell holds the median and the 90th percentile.

| In the gap the sensor | Gap | As shipped | Keyframe, 0.10 m |
| --- | --- | --- | --- |
| keeps its speed | 1 s | 1.7 and 5.9 cm | 62 and 126 cm |
| keeps its speed | 2 s | 1.3 and 8.1 cm | 179 and 331 cm |
| keeps its speed | 5 s | 5.1 and 26 cm | 428 and 697 cm |
| keeps its speed | 10 s | 31 and 102 cm | 860 and 1417 cm |
| brakes to a stop at 1 m/s^2 | 1 s | 25 and 35 cm | 17 and 68 cm |
| brakes to a stop at 1 m/s^2 | 2 s | 120 and 174 cm | 17 and 76 cm |
| brakes to a stop at 1 m/s^2 | 5 s | 378 and 593 cm | 18 and 76 cm |
| brakes to a stop at 1 m/s^2 | 10 s | 675 and 1220 cm | 17 and 75 cm |
| stands still throughout | 10 s | 0.5 and 67 cm | 0.5 and 1.2 cm |
| stands still throughout | 60 s | 105 and 445 cm | 0.3 and 1.1 cm |

The second weak point is turning on the spot in small rooms. In the drives through small rooms at a range noise of 0.03 m, the shipped setting turned 0.31 % of the true turn too far. The start at the keyframe with 0.10 m turned 0.07 % too far. The shipped setting lost 8 of these 24 drives, and they are 8 of its 9 lost drives at that noise. In these drives each about-turn goes the same way round, so the errors add up in one direction. With the direction of each about-turn drawn at random, it lost 4 of 24, and the start at the keyframe with 0.10 m lost none.

The start from the wheel odometry was not part of this comparison.

## A sensor that moves during a scan

The function `scanFromOnePose` takes the motion of the sensor out of a scan. The class `Odometry` calls it when `corrects_sweep` is on, and the node calls it itself in amelioration mode. The part [A scanner that moves during a scan](chord.md#a-scanner-that-moves-during-a-scan) explains the idea.

The figures of this part come from two development versions. "On the library" means the matching code of version 1.0.0 with this correction added. "On the node" means a node that has this correction. The figures of both come from simulation, unless the text names recordings.

### Where an end-point goes

Take a ray with the unit vector u and the range r. Let t be its time, counted from the instant whose pose the scan gets. The sensor has the velocity v along its own axes and turns at the rate w, counter-clockwise. Between the instant and the ray it moves by `t * v` and turns by `t * w`. Seen from the pose at the instant, the end-point lies at (derived)

```
p = t * v + turned(r * u, t * w)
```

An end-point that was measured after the instant moves the same way as the sensor. One that was measured before it has a negative t and moves the other way.

The code does this along the axes of the rays. Ray 0 points straight behind the sensor, so the x axis of the rays points against the heading. That frame is the frame of the sensor after half a turn. Half a turn changes the sign of each vector and leaves the turning rate as it is. So the code moves an end-point by `-t * v` and turns it by `+t * w` (derived).

Let `a` be the part of the moved end-point along its turned ray, and `b` the part to the left of it. For a scan of n rays the end-point then has (derived)

```
range = sqrt(a^2 + b^2)
place = i + (t * w + atan2(b, a)) * n / (2 * pi)
```

- The place is hardly ever a whole number. The end-point goes to the nearest ray, and its range changes along the wall by the rest of the way.
- The slope of the wall is the smaller of the two changes of the range beside the ray, and 0 when their signs differ. It therefore does not reach across a jump, and it needs no threshold.
- When several end-points go to one ray, the nearest one counts, because it hides the others. A ray to which none goes is missing.

The end-points have to be laid out again. A correction that changes the ranges and leaves each ray in its place gains almost nothing. Single matches without noise, with a turn of the scanner in 80 ms, gave these mean position errors (measured on the library):

| Form of the correction | Mean position error |
| --- | --- |
| None | 2.58 cm |
| Only the ranges change | 2.55 cm |
| Each end-point goes to the nearest ray | 0.031 cm |
| The range also follows the wall to that ray | below 0.001 cm |

### What the velocity leaves out

A sensor that drives and turns at once follows an arc. `scanFromOnePose` takes the motion until a ray as `t * v`, which is a straight line. The end of the arc lies beside the end of that line. To first order the distance is half of `t^2` times the speed times the turning rate (derived).

The node knows the places of the sensor at two times and needs the velocity between them. The chord of an arc points the way that the sensor faces after half of the turn. The node therefore turns the motion back by half of the turn and divides it by the time. This half-turn form takes the chord to be as long as the arc. The chord is shorter by the squared turn over 24, as a share of the arc. That is 0.04 % at 0.1 rad (derived). `Odometry` computes the velocity between two poses from the arc itself, without this error.

A sensor that is mounted upside down sees the mirror image of its surroundings. The function `sensorInWheelOdometry` gives the motion in that image, while amelioration mode takes the angles of the rays as seen from above. The node therefore changes the sign of y and of the turning rate before it corrects the scan.

### How the times become one line

`RayTimes` holds the time of ray 0 and the time from each ray to the next one counter-clockwise. The times of all laid-out rays are therefore one straight line. A scan that begins straight ahead would break this line at its first ray, by the time of a whole turn.

The function `layOutWithTimes` of the node turns the layout until the line has no break. The first ray of the scan becomes ray 0. When the scan runs clockwise, its first ray becomes the last ray of the layout, and the time from ray to ray is negative. The turn goes into `turn_rad` of the layout, and the node takes it off the heading of the result. The velocity goes into the same turned frame. For a scan without times, the layout is the one of `layOutScan`, whose turn is at most half the angle between two rays.

In amelioration mode the layout can have any turn, because each correction stands alone. In odometry mode the turn has to stay the same from scan to scan. `Odometry` sees the heading of the sensor plus the turn of the layout. It takes a change of that turn for a motion of the sensor, and corrects the next scan by that motion. This is why an `angle_min` that changes from scan to scan harms the odometry.

### Why the odometry counts the times from the middle

`Odometry` takes the velocity from its last two poses. An error of a pose therefore enters the correction of the next scan, and can grow from scan to scan. The choice of the instant decides whether it does.

Let `e_k` be the error of pose k in one direction. Let c be the mean time of the rays after the instant, as a share of the time between two scans. Each ray counts in this mean by its weight in the match for that direction. A wrong velocity moves the pose by its error times the mean time. Without noise this gives (derived)

```
e_k = -c * (e_(k-1) - e_(k-2))
```

The error dies out when c lies between -1 and 1/2. At c = 1/2 one root of the equation is -1, so an error changes its sign from scan to scan and keeps its size. Above 1/2 it grows.

- Times that count from the first ray give c = 1/2 when all rays have the same weight. In each direction in which the late rays have more weight, c is larger and the odometry runs away.
- Times that count from the middle give c = 0 when all rays have the same weight. Let a turn of the scanner take no longer than the time between two scans. No weights can then bring c outside of -1/2 to 1/2, so the error dies out for all weights (derived).

The next table shows both. The node ran on a simulated circle at 1 m/s and 0.5 rad/s. The sensor stood still for 0.3 s and then drove at full speed at once. There were 10 scans per second with 360 rays and a range noise of 1 cm. The instant is given as a share of the turn, from the first ray at 0 to the last ray at 1. The error is the largest position error over the drive, against the true pose at that instant. With scans that a standing sensor took it was 0.0043 m (all measured on the node).

| Instant | 0 | 0.1 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.8 | 1 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Largest error, m | 8.061 | 2.327 | 0.033 | 0.023 | 0.013 | 0.0044 | 0.009 | 0.028 | 0.047 |

At the instant 0.1, equal weights would give c = 0.4, and the error would die out. It did not, so the late rays had more weight in some direction on that drive (inferred). The weights of the rays on that drive would settle it.

The noise of the poses also goes into the velocity. For independent noise the variance of a pose grows by the factor `(1 - c) / ((1 + c) * (1 - 2 * c))` (derived). On two recordings of a truck that stands, c was at most 0.18 in size (measured on the library). That gives at most 9 % more variance (derived).

`Odometry` therefore returns the pose in the middle of the scan, and the node takes it back to the stamp. The way back is the arc from the last pose at a stamp to the pose in the middle, at constant velocity. `Odometry` never sees the pose at the stamp, so this step feeds nothing back. Three kinds of poses stay in the middle of their scan. For two of them no velocity is known. One is the pose of the first scan. The other is the pose of a scan whose stamp is not later than the last one. The node takes the middle of the scan as the time of such a pose, so the velocity of the next message covers the right time. The third is the pose of a scan whose ray times fail the check of the next part. The node then knows no right time for the middle, and takes the stamp.

The middle as the time of such a pose has a price, which shows after a stamp that jumps back. On the circle of the table the stamps jumped back by 5 s at one scan. The next table gives the errors of that scan and of the two after it, with the stamp and with the middle as the time of its pose (measured on the node).

| Time of the pose | Error of the three poses, mm | Speed in the three messages, m/s |
| --- | --- | --- |
| Its stamp | 39.2, 3.6, 1.3 | 0, 0.64, 0.95 |
| The middle of its scan | 39.2, 12.5, 6.6 | 0, 0.97, 1.06 |

The true speed is 1 m/s. The node takes the middle, because a speed that is a third too low misleads whoever reads it, and an error of 12.5 mm is a quarter of what the sensor drives in half a turn of the scanner. The errors have one cause. Both the scan at the jump and the scan after it are matched as they came. The first held at about 0.39 of its turn and the second at about 0.36, while the node takes both for the middle (derived from the figures of the table). So it takes the second pose back too far. With the stamp as the time of the first pose it took the second one back by less, and the two faults nearly cancelled in the pose but not in the speed.

Amelioration mode has no such loop, because its velocity comes from the wheel odometry. There the times count from the stamp.

### Ray times that are too long

Rays that take longer than the time between two scans can bring c beyond 1/2, and then the odometry runs away. A driver that writes `time_increment` in another unit gives such times. The next table gives the largest position error on the simulated circle, with a `time_increment` that is too large by a factor and without the check that follows (all measured on the node). With the setting off the error was 0.051 m. The drive is one simulated drive, and c depends on the rays that carry the match, so the odometry can run away at another factor elsewhere.

| Factor | 1 | 1.5 | 2 | 2.5 | 3 | 4 | 5 | 9 | 1000 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Largest error, m | 0.007 | 0.021 | 0.060 | 1.55 | 3.45 | 3.93 | 6.83 | 5.27 | 3.88 |

In odometry mode the node therefore compares the time that the rays of a scan take with the time since the stamp of the scan before it. When the first is more than `greatest_sweep_intervals` times the second, the node warns and matches the scan as it came. The constant is 2. Above it, half of the rays' time is also longer than the time between two scans, so the pose of the first scan would come after the second scan (derived). That is not what makes the odometry run away. With the pose of the first scan at its stamp and no check, the drives with the factors 2.5 and 3 gave the same errors (measured). Right times stay below the constant when the stamps are even enough. On recordings of two trucks the rays took up to 1.00 and 1.59 times the time between two stamps, over 13754 and 5540 scans (measured). The second driver stamps its scans unevenly.

A right scan above the limit loses its correction. Its pose stays near the middle of the scan, about half a turn of the scanner ahead of the poses beside it, and the velocity of the next messages is wrong. On the simulated circle at 1 m/s, one scan was matched as it came among scans that were corrected. The error went from 1 mm to 39 mm, and then to 13, 4 and 3 mm. The velocities of that scan and of the next three were 1.39, 0.74, 0.90 and 0.98 m/s. With right ray times and every 20th stamp late by 55 ms, the scan after a late one came 0.045 s after it by the stamps. The node matched that scan as it came. Its pose was 50 mm off and its velocity was 3.10 m/s. Without the check the same scan was 23 mm off, and its velocity was 1.46 m/s. So more than half of that error comes from the check (derived). With the setting off the scan was 26 mm off, and its velocity was 2.23 m/s. The mean error over the drive was 5.5 mm with the check, 3.4 mm without it and 18.1 mm with the setting off (all measured on the node).

The first scan has no scan before it, so its wrong times show at the second one. By then the node has placed the pose of the first scan in the middle of that scan, which can lie long after the second one. The node therefore moves the time of that pose back to the stamp. When a stamp is not later than the one before it, no time lies between the two scans, and the node checks nothing. `Odometry` matches such a scan as it came, so wrong times do not reach the match. The exception is a scan whose stamp is not later than that of a scan which `max_speed` or `max_turn_rate` has just refused, but later than that of the last scan with a pose. `Odometry` counts from the latter, so it finds a time between the two and corrects the scan. After a gap or a lost scan the time between the two stamps is longer, and wrong times that are shorter than twice that time pass the check. [The parameter page](parameters.md#corrects_sweep) gives the errors.

### What an uncorrected scan does to the odometry

A scan and its keyframe are bent alike when the sensor moves at the same velocity and with the same heading. The two bends then cancel. They do not cancel when the sensor turned by the angle b since the keyframe.

Let T be the time of one turn of a scanner that turns counter-clockwise. A direction in the room then comes earlier in the new scan than in the keyframe, by `T * b / (2 * pi)`. The match is off by the motion of the sensor in that time. With a turning rate w the angle b grows as `w * t`. The heading therefore drifts at the rate `-T * w^2 / (2 * pi)` (derived). This rate has the same sign for left and right curves, so the drift adds up. It holds no fitted number.

The table compares this rate with recordings of two trucks, whose scanners both turn counter-clockwise. It gives the heading error at the end of each drive. The reference is a match of the scans against a map, and it is not a true pose. The columns with the errors are measured on the library.

| Scanner | Derived drift | Error without the correction | Error with it |
| --- | --- | --- | --- |
| 3600 rays, 50 scans per second | -0.70 degrees | -0.72 degrees | +0.05 degrees |
| 9000 rays, 12.5 scans per second, first drive | -2.15 degrees | -1.60 degrees | +0.06 degrees |
| 9000 rays, 12.5 scans per second, second drive | -17.37 degrees | -14.38 degrees | +0.39 degrees |

A second check on these three drives needs no map. It takes two scans from nearly the same place, and compares the path between them with a direct match of the two. The scans of that match are corrected with the wheel odometry. The median position error was 3.32, 8.41 and 19.63 cm without the correction, and 0.32, 1.39 and 2.80 cm with it (measured on the library).

### What the correction gains

The first table gives single matches with the true velocity, at random speeds up to 1.5 m/s and random turning rates up to 1 rad/s. The range noise is 0.01 m, and each row has 900 matches. A cell holds the median and the 95th percentile of the position error (measured on the library).

| One turn of the scanner | Against | Without the correction | With it |
| --- | --- | --- | --- |
| 20 ms, 3600 rays | a map | 0.66 and 1.82 cm | 0.029 and 0.073 cm |
| 20 ms, 3600 rays | a keyframe | 0.69 and 2.75 cm | 0.035 and 0.113 cm |
| 80 ms, 9000 rays | a map | 2.33 and 6.90 cm | 0.013 and 0.037 cm |
| 80 ms, 9000 rays | a keyframe | 2.41 and 10.11 cm | 0.011 and 0.079 cm |

The second table gives the odometry on simulated drives of up to 500 m, with the velocity from its last two poses. A cell holds the median and the 95th percentile of the position error over 20 m of path (measured on the library). "Standing" means the same drive with scans that hold no motion.

| One turn of the scanner | Range noise | Drives | Standing | Without the correction | With it |
| --- | --- | --- | --- | --- | --- |
| 20 ms, 3600 rays | 0.01 m | 9 | 0.43 and 6.36 cm | 3.50 and 12.42 cm | 0.54 and 5.44 cm |
| 80 ms, 3600 rays | 0.01 m | 12 | 0.45 and 7.69 cm | 15.89 and 72.79 cm | 1.87 and 10.41 cm |
| 80 ms, 3600 rays | 0.03 m | 12 | 2.73 and 14.61 cm | 14.84 and 66.90 cm | 3.65 and 16.79 cm |
| 80 ms, 9000 rays | 0.01 m | 9 | 0.70 and 8.05 cm | 14.25 and 55.84 cm | 2.24 and 7.91 cm |

At 80 ms the last column stays above the standing one. The simulated sensor starts and ends a turn within 20 ms, so the motion of the last scan is a poor guide there (inferred). Drives with a bounded turning acceleration would settle it.

The third table gives the node, on the drive round the circle and on a robot at the same speed. A cell holds the position and the heading error. For odometry they are the largest over 149 scans (measured on the node).

| Case | Without the correction | With it |
| --- | --- | --- |
| Odometry, the scan begins straight behind | 50.0 mm and 25.0 mrad | 4.5 mm and 2.0 mrad |
| Odometry, the scan begins straight ahead | 58.6 mm and 25.3 mrad | 6.5 mm and 1.8 mrad |
| Odometry, the scanner turns clockwise | 152.5 mm and 76.2 mrad | 8.6 mm and 3.0 mrad |
| Amelioration, upright sensor | 51.5 mm and 21.1 mrad | 1.7 mm and 0.8 mrad |
| Amelioration, sensor upside down | 46.0 mm and 28.4 mrad | 0.8 mm and 0.0 mrad |
| Amelioration, three quarters of a turn | 24.8 mm and 18.4 mrad | 2.1 mm and 0.2 mrad |

A standing sensor gains nothing. In simulation its root mean square position error was 1.013 times the one without the correction. The 95 % interval is 0.974 to 1.053, so the two cannot be told apart (measured on the library).

The correction costs little time. `scanFromOnePose` takes 0.26 ms at 3600 rays and 0.67 ms at 9000 rays in the median (measured on the library). The machine ran other programs at the same time. A match of odometry mode at 3600 rays took 1.9 to 2.0 ms in the median, with the correction and without it (measured on the node). The time of a correction in amelioration mode was not measured on its own.

## Noise-free scans

A simulator without noise can stop a match, because the library takes every limit from the median range difference.

A sensor that moves along two long parallel walls measures the same ranges to them before and after. When more than half of the rays meet these walls, the median range difference is zero to within rounding, and so is the limit. Each range difference is then cut to nothing, the cost is zero, and no step can lower it. The match returns the pose at which its stages began.

The figures below come from matches against an earlier scan in simulated rooms (measured). In the random rooms, a match counts as one with no motion when its pose moved by less than a tenth of the true way.

| Range noise | One room, 400 matches | Random rectangular rooms, 4000 matches |
| --- | --- | --- |
| 0 | 400 with no motion | 4000 with no motion |
| 1 mm | 122 | 246 |
| 2 mm | 6 | 76 |
| 3 mm | 0 | 37 |
| 5 mm | 0 | 6 |
| 10 mm | 0 | 0 |

In 400 of 400 noise-free matches the median was below 1e-12 m (measured). A least limit would remove the fault, but it would be a setting that depends on the sensor. The code does not have one. The simulated scans of the node tests carry a noise of 10 mm for this reason.

## Known weak points

- Among many thin things, odometry with 720 rays or fewer is far worse than with release 1.0.0. [Many thin things and few rays](#many-thin-things-and-few-rays) gives the figures and the two causes.
- Take a long corridor in which 15 to 30 % of the rays meet things that the map lacks. More matches end at a wrong place there than with a limit that is taken once, as in release 1.0.0. The settled limit also costs accuracy against an earlier scan whose ranges come in coarse steps. [Where the settled limit loses](#where-the-settled-limit-loses) gives the figures.
- A thin thing in front of the walls can pull the depth of the walls to 0. [The depth behind a thin thing](#the-depth-behind-a-thin-thing) gives the figures.
- The depth can make the position worse for a sensor that sees only a part of a turn. This happens when each wall of the map has an error of its own. In a room of 6 by 4 m with a view of 180 degrees, the RMS position error rose from 1.81 to 2.11 cm. When all walls shared one depth, it fell from 1.45 to 0.10 cm (measured on a development version, with polygons as walls).
- Where the depth cannot be solved, a straight wall can lie further from the truth than the edges of release 1.0.0 did. Take one wall alone, on a grid whose cells are occupied from 25 % of the hits of simulated scans on. The error across the wall was 5.7 mm, and with release 1.0.0 it was 3.3 mm (measured on a development version).
- A straight wall of more than about 16000 cells can be split once more than needed. That is 800 m with cells of 0.05 m. The code takes two corners of the polygon of lines for one when they lie less than 1e-9 apart. At that length the room for a line is no larger than this (derived, a rough estimate). No such split was seen in 80 walls of 16000 cells, 80 of 20000 and 40 of 60000 (measured with this version).
- Small pillars look narrower than their cells, see [what the outline loses](#what-the-outline-loses).
- The search for the heading fails from some starts in a room about 1 m wide.
- In a room that looks the same after a turn, the stages can turn the heading away from the true one.
- Against a wrong map, the largest position errors are above those of FSM.
- A thin post that one ray meets gives a jump on both sides of that ray in the virtual scan. The rule for the slopes does not cut these jumps, because each excuses the other (derived).
- A match with one to three measured rays returns a pose, although so few rays cannot fix it. Such a result has no covariance.
- Turning on the spot in small rooms: each match turns a little too far, and the errors add up over many turns. The comparison of the starts gives the figures.
- The correction of a scan trusts the times that the driver writes. The code does not find a wrong stamp. In odometry mode it finds rays that take more than twice the time between two scans, and no smaller fault. [The parameter page](parameters.md#corrects_sweep) gives the errors.
- The correction does not look at the time since the last scan. After a pause, the first scan is still corrected with the velocity from before the pause. [Limits of odometry mode](odometry-limits.md#a-sensor-that-moves-during-a-scan) gives the error.
- The correction is late by one scan when the velocity changes, and the first two scans have none. A sensor that already moves at its first scan keeps an error, see [Limits of odometry mode](odometry-limits.md#a-sensor-that-moves-during-a-scan).
- Without noise and along parallel walls, a match returns the pose at which its stages began.
- The library does not mark a result that lies on the bounds. The node does, and the part on [results on the bounds](#results-on-the-bounds) says what its warning is worth.

### Many thin things and few rays

Among many thin things, a scanner with few rays gets far worse matches against an earlier scan than with release 1.0.0. Two changes cause this, which are the settled limit of the last stage and the moved end-points of the ring.

The scene is a simulated forest. It has 500 round trunks with a radius of 0.05 to 0.15 m, spread at random over 60 by 60 m. A wall goes around them. The second scan was taken up to 0.15 m away along x and along y and up to 0.3 rad further. The match started at the pose of the earlier scan. The table gives how many of 2000 matches ended 50 mm or more from the truth. The three numbers of a cell are for a range noise of 0.01, 0.03 and 0.10 m. The first column was measured with release 1.0.0 and the second one with this version.

| Rays | Release 1.0.0 | This version |
| --- | --- | --- |
| 360 | 1443, 1448 and 1432 | 1924, 1925 and 1920 |
| 720 | 610, 612 and 549 | 1827, 1819 and 1829 |
| 3600 | 47, 61 and 101 | 49, 44 and 71 |

At 720 rays this is 27 to 31 % with release 1.0.0 and 91 % with this version. The next figures show which change does it, at 720 rays and a noise of 0.01 m. With the new cast, the straight walls and the depth, 30 % of 1000 matches ended 50 mm or more off. With the settled limit added it was 52 %. With the moved end-points added as well it was 91 % (measured on development versions).

- The settled limit is the first cause. After a small move of the sensor, a ray often meets another trunk than before. When this happens to more than half of the rays, the median range difference says nothing about the noise. At 720 rays and a noise of 0.01 m, the first limit of the last stage was 2.5 m in the median. It settled at 0.28 m, and 47 % of the rays stayed within it (measured with this version, against the end-points as the scan gave them). The last stage then follows these rays to a wrong place (inferred). A count of the rays within the limit that meet the same trunk in both scans would settle it. Against the moved end-points the limit was 25 m, and 99 % of the rays stayed within it (measured with this version). So the moved end-points may do the harm alone there (inferred). A run of this version with the limit taken once would settle it.
- The moved end-points are the second cause. The code reads the noise of the earlier scan from the second differences of its ranges. When neighbouring rays meet different trunks, these differences hold the distances between the trunks. At 720 rays the code read a noise of 5.9 m in the median, and at 360 rays 9.6 m, whatever noise the ranges had. At 3600 rays it read 16, 45 and 149 mm for a noise of 10, 30 and 100 mm (all measured with this version). With a noise of metres, the end-points of different trunks agree with one straight wall, and they move onto walls that do not exist (derived). The same reading sets the limit for a jump. At 720 rays 0.3 % of the edges were marked as jumps, and at 3600 rays it was 13 % (measured with this version).

Open racks show the same fault in a milder form. The scene has a post every 0.9 m along four rows, and goods behind the posts in 60 % of the bays. The scans had 360 rays and a range noise of 0.01, 0.03 and 0.10 m. The median position error was 3.1, 6.8 and 12.4 mm with release 1.0.0. With this version it was 3.3, 7.1 and 15.1 mm (measured with each version). The code read a noise of 104 mm in the median from such scans, where 10 mm was true (measured with this version). One end-point moved by 1.0 m. Even without noise, 10 % of the end-points moved (measured on a development version).

A scanner with more rays avoids the fault in the forest. No number of rays between 720 and 3600 was measured. A lower `size_scan` takes rays away, so it can bring the fault to a scanner that has enough of them (derived). These figures are single matches. No drive was run in such a scene, so nobody has measured how far a path goes wrong.

### Where the settled limit loses

The limit settles at the pose at which the last stage starts, before that stage has moved the pose. This costs accuracy in a few scenes.

In a long corridor, only the rays that meet the end walls fix the position along it. When the start of the last stage is 5 cm off along the corridor, the range differences of these rays are about 5 cm. With 20 % of wrong rays, the limit was 53 mm when it was taken once, and 40 mm after it had settled (measured on a development version). The settled limit leaves these rays out, and then nothing pulls the pose along the corridor (inferred). A count of the rays to the end walls within the limit would settle it. [The table of the settled limit](#the-limit-that-settles) counts the matches that ended more than 30 mm off. Some of them do so only because the limit settles. At 15, 20, 25 and 30 % of wrong rays these were 12, 24, 25 and 32 of 3000 matches (measured with this version).

Ranges in coarse steps are the second case. The sensor was in the hall of the same table, and 30 % of the rays were wrong. The match ran against the ring of the scan before. Between the two scans the sensor moved by 20 mm along x and by 10 mm along y. The table gives the RMS position error over 1000 matches (measured with this version).

| Step of the ranges | Range noise | Limit taken once | Settled limit |
| --- | --- | --- | --- |
| 10 mm | 1 mm | 0.33 mm | 1.12 mm |
| 10 mm | 3 mm | 0.47 mm | 0.55 mm |
| 10 mm | 5 mm | 0.70 mm | 0.66 mm |
| 50 mm | 3 mm | 1.83 mm | 13.5 mm |
| 50 mm | 10 mm | 2.20 mm | 13.4 mm |

- Without wrong rays, steps of 10 mm and a noise of 1 mm gave 0.65 mm and 1.27 mm. Steps of 50 mm gave 22.4 mm with both limits. That is the whole way that the sensor had moved, so no match saw the motion (measured with this version).
- A sensor that stands still can get a covariance of nearly 0. This happens when more than half of the rays within the limit have the same range as in the scan before. The limit is then the rounding error of the cast, and it is not exactly 0. Take steps of 10 mm, a noise of 3 mm and 30 % of wrong rays. With the limit taken once, the reported deviation of the position was 0.46 mm in the median. With the settled limit it was below 1e-12 mm. Without wrong rays it was below 1e-12 mm with both limits (measured with this version). The pose itself had an RMS error of 0.2 mm at most in these two cases. A caller that weighs the pose by such a covariance trusts it without limit.
- When the noise grows with the range, the median comes from the near walls. The settled limit then drops good rays to far walls, and the covariance is too small. An example is a corridor of 12 m, with a noise of 1 mm plus 1 % of the range and 20 % of wrong rays. The RMS position error was 9.7 mm there. With the limit taken once it was 8.3 mm (measured on a development version, over the matches that ended within 30 mm).

### The depth behind a thin thing

At a jump from a near thing to a far wall, the slope is cut to the limit. The two rays beside the jump share it. The rate of the depth is then large at these rays, although they do not say anything about the depth. Most of them have a range difference near 0, and a large rate with no difference says that the depth is 0 (derived). The rate grows with the limit, so the effect grows with the noise. It can also lift the share of the depth above `least_depth_share` in a scene that cannot fix the depth.

In the first table a sensor with a view of 90 degrees sees one corner of a room of 9 by 7 m. One post of 0.2 m in width stands in front of the corner. In the second table a sensor with a view of 70 degrees sees a single wall with one post in front. The map is right, so the true depth is 0. Each cell first gives the RMS position error in millimetres, without and with the search for the depth. Then it gives the share of the matches in which the code solved the depth. For the single wall it is the error across the wall. Each row has 600 matches for each number of rays (measured with this version).

| Corner, range noise | 1440 rays | 3600 rays |
| --- | --- | --- |
| 0.01 m | 1.4 and 1.4, 0 % | 1.0 and 1.0, 0 % |
| 0.02 m | 2.9 and 3.9, 19 % | 1.9 and 2.9, 100 % |
| 0.03 m | 4.3 and 7.3, 99 % | 2.9 and 3.6, 100 % |
| 0.05 m | 7.2 and 9.0, 100 % | 4.8 and 5.2, 100 % |

| Single wall, range noise | 1440 rays | 3600 rays |
| --- | --- | --- |
| 0.01 m | 0.6 and 0.9, 10 % | 0.4 and 1.2, 96 % |
| 0.02 m | 1.1 and 3.2, 100 % | 0.7 and 1.2, 100 % |
| 0.03 m | 1.7 and 3.2, 100 % | 1.1 and 1.5, 100 % |
| 0.05 m | 2.8 and 3.7, 100 % | 1.8 and 2.1, 100 % |

When all walls lie 20 mm deeper than drawn, the depth comes out too small. In the same corner with 3600 rays it was 0.0 mm at a noise of 0.02 and of 0.03 m, where 20 mm was true. The next table is for the whole room with posts in random places. The sensor has 3600 rays, a noise of 0.03 m and a view of 180 degrees (measured with this version).

| Posts | Depth found, of 20 mm | RMS position error without the depth | With the depth |
| --- | --- | --- | --- |
| 0 | 20.0 mm | 20.3 mm | 1.7 mm |
| 6 | 19.3 mm | 21.7 mm | 3.8 mm |
| 20 | 7.3 mm | 23.1 mm | 17.3 mm |
| 40 | 2.9 mm | 23.7 mm | 21.5 mm |

So posts take away a part of the gain, and in these rows the depth is still better than none.

## The settings

The struct `Parameters` holds all settings of a match. The node has a parameter for each of them but `acceptance_spread`, which follows its mode. [Settings of the CHORD estimate](parameters.md#settings-of-the-chord-estimate) lists those names.

| Setting | Default | What it does | Reason |
| --- | --- | --- | --- |
| `schedule` | 8, 12, 16, 24, 32, 48, 64 | The highest harmonic K of each stage. | See [the stages](#the-stages). |
| `steps_per_stage` | 6 | The most steps of a stage. | Trial below. |
| `damping_start` | 1e-3 | The damping at the start of a stage. After a failed try in the last stage, the damping is at least this value times `damping_up`. | Trial below. |
| `damping_up` | 100 | The factor on the damping after a rejected step. | Chosen on simulated matches during development. |
| `damping_down` | 5 | The divisor of the damping after a kept step. | The same. |
| `damping_tries` | 2 | How often one step is solved before the stage ends. | The same. |
| `ridge` | 1e-12 | What is added to the diagonal of the linear system. | It keeps the system solvable, and is too small to move a result that the rays fix. |
| `step_epsilon_xy_m` | 1e-3 m | A stage ends at a shorter step, if the turn is small too. | The last stage takes the shorter steps. |
| `step_epsilon_heading_rad` | 1e-4 rad | A stage ends at a smaller turn, if the step is short too. | The same. |
| `limit_deviations` | 4 | The limit on a range difference in robust deviations, wherever the code needs one. It also says when two headings fit equally well, when an edge is a jump, and when an end-point of a ring agrees with a straight wall. | Trial below. |
| `far_rays_below_harmonic` | 16 | The first stage in which a ray beyond the limit does not steer the step. | See [rays beyond the limit](#rays-beyond-the-limit). |
| `widest_bridge_rad` | 0.09 rad | The widest angle between two measured rays that is bridged. | See [missing rays and bridges](#missing-rays-and-bridges). |
| `bridges_below_harmonic` | 32 | The first stage without bridges. | The same. |
| `jump_edges` | `unseen` | What a match makes of the jumps of an earlier scan. | See [the default](#why-the-default-is-unseen). |
| `last_stage_steps` | 10 | The most steps of the last stage. | With 6 steps no error changes by more than 0.2 % (measured), so the stage nearly always ends by its own rule. |
| `last_stage_tries` | 4 | How often one step of the last stage is solved. | With 2 tries no error changes by more than 0.1 % (measured). |
| `last_stage_tolerance` | 0.1 | The last stage ends at a step shorter than this share of one deviation. | The noise changes the result by more than such a step does. |
| `least_depth_share` | 0.05 | The least share of the effect of the depth that no move of the sensor has. Below it the depth stays 0. | A scan that sees one wall only, or two walls that meet in a corner, cannot tell the depth from a move of the sensor, see [the depth of the walls](#the-depth-of-the-walls). |
| `bound_xy_m` | 0.2 m | The bound along x and along y. | It is the bound that X1SMSM and FSM put on their restarts. |
| `bound_heading_rad` | 0.786 rad | The bound on the heading. | The same. |
| `acceptance_spread` | mean | What the acceptance test takes. | See [the acceptance test](#the-acceptance-test-and-the-restarts). |
| `acceptance_deviations` | 4 | The factor on the noise in the threshold. | It comes from the acceptance test of X1SMSM. |
| `acceptance_offset_m` | 0.001 m | The constant in the threshold. | The same. |
| `max_restarts` | 10 | The most restarts of a match. | It equals `max_recoveries` of FSM. |

CHORD was tested with the default bounds only. A larger bound lets a match reach farther, and it also gives a wrong pose more room.

### A trial of the settings

Of the 18 changes below, 15 moved the mean position error by less than 4 % in each group (measured). The trial changed one setting at a time on the same fresh matches, about 5000 in each of four groups. Each cell gives the change of the mean position error in per cent (measured).

| Change | Right map, 0.03 m | Wrong map, 0.03 m | Scan, 0.03 m | Scan, 0.10 m |
| --- | --- | --- | --- | --- |
| `schedule` 64 alone | +5.3 +- 4.1 | -4.5 +- 1.9 | +84.6 +- 8.9 | +109.1 +- 5.3 |
| `schedule` from K = 16 on | +0.4 +- 0.8 | -0.9 +- 1.3 | +2.4 +- 3.4 | +6.9 +- 2.5 |
| `schedule` 8, 16, 32, 64 | -0.2 +- 0.7 | 0.0 +- 0.6 | +1.2 +- 1.6 | +0.5 +- 1.2 |
| `schedule` up to K = 32 | +1.0 +- 0.8 | +0.2 +- 1.0 | +1.7 +- 2.5 | +3.2 +- 1.9 |
| `schedule` up to K = 128, with stages 96 and 128 added | -0.6 +- 0.4 | -0.4 +- 0.6 | +2.3 +- 1.7 | +1.5 +- 1.5 |
| `limit_deviations` 3 | +1.0 +- 0.8 | +3.4 +- 1.5 | +1.0 +- 2.2 | +0.8 +- 1.5 |
| `limit_deviations` 6 | +0.1 +- 0.6 | -0.8 +- 1.6 | +7.3 +- 2.5 | +1.6 +- 1.6 |
| `far_rays_below_harmonic` 0, so never | +0.4 +- 0.6 | +0.4 +- 1.3 | +1.9 +- 2.4 | +2.1 +- 1.8 |
| `far_rays_below_harmonic` 12 | 0.0 +- 0.3 | +0.3 +- 0.6 | -0.3 +- 1.1 | -0.2 +- 0.8 |
| `far_rays_below_harmonic` 24 | -0.2 +- 0.3 | -0.5 +- 0.5 | +0.5 +- 1.1 | 0.0 +- 0.5 |
| `far_rays_below_harmonic` 1000, so always | -0.6 +- 0.4 | -1.9 +- 1.1 | +1.3 +- 1.5 | +0.2 +- 0.7 |
| `damping_start` 1e-2 | +0.5 +- 0.6 | +0.1 +- 0.7 | +1.6 +- 1.9 | +1.5 +- 1.5 |
| `damping_start` 1e-4 | +0.2 +- 0.6 | 0.0 +- 0.5 | -0.1 +- 1.1 | +0.4 +- 1.2 |
| `steps_per_stage` 4 | +0.3 +- 0.6 | -0.1 +- 0.3 | 0.0 +- 1.2 | -0.4 +- 0.6 |
| `steps_per_stage` 10 | -0.3 +- 0.3 | -0.1 +- 0.3 | -0.3 +- 0.5 | 0.0 +- 0.2 |
| `last_stage_steps` 0 | +2.7 +- 0.8 | +1.5 +- 0.5 | -1.9 +- 0.8 | -0.8 +- 0.4 |
| `last_stage_steps` 6 | 0.0 +- 0.0 | 0.0 +- 0.0 | -0.2 +- 0.1 | -0.1 +- 0.0 |
| `last_stage_tries` 2 | 0.0 +- 0.1 | +0.1 +- 0.1 | +0.1 +- 0.1 | 0.0 +- 0.0 |

The schedule 8, 16, 32, 64 gives the same errors with 14 to 26 % fewer virtual scans (measured).

Three changes stand out. A single stage doubles the error in scan matching. A schedule that begins at K = 16 raises it at a range noise of 0.10 m. A limit of 6 deviations raises it at 0.03 m.

## The tests

The tests check what a caller sees, through the public headers and the running node. Some tolerances cover rounding. Some are the size of the step at which the method itself stops. The others are error bounds, which the comment above the test derives.

### The library

| What is checked | Against what | Tolerance |
| --- | --- | --- |
| The ranges of a cast | The walls of a rectangle, of a room with a partition and of the example room, computed from their corners | 1e-9 m for rounding |
| The ranges of a cast against walls drawn as 4000 short edges each | The walls of a rectangle, computed from its corners | 1e-13 m for rounding. The largest error over 200 other poses was 4.4e-14 m. A cast that loses digits on short edges was 1.7e-12 m off (both measured) |
| Rays that meet nothing, a gap or a jump | Infinity, the end-points of the rays, and the range of the farther ray beside a run | none, or 1e-9 m |
| Gaps and jumps of a ring | Gaps and jumps that were counted by hand | none |
| Casting against several references | The walls of two rooms of different width, on both sides of the margin | 1e-9 m |
| The harmonics | The sum of the definition, added term by term | 1e-12 of the largest possible sum |
| The slopes of a scan | The tangent of the angle to a flat wall | The error of a central difference, which is `s^2 / 6` times the largest third derivative at the spacing s |
| The Jacobian | Central differences of the harmonics of cast scans | The error of sampling at the corners of the room |
| The Jacobian beside a pillar | Central differences of the limited range differences | The same, and one ray for each jump |
| The change of a range with the depth of its wall | The inverse cosine of the angle to a flat wall | The error of a mean of two values beside the ray |
| Transforms on several threads | Harmonic 0 of a list of ones, which is their number | 1e-6 for rounding |
| The polygons of a grid | Rectangles drawn through the middle of the blocked cells | 1e-9 m |
| The outline of a slanted wall | The line that marked the cells of the grid | Half a cell beside the line, and one cell at each end |
| The line of a wall and the place where two walls meet | The line of least squares through the middles of the cells, computed by the test | 1e-9 cells |
| The middles of the free cells of 300 random grids and 9 drawn ones | All lie inside, and no edge parts two that share a side | none |
| The noise of a keyframe's end-point beside a missing ray | The variance of a line through the four end-points of the narrowest window that decides there | 0.257 of the variance of a range (derived). The largest share over 2000 draws was 0.186 (measured) |
| A match without noise | The pose at which the scan was cast | 1 mm and 0.0001 rad, the step at which a stage ends |
| The search for the heading in rooms that look the same after a turn | The initial heading, which a match without any step returns | 1e-12 rad |
| The last stage | The true pose, from a start 0.5 mm away, which no stage of the schedule leaves | A tenth of that distance |
| Bridges | The first step on the complete scan, and the error with bridges in all stages | A tenth of the error without bridges, and 1 mm |
| The limit | The error of the stages without the limit, with 12 ranges 5 m too long | A tenth of that error |
| The choice of the pose before the limit settles, with 35 % of the ranges 0.2 m too short | The fit of the start and of the end of one stage, by the first limit and by the limit that settles at the start, computed by the test | none. The two limits choose differently in each of the 100 draws. With a limit that settled before the choice, 99 of the draws failed (both measured with this version) |
| The settled limit, with up to 45 % of wrong rays | The true pose, over 100 noisy draws | Four deviations of a least-squares fit to the right rays alone |
| The depth of the walls | The distance by which the test moved all walls, and the true pose | 1 mm and 0.0001 rad, the step at which a stage ends |
| The limit on the jumps after the depth, in a room with pilasters 0.08 m deep | The true pose, one step away from 36 starts that lie 2 mm around it | A tenth of that distance in the mean. It was 0.031 of it, and 0.389 with the slopes from before the depth lowered the limit (both measured with this version) |
| No depth | None when the reference knows one wall or one corner only, over 50 noisy draws | none |
| The covariance | The RMS error of many noisy scans over the RMS deviation that the covariances give | 0.85 to 1.15, and 0.75 to 1.3 with half of the rays missing in both scans |
| No covariance | None when one ray alone fixes a direction, and none from three rays | none |
| Three earlier scans | The error against one of them, over 200 noisy draws. The derived ratio is 0.82. | 0.9 of that error |
| The noise of the ring on a straight wall | The noise that is left after a mean over the rays of one window, from the first rule of [the window](#how-wide-the-window-is) | Three deviations of the sample |
| The end-points of a ring at corners and jumps | The end-points as the scan gave them | `limit_deviations` deviations of the noise, and a tenth more for the reading of the noise |
| The ring of a turned scan with missing rays | The turned ring | 1e-9 m |
| A match that sees past the end of a wall | The mean error across the wall over 1000 noisy draws, which is 0. Without the jumps of the ring it is not. | Three standard errors |
| The bounds, the restarts and the acceptance test | The bounds around the initial estimate, the order of the given poses, and the result with the least spread | 1e-12 for rounding |
| The rules of the odometry | A matcher that returns its start or a fixed motion, so that each start is known | 1e-9 m and 1e-12 rad for rounding |
| The layout of a scan over a whole turn | Ranges that are the numbers of their rays | The single precision of the message |
| The stored matches | The poses in the data files | 1e-6 m and 1e-6 rad in 99 % of the matches |

Two choices in the tests need a reason:

- The tests of the Jacobian cast 36000 rays, a hundred times more than a usual scan. The formula holds for an endless number of rays. A sum over evenly spaced rays misses the integral by at most half of each jump of the derivative at a corner of the room. This error does not grow with the number of rays, and the harmonics do. With many rays the test is therefore strict (derived).
- The test with three earlier scans allows 0.9 where the theory gives 0.82. The room between them covers the noise of 200 draws.

### The stored matches

The folder `test/data` holds 240 matches with the poses at which a Python implementation of the method ended. [Its README](../chord_localisation/test/data/README.md) gives their origin and their format. The implementation is separate code in another language. The test can therefore find a slip that the library and its other tests share.

All 240 poses agree, and the largest difference is 1.5e-12 m and 3.6e-15 rad (measured). The test asks for 99 %, which is 238 matches, because rounding can send a match down another path.

The poses were made again when the limit of the last stage began to settle. The Python implementation got the same change for that. Release 1.0.0 does not have it, and 154 of its poses agree with the new ones. The largest difference is 13.4 mm and 4.8 mrad (measured).

The test sees a fault that touches many matches. Without the steps of the last stage, 61 of the 240 agree (measured). A fault that changes few matches can pass. When the search for the heading took its limit from the turns on one side only, all 240 still agreed (measured with release 1.0.0 and its own stored poses). The stored references have no jumps, so tests of their own cover the jumps, the gaps, the restarts, several references and the covariance.

A change of the method moves the result of many matches. The stored poses then have to be made again, with an implementation that has the same change. The Python implementation is not part of this repository.

### The node

The launch tests start the node and drive it through its topics and services. They check what the README says about it:

- They check which settings the node refuses. The node has to name the setting and exit with code 1.
- They check the topics, the services and the frames of each mode, and the two modes side by side. The messages on `lo_topic` have to name the frame of the scan, and the transform the frame of the node's own.
- They run the odometry on simulated drives with known poses. Some drives begin with a scan of a third of a turn, or have wheel odometry that begins anew elsewhere.
- They correct a displaced estimate, also with a sensor that is turned, moved or mounted upside down on the robot.
- They run both modes on scans of a sensor that moves during each scan, on ROS domain 86. The scans begin behind or ahead, run either way round, or cover three quarters of a turn. One drive starts its matches from the wheel odometry alone, with `xy_bound` at 0.05 m and scans that begin ahead. Another lays its scans out at half of their rays. One case reads the first speed of a sensor that already moves, and another the speed after a stamp that jumps back. The bounds are 15 mm and 6 mrad. The largest error with the correction is 8.6 mm and 3.0 mrad, and the smallest one without it is 24.8 mm and 18.4 mrad (measured). A scan with a `time_increment` of 0 has to give the same pose as a node with the setting off, to the last bit, when the estimate has the stamp of the scan. In odometry mode the same holds for a drive with a `time_increment` in milliseconds, for its poses and its velocities, and the node has to warn with both times. It also has to warn of a `time_increment` that is 2.5 times too large. It may not warn when a right scan comes 0.6 of a period after the scan before it, nor at the first scan. One case sends a scan with times in milliseconds after one that `max_speed` refuses, and reads the speed. In amelioration mode the estimates also come 0.05 s before the scan and 0.05 and 0.20 s after it. The corrected pose and the map scan have to be those at the stamp of the estimate. At 0.20 s the robot has gone further than `xy_bound` allows, together with the error of the estimate, so the match has to begin at the place of the sensor at the scan. Two of the sensors are turned by 2.5 rad on the robot, one of them upside down, so that a motion in the frame of the robot shows. An estimate for which the tree has no wheel odometry has to give the pose at the stamp of the scan, with a warning. `test_covariance.py` corrects one scan at its stamp and at a later one, and compares the two covariances. Four tests in `test_scan_layout.cpp` call `scanFromOnePose` on its own. They check that the scan of a standing sensor stays as it came, and that eight motions of the sensor each lead back to the scan of a standing one. They also check that a turn moves a missing ray along, and that the nearer of two end-points on one ray counts.
- They run both modes and the start from the wheel odometry on one robot, whose transform tree places the sensor. The odometry may not cut the sensor off from the robot.
- They move the sensor, or displace the estimate, by a little more than a bound. The node has to warn and to name the bound, in both modes. After a step within the bound no warning may come.
- They check the covariance of each mode, and the squares of the bounds when a match has none.
- They run matches with `range_noise` and without it.
- They correct an estimate in a room whose walls stand 20 mm deeper than the map draws them, with a sensor that sees half a turn. With the default of `least_depth_share` the robot has to end less than 10 mm off along the room. With 1.0 it has to end more than 10 mm off, because the walls then stay. The errors are 0.8 and 20.3 mm (measured with this version).

The tests compute the simulated scans themselves, from the walls of a room. They do not use the caster of the library, so a fault of the caster cannot hide in them. The tests run on ROS domains from 81 to 89.
