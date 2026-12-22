# Live catch and throw-back

One continuous physics simulation: the arm tracks a ball, catches it, winds up and throws it back 3 m.
On Windows, double-click `WATCH_SIMULATION.bat` in the top folder. Otherwise, after installing `sim/requirements.txt`:

```bash
cd sim/live
python play.py            # add --wide for a bigger catch area, --slow for slow motion (Mac: mjpython)
python batch.py 80        # 80 throws in each of 8 conditions, about half a minute on a fast PC
python tune_throw.py      # search for a new throwing motion, about a minute; overwrites throw.json
```

## Which simulation should I trust?

**For catch rates, use [`../RESULTS.md`](../RESULTS.md).** It covers faster and more varied throws. This one is for seeing the whole
catch-and-return cycle, and as a second, separately written check. The two differ in these ways:

| | `sim/` | `sim/live/` |
|---|---|---|
| Throws | 4.4-9 m/s, from varied distances | gentle, from 3 m, about 0.7 s of flight |
| Cup lining | rebounds at about 50% of impact speed | absorbs nearly all the bounce |
| After contact | 100 mm cushion move | simple slow-down |
| Motor torque against speed | full peak up to 77% of no-load speed | falls in a straight line from standstill |

## Results (80 throws per case)

| Condition | Caught | Returned to within 30 cm |
|---|---|---|
| 30 x 30 cm catch area | 80/80 | 80/80 |
| 60 x 50 cm catch area | 80/80 | 77/80 |
| 3x camera noise | 79/80 | 79/79 |
| Arm 20% heavier, double friction | 80/80 | 80/80 |
| Bouncy cup lining | 18/80 | 18/18 |

These rates are optimistic: the lining is assumed soft and the tracker never loses the ball. The bouncy case shows why
the cushion move in `sim/` matters. Belt stretch, flexing prints and motor heating are not modelled.
Values marked ASSUMED in `model.py` are estimates.
