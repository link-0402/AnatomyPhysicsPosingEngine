# Bones missing from the race file

When the wearer's step in `human.pbd` skips a bone, the game leaves what is weighted to it where it is, even
if an earlier step lists the bone. That was seen in the game on 2026-12-26 (last section), and the reader
does the same. The base skeletons alone didn't settle it: which rule comes closest changes with the race.

Run `dotnet run --project Ape.Tests -c Debug -- races <folder>` with the same folder as `reader`.
It needs the 18 `vanilla_cXXXX.json` cases and `files/chara/xls/boneDeformer/human.pbd` outside the repository.
On 2026-12-26 the file matched the game's byte for byte. The first skeleton of each case matched the game's base
`b0001` skeleton in names, parents and every float of the local reference transforms.

## What was measured

The Midlander man (c0101) is the root. There are 26 pairs of distinct playable races where the model's race
is an ancestor of the wearer's. For each bone both skeletons have, put its rest position in model space,
apply the proposed move and measure the distance to the wearer's rest position in mm. Read the steps separately
and apply the oldest first, so the reader's choice of bones on a two-step chain can't decide the result.

**Listed** is the same check as `reader`, the upper middle error of the 96 shared bones listed by the last step
apart from hair and tail. The large errors from c0101 to Roegadyn and Hrothgar men and both Lalafell are already
there on listed bones. The game has separate models for these races.

**Still** leaves the point in place. **Parent** uses the full move of the nearest parent the last step lists.
Here both are for `n_hara_noanim_trans`, which no step lists. Its parent `n_root` gives exactly the same move as
leaving it still for 18 of 26 pairs. Of the other eight, five favour the parent and three favour leaving it still.

| Wearer | Model | Skeleton | Listed | Still | Parent |
|---|---|---|---:|---:|---:|
| Midlander F | c0101 | c0201 | 0.22 | 40.17 | 0.01 |
| Highlander M | c0101 | c0301 | 0.29 | 0.00 | 0.00 |
| Highlander F | c0101 | c0401 | 0.55 | 40.17 | 0.01 |
| Highlander F | c0201 | c0401 | 0.00 | 0.00 | 0.00 |
| Elezen M | c0101 | c0501 | 0.00 | 148.23 | 148.23 |
| Elezen F | c0101 | c0601 | 0.28 | 142.78 | 182.95 |
| Elezen F | c0201 | c0601 | 0.00 | 182.95 | 182.95 |
| Miqo'te M | c0101 | c0701 | 0.00 | 0.00 | 0.00 |
| Miqo'te F | c0101 | c0801 | 0.23 | 77.92 | 37.75 |
| Miqo'te F | c0201 | c0801 | 0.00 | 37.75 | 37.75 |
| Roegadyn M | c0101 | c0901 | 29.63 | 238.30 | 238.30 |
| Roegadyn F | c0101 | c1001 | 0.33 | 142.78 | 182.95 |
| Roegadyn F | c0201 | c1001 | 0.00 | 182.95 | 182.95 |
| Lalafell M | c0101 | c1101 | 15.03 | 643.89 | 643.89 |
| Lalafell F | c0101 | c1201 | 15.03 | 643.89 | 643.89 |
| Lalafell F | c1101 | c1201 | 0.00 | 0.00 | 0.00 |
| Au Ra M | c0101 | c1301 | 0.00 | 0.00 | 0.00 |
| Au Ra F | c0101 | c1401 | 0.23 | 77.92 | 37.75 |
| Au Ra F | c0201 | c1401 | 0.00 | 37.75 | 37.75 |
| Hrothgar M | c0101 | c1501 | 33.41 | 238.30 | 238.30 |
| Hrothgar M | c0901 | c1501 | 0.00 | 0.00 | 0.00 |
| Hrothgar F | c0101 | c1601 | 0.80 | 142.78 | 182.95 |
| Hrothgar F | c0201 | c1601 | 0.01 | 182.95 | 182.95 |
| Viera M | c0101 | c1701 | 0.33 | 0.00 | 0.00 |
| Viera F | c0101 | c1801 | 0.24 | 40.17 | 0.01 |
| Viera F | c0201 | c1801 | 0.00 | 0.00 | 0.00 |

## Hair and tail

These are all the other shared bones missing from the last step. The numbers are medians for the group.
Hair is `j_kami_a` and `j_kami_b` under `j_kao`. Tail is `n_sippo_a` through `n_sippo_e` under `j_kosi`.
**Earlier** applies the bone's own matrix from the c0201 step. A dash means no step on this chain lists the bone.

| Wearer | Model | Skeleton | Bones | Still | Earlier | Parent |
|---|---|---|---|---:|---:|---:|
| Midlander F | c0101 | c0201 | Hair | 112.40 | - | 18.36 |
| Elezen F | c0101 | c0601 | Tail | 157.20 | 163.74 | 202.50 |
| Elezen F | c0201 | c0601 | Tail | 185.45 | - | 125.87 |
| Miqo'te F | c0101 | c0801 | Tail | 121.74 | 32.23 | 171.49 |
| Miqo'te F | c0201 | c0801 | Tail | 102.68 | - | 106.14 |
| Au Ra F | c0101 | c1401 | Tail | 121.74 | 32.23 | 177.34 |
| Au Ra F | c0201 | c1401 | Tail | 102.68 | - | 113.23 |
| Hrothgar F | c0101 | c1601 | Tail | 157.20 | 163.74 | 163.46 |
| Hrothgar F | c0201 | c1601 | Tail | 185.45 | - | 90.08 |

All 20 cases with only an earlier matrix are tails. That matrix comes closest for Miqo'te and Au Ra.
Leaving the point still wins for Elezen and Hrothgar. Even the best median is 32.23 mm off. Another four
wearers (c0401, c1001, c1201, c1801) lack those five bones, so there is no target to measure.

Of the 48 cases with no matrix, 26 are the helper above, 20 are tails and two are hair. Following the head
brings both hair bones closer, but still leaves errors of 13.4 and 23.3 mm. A skeleton says where the joint
sits. It doesn't record the matrix used to draw a vertex weighted to it.

## Viera and the check in the game

Both Viera entries list `j_kosi`, `j_mune_l` and `j_mune_r`. From c0101 the hip and two chest errors are
0.0001, 0.5172 and 0.5171 mm on c1701 and 0.0073, 0.0002 and 0.0003 mm on c1801. From c0201 all three are
below 0.001 mm on c1801. The five keys c0201 has that c1801 lacks are tail bones absent from the Viera
base skeleton. Vanilla Viera can't show what happens when an earlier step alone lists a chest or hip bone.

Settled with a test model on c0801: one ring weighted entirely to `n_sippo_e`, another to `j_kosi` as a
control, loaded once as a c0101 and once as a c0201 model. The tail ring was drawn at the same pixel both
times, 2 px (about 3 mm) from where leaving it still puts it. The parent rule would have moved it by 67 px
between the two, and the earlier step's matrix by about 100 px. The control moved by 17 px as
predicted, so the c0101 model did go through both steps.

One bone of one race was looked at. A Viera chest or hip that only an earlier step lists, which takes a
modded race file, wasn't.
