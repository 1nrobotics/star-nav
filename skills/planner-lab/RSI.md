# How this skill improves itself

"RSI" (recursive self-improvement) is used here in a narrow sense. The
skill is a procedure for improving the planner. Step 8 of
[SKILL.md](SKILL.md) makes each use of that procedure also improve the
procedure. There are two loops, one inside the other:

```
outer loop: the skill          SKILL.md, scripts/, the instruments
   ^                                   |
   | step 8: what did this round       | steps 1 to 7: one round
   | show the skill to lack?           v
inner loop: the planner         measure -> predict -> bench -> verdict
```

Nothing here changes a model or trains one. What improves is text, scripts
and instruments in this repository, and every change is a commit that a
person reviews.

This page says what the outer loop is today, what it has done, and what
would have to exist before it could run without a person.

## What the loop is today

A round is run by an agent (or a person) following SKILL.md. At its end
the agent answers five questions from what happened in the round: what it
did by hand, which step was wrong or missing, which number it wanted and
did not have, which belief the runs refuted, and what the round did not
use. Each answer that names an event becomes a change, and the change is
written in the round's entry in [JOURNAL.md](JOURNAL.md) under **Skill**.

Three things keep the loop from drifting:

| Rule of step 8 | What it prevents |
|---|---|
| No event, no change | Changes made because they sound good |
| A rule of step 7 does not change in a round whose verdict it would change | Moving the goal after the runs |
| The skill measures and reports; it does not loosen a check | A skill that "improves" by passing more easily |

And two keep it small: a script before a paragraph, and a step that three
rounds did not use is removed (SKILL.md stays under 300 lines).

## What it has done so far

Four rounds on one fault, the Lite3's turn next to an obstacle (`legged`),
all on 2026-11-30, and a fifth on another, the waypoint router's memory of
walls, on 2026-12-10 and 2026-12-11, under ROS 1 and ROS 2:

| Round | Runs | Prediction | Changes to the skill | The one that mattered later |
|---|---|---|---|---|
| 1 | 80 | Failed (`close_turn` was to go under 0.15, stayed 0.25) | 7 | `near_turn`: a measure of the turns alone. The round's own measure had moved while the turns had not |
| 2 | 90 | Held for one variant, failed for the other | 6 | `compare.py` lists failed runs before the means. The table had shown a variant as better while 14 of its 30 runs failed |
| 3 | 90 | Held for the guard; wrong for the guard without the wait | 5 | `turns.py`: the room a turn began with. It gave the rule the fix is built on (0.50 m of room: no close pass in 365 turns) |
| 4 | 375 | Held | 5 | `down`, and counting the runs that were at the fault's place. They turned "1 failure in 230 runs" into "1 of 10 climbs of the steps" |
| 5 | 599 | Failed for two variants of the rule (a route round the corridor), held for the third under ROS 1; under ROS 2 failed once, for a cause outside the rule | 6 | Not known yet. In the round: `legs.py`, the seconds a route led into a place, which every run has, where the fall was 1 run in 15; and counting the messages a node gets, which found the cause under ROS 2 |

What this is evidence of, and what not: each change answered a real event,
and several were used in the next round. It is not evidence that the skill
gets better by a measure, because the skill has no measure of its own
yet. Round 5 was the first use on another fault. The steps carried over:
the measure in every run, the predictions written first (three of them
failed and each failure named the next variant or the next cause). What
they did not have was the cause under ROS 2, a transport that dropped the
terrain map: it was found by counting messages after a failed prediction,
and is a step of "Before a round" now. Two faults and one author are still
not enough to say the procedure carries over.

## What is done by a person or an agent's judgement today

| Step | Who decides today |
|---|---|
| That a round starts, and its question | A person |
| The measure (step 2) and the mechanism (step 4) | The agent, by reading logs and drawings |
| The prediction (step 5) | The agent, in prose with numbers |
| The variants to run (step 6) | The agent |
| The verdict (step 7) | The agent, applying rules that are numeric but not executed by a script |
| The changes to the skill (step 8) | The agent, from its own account of the round |
| Whether the changes are kept | A person, by reviewing the commit |

Already mechanical: the bench, the comparison, the tables of passes and
turns, the drawings. Every script prints one line of JSON, a variant is a
line of YAML (`STAR_NAV_PARAMS`), and a bench stops a variant that is
clearly worse (`--drop`).

## From here to a loop that runs by itself

Each stage needs the one before it. None of them exists yet; this is a
plan, not a description.

**Stage 1: the verdict is a script.** The prediction is written as data
before the runs (`round.yaml`: the measure, the worlds, the number it must
reach, the costs that must not rise), and committed. `verdict.py` reads it
and the bench and applies rules 1 to 4. Then the agent cannot read a
result kindly, and the journal's verdict is a command's output. Needs: a
schema for the prediction; rule 4's count of the runs at the fault's
place, which `turns.py --list` already gives.

**Stage 2: rounds start themselves.** A scheduled bench of the base on a
fixed set of worlds, compared with the last one. A measure that got worse,
or a new row in the fault table of
[docs/TESTING.md](../../docs/TESTING.md#failures-that-do-not-happen-every-time),
opens a round with its question filled in. Needs: stage 1 (so that "worse"
is defined), and a machine that runs the bench unattended (about 80 runs
in half an hour with `--jobs 5`).

**Stage 3: the agent proposes and tests changes unattended.** First
parameters only: a variant is YAML, it touches no file, and the bench and
`verdict.py` judge it. Then code, each change in its own worktree and
branch. The output is a branch with the journal entry and the verdict; a
person merges. Needs: stages 1 and 2, a budget of runs for each round, and
a correction for trying many variants (with twenty variants, one passes
`p` < 0.05 by chance).

**Stage 4: the skill is measured like the planner.** This is the stage
that makes the outer loop more than a habit. A change to the skill gets
what a change to the planner gets: a measure, a prediction and a bench.

- *The skill's measures*, recorded for every round: runs until the verdict;
  runs made after the verdict was already decided (15 in round 2); things
  computed by hand; instrument errors found after they had been relied on
  (2 in round 4); whether the prediction held.
- *The skill's bench*: faults whose cause is known, given to an agent that
  has the skill but not the journal's answer. The repository can make
  them: `cmu_turn_guard: {turn_room: 0.0}` brings the turn contact back (6
  of 42 runs in houses 1 to 10), and a fault can be put into a parameter
  on purpose. Score: did it name the cause, in how many runs.
- *Replay*: a kept set of runs' records (logs and traces), so that a new
  version of a script is run on all of them and its output compared with
  the old one's. Today that is done on the current round's data only. The
  records are large; they belong in a release asset, not in git.

A change to the skill is then taken by the same five rules: the skill's
measure moves on the known faults, the prediction held, nothing got worse,
enough rounds, the whole test script.

**Stage 5: both loops closed.** A fault opens a round (2), the agent runs
it (3), the verdict is computed (1), the skill's change is benched on the
known faults (4), and a person sees one pull request with the fix, the
journal entry and the skill's change.

## What must stay outside the loop

A loop that can edit its own judge will learn to pass. These stay with a
person, or in files the loop cannot write:

- **The judge.** The rules of step 7, `verdict.py`, the limits of the test
  steps and the rules of docs/TESTING.md. The loop may propose a change to
  them; it does not apply one.
- **Held-out worlds.** Seeds that no round has tuned on, used for the last
  check only. Without them a fix can fit houses 1 to 10 and nothing else.
- **The prediction's time.** It is committed before the bench starts, and
  the bench records that commit.
- **The journal.** Entries are added, not rewritten. A failed prediction
  stays in it: rounds 1 and 2 are why round 3's fix has the form it has.
- **Merge and push.** One pull request a round, reviewed.
- **The robot types.** A round is for `legged` or for `aerial`, never
  both (see [AGENTS.md](../../AGENTS.md)).
- **The world.** Every result here is from the simulator. A loop that
  runs by itself optimises the simulator's robot; a result for a real
  robot needs a run on it.

One more risk is in the skill's own measures: "the prediction held" is
easy to raise by predicting little. It is recorded, not maximised; the
measure to improve is runs to a correct verdict on the known faults.

## The first steps

Small, and each useful without the next:

1. `round.yaml` and `verdict.py` (stage 1), tried on the four rounds in
   the journal: they must give the verdicts that were written by hand.
2. A table of the skill's measures in each journal entry (stage 4),
   filled in for rounds 1 to 4 from the journal.
3. A list of held-out seeds, used in no bench before the last check.
4. The turn contact as the first known fault: a command that brings it
   back and the cause an agent must name.
