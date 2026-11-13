# docs/devlog/

One file per day, named `YYYY-MM-DD.md`. Two sessions on the same day go into the
same file: split them under `###` headings inside `Changes` and `Problems`
rather than creating a second file.

## When to write

- After every work block that produced something.
- **Not** on days with no output. A day without a commit does not need an entry;
  writing "studied the docs" is a diary, not a log.

## Two modes

### Quick entry (default, about two minutes)

    ## 2026-11-14

    - did: wrote the joint table for the Panda arm
    - numbers: 9 joints, 7 with limits, 2 finger joints limited to 0-0.04 m
    - blocked: actuator8 ctrlrange is 0-255 but the joint range is metres
    - next: check actuator8 gainprm to decide the scaling
    - commit: 3f2a91c

### Full entry (gates and long debugging sessions)

Use the seven headings below. Most entries should not need this.

    # Development Log: YYYY-MM-DD
    ## Objective        what this session was meant to achieve
    ## Changes          what actually changed
    ## Verification     which check passed, with numbers
    ## Problems         what broke
    ## Resolution       how it was fixed
    ## Evidence         screenshot, CSV path, commit hash
    ## Next Step        the smallest next task

## What every entry needs

1. **A number** - a count, a percentage, an error in millimetres. "Made progress"
   is not a number.
2. **A commit hash** - so the note can be traced back to the code. If you cannot
   name one, the work is not committed yet.
3. **One concrete next step** - an action, not an intention. "Check the gain
   parameters" beats "continue with kinematics".

An entry without these three is a diary.
