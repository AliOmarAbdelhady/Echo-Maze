## What and why

<!-- What does this change do, and why is it needed? Link the issue. -->

## Research

<!-- AGENTS.md rule 1: the facts this change relies on, each confirmed by at least two trusted sources (URLs). -->

## How it was tested

- [ ] Unit / package tests that cover the change (list commands and results)
- [ ] Simulation run, if behaviour changed (maze size/seed, outcome vs ground truth)
- [ ] Real hardware, if firmware or wiring changed (or: "not tested on hardware")

## Safety checklist

- [ ] No path can arm the robot without an explicit operator action
- [ ] E-STOP, watchdog and battery cut-off behaviour unchanged (or the change is explained above)
- [ ] Contracts kept in sync (protocol, pins, gateway API) — see AGENTS.md §5
