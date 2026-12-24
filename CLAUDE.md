# Penn AiR PX4 agent instructions

## Before working here

In the Penn AiR workspace, start at the workspace root. If you have not already done so
this session, run `uv run standards/scripts/tree.py pennair-px4-autopilot` with the actual
checkout folder name. Read every top-level `standards/*.md` in parallel, one read per file.
Skip `standards/onboarding/`. Report the files read and explain any omissions before starting.
Repeat these steps if the tree or standards leave context.

## Software changes

These rules apply only to new and modified code in this repository, including firmware,
scripts, tools and tests. Pass these rules to any agents working on this code.

- Do not add or rewrite source or test comments. The only exception is verified attribution
  identifying which agent wrote the specific lines it accompanies. A commit trailer alone
  cannot establish line authorship. Preserve existing upstream comments, license headers
  and required metadata.
- Choose descriptive variable, function and class names. When code seems to need an
  explanation, first simplify the expression, improve names or types, or extract a function.
  Keep engineering rationale in Markdown.
- Include physical units in names where applicable, such as `groundspeed_m_s`,
  `deceleration_m_s2` and `pitch_setpoint_rad`. Distinguish commands, measurements and
  estimates, airspeed and groundspeed, and altitude references such as `altitude_amsl_m`
  and `height_above_runway_m`.
- Make coordinate frames explicit. Distinguish tailsitter body axes, fixed-wing axes and
  local NED. Verify the actual transformation before naming a quantity in another frame.
- Prefer `const` for values that stay fixed. Use named constants for unexplained numbers.
  Where practical, express constraints through types, assertions, tests or lint rules.
- Follow existing PX4 conventions and preserve public interfaces when applying these rules.
  Leave unrelated code and formatting alone.

Before finishing, inspect the full diff and new files for prohibited comments, ambiguous
names, units or frames, unexplained numbers, unnecessary complexity and unrelated changes.
