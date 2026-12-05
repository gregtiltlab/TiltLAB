# Contributing to TiltLab

Thank you for your interest in TiltLab. The project is young, so the most valuable
contributions right now are:

- **Bug reports with a hand calculation.** If a number looks wrong, show what you expected
  and how you got it.
- **Validation data.** Published flight-test, wind-tunnel or manufacturer data for electric
  VTOL drones, propellers or motors, with a source we can cite.
- **Documentation.** Clearer explanations, better sources, typos in
  [docs/physics-model.md](docs/physics-model.md).
- **Ideas** for missions, configurations or outputs you would find useful.

Please open a GitHub issue before starting on a larger change, so we can agree on the
approach first. Because the project licence has **not been chosen yet** (see the README),
code contributions beyond small fixes are best discussed in an issue first.

## The one firm rule: every formula is documented

TiltLab exists to be checkable. A pull request that adds or changes a physical model must
also update [docs/physics-model.md](docs/physics-model.md) with:

1. **The equation**, using the same symbols as the code (or a note mapping one to the other).
2. **The assumptions** and where the model stops being valid.
3. **A source**: textbook, paper, standard or dataset, added to the numbered reference list.
   A derivation in the document is fine for results that follow directly from cited
   equations; say so explicitly.
4. **A TEMPORARY or placeholder label** if the model is a stand-in for something better.
   Say what it replaces and when it should go.

If you are not sure about a value or a source, say so in the document. An honest
"unsourced, estimate" is better than a confident number nobody can trace.

## Development setup

TiltLab needs Python 3.10 or newer and has no runtime dependencies.

```bash
git clone https://github.com/gregtiltlab/TiltLAB.git
cd TiltLAB
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -e ".[dev]"
pytest
```

All tests must pass before a pull request is merged.

## Tests

- **Physics tests are hand-checked.** A new model gets at least one test whose expected value
  you computed independently (on paper or in a separate script), with the calculation in a
  comment or docstring. Tests that only repeat the code's own formula do not catch much.
- **Test data are synthetic.** Files in `tests/data/` are in UIUC format but are *not* real
  propellers; they use simple constant coefficients so results can be checked by hand. Mark
  any new synthetic file as such in its header. Do not commit real UIUC data files: their
  redistribution terms are not stated.
- Test limits and warnings too (for example `OVERVOLTAGE`, `OVERCURRENT`, extrapolation),
  not only the happy path.

## Code style

- Python, English names, comments and docstrings.
- Units in names or comments: SI units inside the code (`_m`, `_s`, `_w`, `_kg`, `_ms` for
  m/s); conversions such as `from_inches` only at the edges.
- Small, readable functions over clever ones. Someone checking a formula against
  physics-model.md should find it quickly.
- No new runtime dependencies without discussion in an issue.
- Use keyword arguments for anything with more than a couple of parameters
  (`Aircraft` is keyword-only for this reason).

## Pull requests

- One topic per pull request.
- Describe what changed and why, and link the issue if there is one.
- List the physics-model.md sections you touched.
- Add a line to [CHANGELOG.md](CHANGELOG.md) under the next version.

## Reporting a bug

Please include:

- TiltLab version (`python -c "import tiltlab; print(tiltlab.__version__)"`),
- a minimal script that shows the problem,
- what you expected, and how you got that expectation,
- the output you got.

## Code of conduct

Be respectful and constructive. Critique numbers and methods, not people. Questions from
students and newcomers are welcome: explaining the physics is part of what this project is for.
