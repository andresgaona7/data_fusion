# Weekly Lesson Template

Use this template to create a new week folder and to review the results after
finishing the exercises.

Replace:

- `week_XX` with the target week folder, for example `week_08`.
- `<Week Title>` with the lesson title.
- `<main_module>` with the Python module name.
- `<main_command>` with the command used to run the lesson.

## Folder Structure

```text
week_XX/
├── README.md
├── __init__.py
├── <main_module>.py
├── test_<main_module>.py
└── artifacts/
    └── <main_module>.png
```

## README Structure

```markdown
# Week XX: <Week Title>

## Goals

- [ ] Goal 1
- [ ] Goal 2
- [ ] Goal 3

## Core Ideas

Explain the key concepts needed before coding.

## Before Running the Experiment

Write predictions before running any code:

1. Question:

   Answer:

2. Question:

   Answer:

3. Question:

   Answer:

## Baseline Experiment

```bash
.venv/bin/python -m week_XX.<main_module>
```

The plot is saved to `week_XX/artifacts/<main_module>.png`.

Record:

- Metric 1:
- Metric 2:
- Metric 3:

Explain:

- Did the result match the prediction?
- What changed compared with the raw measurement or baseline?
- Which part of the plot shows the key behavior?

## Controlled Experiments

Change one factor at a time.

### Experiment Name

```bash
.venv/bin/python -m week_XX.<main_module> \
  --parameter value \
  --output week_XX/artifacts/<experiment_name>.png
```

- Prediction:
- Observation:
- Explanation:

## Explain What You Learned

1. Concept question:

   Answer:

2. Concept question:

   Answer:

3. Concept question:

   Answer:

## Completion Checklist

- [ ] I implemented the required model or algorithm.
- [ ] I generated the baseline plot.
- [ ] I generated every controlled experiment plot.
- [ ] I changed one factor at a time.
- [ ] I compared metrics against the baseline.
- [ ] I answered the explanation questions in my own words.
- [ ] I can explain when the method works and when it fails.
```

## Implementation Checklist

Before considering a new week ready:

- [ ] Create `week_XX/__init__.py`.
- [ ] Create `week_XX/<main_module>.py`.
- [ ] Create `week_XX/test_<main_module>.py`.
- [ ] Create `week_XX/README.md`.
- [ ] Add the week command to the root `README.md`.
- [ ] Generate the baseline artifact.
- [ ] Generate each controlled experiment artifact.
- [ ] Run the full test suite:

```bash
.venv/bin/python -m pytest -q
```

## Review Checklist

Use this after completing a week.

### 1. Verify Commands

Run the baseline:

```bash
.venv/bin/python -m week_XX.<main_module>
```

Run the tests:

```bash
.venv/bin/python -m pytest -q
```

### 2. Check Metrics

For each README metric:

- [ ] Confirm the value matches the current command output.
- [ ] Include units where useful, such as `m`, `m/s`, `rad`, or `s`.
- [ ] Distinguish final error from RMSE.
- [ ] Compare against the baseline when reviewing controlled experiments.

### 3. Check Explanations

For each answer:

- [ ] Confirm the answer uses the correct technical term.
- [ ] Explain cause, not only outcome.
- [ ] Mention the relevant plot behavior.
- [ ] Correct any reversed trust relationship, such as higher variance meaning
      lower trust.
- [ ] Clearly separate prediction, measurement, estimate, error, and
      uncertainty.

### 4. Mark Completion

Only after code, plots, tests, and explanations are complete:

- [ ] Mark the week checklist complete in `week_XX/README.md`.
- [ ] Mark the corresponding week complete in `learning_plan/README.md`.

## Common Review Traps

- RMSE and final error are different metrics.
- Lower variance means higher trust; higher variance means lower trust.
- Process noise and measurement noise are different.
- State covariance `P` is not the same as measurement covariance `R`.
- A measurement can affect multiple state variables through covariance coupling.
- A plot looking smoother does not always mean the estimate is more accurate.
- A single final sample can improve while full-trajectory RMSE worsens.
