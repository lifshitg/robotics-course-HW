# Your HW4 implementation

Run commands from the repository root. Follow the
[setup guide](../environment/README.md), then:

```bash
source .venv/bin/activate
unset PYTHONPATH
python assignments/hw04/my_solution/demo_env.py
python assignments/hw04/my_solution/demo_env.py --render --episodes 1
```

The example runs random controls and prints spaces and returns. It does not learn.
Headless is the default; the second command requires a working desktop/display.

## Neural-network example

Neural-network design is not the main focus of this homework. Small, simple
networks like those in the example are sufficient; you do not need to spend
substantial time choosing architectures or tuning hyperparameters. Concentrate
on implementing REINFORCE and REINFORCE with baseline / actor–critic as taught in
class, understanding their differences, and interpreting your results.

If PyTorch is new to you, run the commented [nn_example.py](nn_example.py):

```bash
python assignments/hw04/my_solution/nn_example.py
```

It uses synthetic data on CPU to build separate policy-output and value networks,
each with two 32-unit `Tanh` hidden layers. It prints the batch/output shapes and
demonstrates a forward pass, gradients, and one optimizer step on a toy regression
loss. The two policy outputs are raw numbers, not complete stochastic actions.
This example does not supply either RL algorithm or its objectives.

Read the [short introduction and suggested settings](../instructions.md#neural-networks-and-pytorch)
alongside the official [PyTorch Quickstart](https://docs.pytorch.org/tutorials/beginner/basics/quickstart_tutorial.html).
CPU runs are sufficient; GPU use is optional.

## Your implementation

Create your own Python modules here for training, evaluation and plotting. No ROS
package is needed. Use the same virtual environment; keep your entry-point commands
in this README. Read [instructions.md](../instructions.md) before choosing your
experiment settings. Place temporary results/checkpoints under root `build/hw04/`;
copy required small logs, plots and the report into this folder for submission.

## Submission and live-demo checklist

- **Final results:** evidence for both methods and all three seeds, including
  initial/final evaluation means and sample standard deviations per method/seed,
  across-seed summaries, and measured runtime. Keep the required evaluation
  protocol: ten stochastic episodes per policy, reset seeds 30000–30009, no learning.
- **How to run:** source, configurations, raw logs for all six runs, and commands
  from the repository root for setup checks, training, evaluation, generating
  visuals/report output, and viewing both methods. Explain how to reproduce or
  obtain final checkpoints; store large checkpoints under ignored `build/hw04/`.
- **Detailed report with visuals and graphs:** present meaningful evidence for
  final results and comparison of the two methods. Choose the figure types,
  number, layouts, and any tables yourself. Use readable labels, legends, and
  captions; explain aggregation, variability, and any smoothing, and retain raw logs.
- **Discussion:** explain implementation decisions and changes, the role of the
  additional value-function approximator, algorithm differences, settings,
  reproducibility, fairness, hardware/runtime, failures, and limitations. Connect
  conclusions to your evidence. Include setup-demo results and distinguish
  optional experiments or protocol deviations. The report has no fixed page count;
  it must be complete and readable.
- **Live demonstration:** prepare your own checkpoint viewer and root-directory
  commands for **both methods**. Identify one final training seed per method,
  load its final checkpoint, and render without learning or retraining. Be ready
  to explain your code, the algorithms, and the observed behavior.

See [the full requirements](../instructions.md#what-to-submit) and
[results guidance](../instructions.md#results-visuals-and-comparison).
Submit a PR titled with all students' names; every group member attends the live
defense. There is no minimum reward required to
pass, and the baseline need not win. Instructor results are context, not targets.
