"""Entry point for running a workbench experiment."""

from h1_2_wbc.simulation.runtime.workbench import WorkbenchSimulation


def run_experiment(config, task_factory):
    """Create the task, then run it until completion or the configured time limit."""
    with WorkbenchSimulation(config, task_factory) as simulation:
        simulation.make_task()
        return simulation.simulate()
