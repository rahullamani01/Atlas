"""Phase 19: replay two-return filters on drives recorded with 60 returns."""
from replay_localization_study import plot_study, run_study

from atlas.evaluation.study_cli import run_or_plot


if __name__ == "__main__":
    run_or_plot(__doc__, lambda seeds: run_study(seeds, recording_beams=60), plot_study)
