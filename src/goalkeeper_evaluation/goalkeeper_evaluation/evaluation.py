"""Evaluate a GRU or PPO checkpoint on 100 seeded Gazebo penalties."""

import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from goalkeeper_evaluation.runner import add_run_arguments, run_evaluation


def default_checkpoint(model):
    if model == 'gru_model':
        return Path.home() / 'mie1075_ws/src/goalkeeper_planner/models/gru_300shots_5frames.pt'
    return Path(get_package_share_directory('goalkeeper_rl')) / 'models/surrogate_v6.zip'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_run_arguments(parser)
    parser.add_argument('--model', choices=('gru_model', 'rl_model'), required=True)
    parser.add_argument('--checkpoint', type=Path, help='Override the selected model checkpoint')
    parser.add_argument('--rl-control-mode', choices=('hybrid', 'ppo'), default='hybrid')
    args = parser.parse_args(argv)

    checkpoint = (args.checkpoint or default_checkpoint(args.model)).expanduser().resolve()
    expected_suffix = '.pt' if args.model == 'gru_model' else '.zip'
    if checkpoint.suffix != expected_suffix or not checkpoint.is_file():
        parser.error(f'{args.model} requires an existing {expected_suffix} checkpoint: '
                     f'{checkpoint}')

    mode = 'gru' if args.model == 'gru_model' else 'rl'
    return run_evaluation(args, mode, checkpoint, args.rl_control_mode)


if __name__ == '__main__':
    raise SystemExit(main())
