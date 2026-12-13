"""Evaluate the known-target baseline on 100 seeded Gazebo penalties."""

import argparse

from goalkeeper_evaluation.runner import add_run_arguments, run_evaluation


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_run_arguments(parser)
    return run_evaluation(parser.parse_args(argv), 'oracle')


if __name__ == '__main__':
    raise SystemExit(main())
