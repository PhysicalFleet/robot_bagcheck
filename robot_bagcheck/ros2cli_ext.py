# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""`ros2 bagcheck`, available when robot-bagcheck is installed into a ROS 2 Python environment."""

from ros2cli.command import CommandExtension


class BagcheckCommand(CommandExtension):
    """Check ROS 2 recordings for gaps, truncation, clock and TF problems."""

    def add_arguments(self, parser, cli_name):
        parser.add_argument('args', nargs='*', help='robot-bagcheck arguments, e.g. my_bag --html')

    def main(self, *, parser, args):
        from .cli import main
        return main(args.args)
