#!/usr/bin/env python3
"""Write a project-local warehouse Nav2 configuration for the speed trial."""

import argparse
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("course_parameters", type=Path)
    parser.add_argument("trial_parameters", type=Path)
    args = parser.parse_args()
    parameters = yaml.safe_load(args.course_parameters.read_text())
    parameters["controller_server"]["ros__parameters"]["FollowPath"].update(
        vx_max=.55, wz_max=2., ax_max=3.2)
    parameters["behavior_server"]["ros__parameters"].update(
        max_rotational_vel=1.15, rotational_acc_lim=3.4)
    parameters["velocity_smoother"]["ros__parameters"].update(
        max_velocity=[.55, 0., 2.], max_accel=[2.7, 0., 3.4], max_decel=[-2.7, 0., -3.4])
    with args.trial_parameters.open("x") as output:
        yaml.safe_dump(parameters, output, sort_keys=False)


if __name__ == "__main__":
    main()
