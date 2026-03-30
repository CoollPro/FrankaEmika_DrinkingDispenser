# Franka Emika Drinking Dispenser

This repository contains the implementation part of my bachelor thesis project:
**an automated drink dispenser using a Franka Emika robot arm and gripper**.

For full background, methodology, and results, see the thesis document:
- `BachelorThesis.pdf`

## Project Goal

The system is intended to:
- manage multiple drink containers,
- detect or track fill levels,
- pick and place containers with the gripper,
- pour a requested volume,
- and assemble predefined drink recipes.

## Repository Structure

- `main.cpp`: Entry point. Initializes the robot system.
- `movements.cpp`: Core robot logic (initialization, motion control, grabbing, pouring, recipe flow).
- `movements.hpp`: Header placeholder for movement-related declarations.
- `BachelorThesis.pdf`: Full thesis documentation.


## Requirements (High-Level)

- C++ compiler with C++17 support
- Franka Emika software stack (including `libfranka`)
- Network access to robot arm and gripper
- Safety setup for robot operation

## Notes

- Configure robot and gripper IPs before running.
- Verify all motion paths and collision settings in a safe test environment first.
- Use the thesis PDF for detailed system design, assumptions, and experiment context.
