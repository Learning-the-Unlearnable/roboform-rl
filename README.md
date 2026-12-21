# RoboForm-RL

Physics-guided reinforcement learning for LLM-based robotic design.

## Overview

RoboForm-RL explores how Large Language Models (LLMs) can learn to solve robotic engineering and design problems through reinforcement learning with automatically verifiable, physics-based rewards.

Given a set of engineering requirements expressed in natural language, an LLM generates a parametric robot design. The resulting design is evaluated using computational geometry, robot kinematics, and rigid-body dynamics.

Rather than relying on human feedback, the framework uses engineering software to provide quantitative feedback on the generated designs.

## Research Objective

The main objective is to investigate whether reinforcement learning with physics-based rewards can improve an LLM's ability to generate feasible and efficient robotic designs.

The project focuses on:

- LLM-based robotic design generation
- Parametric CAD modeling
- Robot kinematics and dynamics
- Synthetic engineering task generation
- Reinforcement Learning with Verifiable Rewards (RLVR)
- Quantitative evaluation of engineering reasoning

## Example Task

Design a two-degree-of-freedom robotic arm that:

- Reaches a specified target position
- Supports a given payload
- Minimizes total mass
- Minimizes required joint torques
- Satisfies predefined geometric and mechanical constraints

The model generates structured design parameters, which are converted into CAD geometry and a robot dynamics model for automated evaluation.

## Methodology

1. Generate synthetic robotic engineering tasks.
2. Sample candidate designs from a pre-trained LLM.
3. Construct parametric CAD models using CadQuery.
4. Evaluate kinematics and dynamics using Pinocchio.
5. Calculate rewards based on constraint satisfaction and design efficiency.
6. Optimize the LLM using Group Relative Policy Optimization (GRPO).
7. Evaluate performance before and after reinforcement learning.

## Reward Function

The reward function combines multiple engineering metrics:

- Target reachability
- Geometric validity
- Joint torque constraints
- Robot mass
- Design efficiency

Invalid or physically infeasible designs receive penalties.

The initial environment focuses on rigid-body mechanics and simplified loading conditions rather than full structural analysis.

## Evaluation

The trained model will be evaluated against:

- The original pre-trained LLM
- Random design sampling
- Classical numerical optimization

Evaluation metrics include feasibility rate, constraint violations, design efficiency, and generalization to unseen engineering tasks.

## Tech Stack

- Python
- Pinocchio
- CadQuery
- PyTorch
- Hugging Face Transformers
- Hugging Face TRL
- GRPO

## Roadmap

- [ ] Parametric 2-DOF robot model
- [ ] CAD geometry generation
- [ ] Physics-based evaluation environment
- [ ] Reward function implementation
- [ ] Synthetic task generation
- [ ] Baseline evaluation
- [ ] GRPO training
- [ ] Experimental analysis and visualization

## Project Status

Research prototype — under development.